"""Auto-boot: the daemon boots III at its start on a provisioned host (iii_drone_supervision.autoboot)."""

import asyncio
import json

import pytest

from iii_drone_supervision import autoboot as autoboot_policy
from iii_drone_supervision.autoboot import AutoBoot, BootPolicy
from iii_drone_supervision.system_daemon import _DaemonRuntime, _handle_request


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


class _Manager:
    """Fakes SystemManager's boot/shutdown; ``failures`` boots raise first."""

    def __init__(self, failures=0):
        self.booted = False
        self.failures = failures
        self.boots = []
        self.starts = 0
        self.events = []

    def boot(self, profile, reason=None):
        self.boots.append((profile, reason))
        if self.failures:
            self.failures -= 1
            raise RuntimeError(f"boot failed ({len(self.boots)})")
        self.booted = True
        return {"booted": True, "profile": profile, "boot_entities": {"micro_ros_agent": {"success": True}}}

    def start(self, **kwargs):
        self.starts += 1
        return {"success": True}

    async def shutdown_runtime(self, **kwargs):
        self.booted = False
        return {"success": True}

    def status(self):
        return {"booted": self.booted}

    def runtime_snapshot(self):
        return {"booted": self.booted, "active": False}

    def _flight_event(self, name, **fields):
        self.events.append((name, fields))


def _env(tmp_path, profile):
    path = tmp_path / "runtime.env"
    if profile is not None:
        path.write_text(f"III_SYSTEM_PROFILE={profile}\nROS_DOMAIN_ID=42\n", encoding="utf-8")
    return path


def _autoboot(tmp_path, profile="hil", *, clock=None, policy=None, retry_delays=(10.0, 30.0)):
    policy = policy or BootPolicy(tmp_path / "state" / "boot.json")
    resolved = autoboot_policy.provisioned_profile(_env(tmp_path, profile))
    return AutoBoot(policy, resolved, retry_delays=retry_delays, clock=clock or _Clock())


async def _run_until(runtime, condition, *, timeout=5.0):
    task = asyncio.create_task(runtime.run())
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout
    while not condition() and loop.time() < deadline:
        await asyncio.sleep(0.01)
    runtime.stop()
    await task


# -- the decision at daemon start ------------------------------------------------------


@pytest.mark.parametrize("profile", ["real", "opti_track", "hil"])
def test_a_provisioned_profile_boots_at_daemon_start(tmp_path, profile):
    manager = _Manager()
    autoboot = _autoboot(tmp_path, profile)
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    asyncio.run(_run_until(runtime, lambda: autoboot.state == "booted"))

    assert manager.boots == [(profile, "auto-boot at daemon start")]
    # Only the runtime boots; the stack is never started.
    assert manager.starts == 0
    snapshot = autoboot.snapshot()
    assert snapshot["state"] == "booted" and snapshot["settled"] is True and snapshot["attempts"] == 1
    assert ("auto_boot", {"profile": profile, "attempt": 1, "outcome": "booted"}) in manager.events


@pytest.mark.parametrize("profile", [None, "sim"])
def test_no_provisioned_aircraft_profile_does_not_boot(tmp_path, profile):
    # The SIM devcontainer has no /etc/iii/runtime.env; a sim profile there is not an aircraft.
    manager = _Manager()
    autoboot = _autoboot(tmp_path, profile)
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    asyncio.run(_run_until(runtime, lambda: False, timeout=0.2))

    assert manager.boots == []
    assert autoboot.state == "not_provisioned" and autoboot.snapshot()["settled"] is True


def test_autoboot_off_is_respected(tmp_path):
    policy = BootPolicy(tmp_path / "state" / "boot.json")
    policy.set_autoboot(False)
    manager = _Manager()
    autoboot = _autoboot(tmp_path, "real", policy=policy)
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    asyncio.run(_run_until(runtime, lambda: False, timeout=0.2))

    assert manager.boots == []
    assert autoboot.state == "off"
    assert autoboot.snapshot()["enabled"] is False
    # Persisted: a later daemon start reads it too.
    assert json.loads((tmp_path / "state" / "boot.json").read_text())["autoboot"] is False
    assert _autoboot(tmp_path, "real").state == "off"


def test_the_switch_is_persisted_and_off_cancels_a_pending_retry(tmp_path):
    clock = _Clock()
    autoboot = _autoboot(tmp_path, "hil", clock=clock)
    autoboot.begin()
    autoboot.failed("agent binary missing")
    assert autoboot.state == "retry_wait"

    response = _handle_command(autoboot, {"command": "autoboot", "enabled": False})

    assert response["ok"] and response["result"]["autoboot"]["enabled"] is False
    assert autoboot.state == "cancelled" and not autoboot.due()
    response = _handle_command(autoboot, {"command": "autoboot", "enabled": True})
    assert response["result"]["autoboot"]["enabled"] is True
    assert _autoboot(tmp_path, "hil").state == "pending"
    assert not _handle_command(autoboot, {"command": "autoboot", "enabled": "yes"})["ok"]


def _handle_command(autoboot, request):
    return asyncio.run(_handle_request(_Manager(), request, autoboot=autoboot))


def test_an_unreadable_state_file_keeps_autoboot_on_and_says_why(tmp_path):
    path = tmp_path / "state" / "boot.json"
    path.parent.mkdir(parents=True)
    path.write_text("{not json", encoding="utf-8")

    autoboot = _autoboot(tmp_path, "hil", policy=BootPolicy(path))

    assert autoboot.state == "pending"
    assert "could not be read" in autoboot.snapshot()["state_file_error"]


# -- the operator's shutdown -------------------------------------------------------------


def test_an_explicit_shutdown_persists_across_a_daemon_restart_until_an_explicit_boot(tmp_path):
    manager = _Manager()
    autoboot = _autoboot(tmp_path, "opti_track")
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    async def shut_down():
        task = asyncio.create_task(runtime.run())
        while autoboot.state != "booted":
            await asyncio.sleep(0.01)
        response = await asyncio.to_thread(
            runtime.dispatch,
            {"command": "shutdown", "select_nodes": [], "include_dependencies": False, "reason": "bench work"},
        )
        runtime.stop()
        await task
        return response

    assert asyncio.run(shut_down())["ok"]
    recorded = json.loads((tmp_path / "state" / "boot.json").read_text())["shutdown"]
    assert recorded["reason"] == "bench work" and recorded["at"]

    # The daemon restarts (a deployment, power-on): III stays down.
    restarted_manager = _Manager()
    restarted = _autoboot(tmp_path, "opti_track")
    assert restarted.state == "held"
    assert "shut down by the operator" in restarted.detail
    asyncio.run(_run_until(_DaemonRuntime(restarted_manager, autoboot=restarted), lambda: False, timeout=0.2))
    assert restarted_manager.boots == []
    assert restarted.snapshot()["operator_shutdown"]["reason"] == "bench work"

    # The next explicit boot lifts the hold: the daemon after that boots again.
    runtime = _DaemonRuntime(restarted_manager, autoboot=restarted)

    async def boot():
        task = asyncio.create_task(runtime.run())
        response = await asyncio.to_thread(runtime.dispatch, {"command": "boot", "profile": "opti_track"})
        runtime.stop()
        await task
        return response

    assert asyncio.run(boot())["ok"]
    assert json.loads((tmp_path / "state" / "boot.json").read_text())["shutdown"] is None
    assert _autoboot(tmp_path, "opti_track").state == "pending"


def test_an_explicit_shutdown_cancels_pending_retries(tmp_path):
    clock = _Clock()
    manager = _Manager(failures=5)
    autoboot = _autoboot(tmp_path, "hil", clock=clock)
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    async def exercise():
        task = asyncio.create_task(runtime.run())
        while autoboot.state != "retry_wait":
            await asyncio.sleep(0.01)
        response = await asyncio.to_thread(
            runtime.dispatch, {"command": "shutdown", "select_nodes": [], "include_dependencies": False}
        )
        clock.now += 1000.0
        await asyncio.sleep(0.2)
        runtime.stop()
        await task
        return response

    assert asyncio.run(exercise())["ok"]
    assert len(manager.boots) == 1
    assert autoboot.state == "cancelled"


# -- failures ------------------------------------------------------------------------------


def test_a_failed_boot_is_retried_a_bounded_number_of_times_then_stays_down_with_the_reason(tmp_path):
    clock = _Clock()
    manager = _Manager(failures=10)
    autoboot = _autoboot(tmp_path, "real", clock=clock)
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    async def exercise():
        task = asyncio.create_task(runtime.run())
        observed = []
        for _ in range(10):
            await asyncio.sleep(0.15)
            observed.append((autoboot.state, len(manager.boots)))
            # Not before its delay: still one attempt per wait.
            clock.now += 31.0
        runtime.stop()
        await task
        return observed

    observed = asyncio.run(exercise())

    assert len(manager.boots) == 3
    assert observed[0] == ("retry_wait", 1)
    snapshot = autoboot.snapshot()
    assert snapshot["state"] == "failed" and snapshot["settled"] is True
    assert snapshot["attempts"] == 3 and snapshot["max_attempts"] == 3
    assert snapshot["errors"] == ["boot failed (1)", "boot failed (2)", "boot failed (3)"]
    assert "all 3 attempts failed" in snapshot["detail"] and "boot failed (3)" in snapshot["detail"]
    outcomes = [fields["outcome"] for name, fields in manager.events if name == "auto_boot"]
    assert outcomes == ["retrying", "retrying", "failed"]


def test_the_retry_waits_its_delay(tmp_path):
    clock = _Clock()
    manager = _Manager(failures=1)
    autoboot = _autoboot(tmp_path, "hil", clock=clock)
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    async def exercise():
        task = asyncio.create_task(runtime.run())
        while autoboot.state != "retry_wait":
            await asyncio.sleep(0.01)
        assert autoboot.snapshot()["next_attempt_in_s"] == 10.0
        await asyncio.sleep(0.2)
        early = len(manager.boots)
        clock.now += 10.0
        while autoboot.state != "booted":
            await asyncio.sleep(0.01)
        runtime.stop()
        await task
        return early

    assert asyncio.run(exercise()) == 1
    assert len(manager.boots) == 2 and autoboot.snapshot()["attempts"] == 2


def test_status_ping_and_runtime_status_carry_the_autoboot_state(tmp_path):
    autoboot = _autoboot(tmp_path, "hil")
    status = asyncio.run(_handle_request(_Manager(), {"command": "status"}, autoboot=autoboot))
    assert status["result"]["autoboot"]["state"] == "pending"
    assert status["result"]["autoboot"]["provisioned_profile"] == "hil"
    assert status["result"]["autoboot"]["enabled"] is True
    queried = asyncio.run(_handle_request(_Manager(), {"command": "autoboot"}, autoboot=autoboot))
    assert queried["result"]["autoboot"]["state"] == "pending"


def test_the_socket_handler_answers_ping_runtime_status_and_autoboot_at_once(tmp_path):
    import io

    from iii_drone_supervision.system_daemon import _DaemonHandler

    autoboot = _autoboot(tmp_path, "real")
    runtime = _DaemonRuntime(_Manager(), autoboot=autoboot)

    class _Server:
        manager = runtime.manager
        flight_data = None
        visualization = None

    _Server.runtime = runtime

    def ask(request):
        handler = _DaemonHandler.__new__(_DaemonHandler)
        handler.server = _Server()
        handler.rfile = io.BytesIO((json.dumps(request) + "\n").encode())
        handler.wfile = io.BytesIO()
        handler.handle()
        return json.loads(handler.wfile.getvalue())

    assert ask({"command": "ping"})["result"]["autoboot"]["state"] == "pending"
    assert ask({"command": "runtime_status"})["result"]["autoboot"]["provisioned_profile"] == "real"
    assert ask({"command": "autoboot", "enabled": False})["result"]["autoboot"]["enabled"] is False


def test_the_state_directory_defaults_outside_the_workspace(monkeypatch, tmp_path):
    monkeypatch.delenv(autoboot_policy.STATE_DIR_ENVIRONMENT, raising=False)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "xdg"))
    assert autoboot_policy.state_dir() == tmp_path / "xdg" / "iii" / "system-daemon"
    monkeypatch.setenv(autoboot_policy.STATE_DIR_ENVIRONMENT, str(tmp_path / "explicit"))
    assert autoboot_policy.state_dir() == tmp_path / "explicit"
