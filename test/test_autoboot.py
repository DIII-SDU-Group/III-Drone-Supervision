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
            # No PX4 link in this test: the unknown vehicle state is overridden
            # (an opti_track shutdown is refused in flight, lifecycle_gate).
            {"command": "shutdown", "select_nodes": [], "include_dependencies": False, "reason": "bench work",
             "force": True},
        )
        runtime.stop()
        await task
        return response

    assert asyncio.run(shut_down())["ok"]
    recorded = json.loads((tmp_path / "state" / "boot.json").read_text())["shutdown"]
    assert recorded["reason"] == "bench work" and recorded["at"]
    assert recorded["boot_id"] == autoboot_policy.current_boot_id()

    # The daemon restarts in the same OS boot (a deployment, provisioning): III stays down.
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


# -- a power cycle clears the hold -----------------------------------------------------------

BOOT_A = "6f1c1f4e-0000-4000-8000-00000000000a"
BOOT_B = "6f1c1f4e-0000-4000-8000-00000000000b"


def _policy(tmp_path, boot_id):
    return BootPolicy(tmp_path / "state" / "boot.json", boot_id=boot_id)


def _state_file(tmp_path):
    return json.loads((tmp_path / "state" / "boot.json").read_text())


def test_the_current_boot_id_is_read_from_the_kernel(tmp_path):
    path = tmp_path / "boot_id"
    path.write_text(BOOT_A + "\n", encoding="ascii")
    assert autoboot_policy.current_boot_id(path) == BOOT_A
    assert autoboot_policy.current_boot_id(tmp_path / "missing") is None


def test_a_hold_is_kept_across_daemon_restarts_in_the_same_os_boot(tmp_path):
    _policy(tmp_path, BOOT_A).record_shutdown("bench work")
    assert _state_file(tmp_path)["shutdown"]["boot_id"] == BOOT_A

    for _ in range(2):  # a daemon restart, then a deployment's
        restarted = _autoboot(tmp_path, "real", policy=_policy(tmp_path, BOOT_A))
        assert restarted.state == "held" and restarted.cleared_shutdown is None
        assert "until iii system boot or a power cycle" in restarted.detail
        manager = _Manager()
        asyncio.run(_run_until(_DaemonRuntime(manager, autoboot=restarted), lambda: False, timeout=0.2))
        assert manager.boots == [] and manager.events == []
    assert _state_file(tmp_path)["shutdown"]["reason"] == "bench work"


def test_a_power_cycle_clears_the_hold_and_auto_boot_proceeds(tmp_path):
    _policy(tmp_path, BOOT_A).record_shutdown("bench work")

    # The next OS boot: another boot id.
    autoboot = _autoboot(tmp_path, "hil", policy=_policy(tmp_path, BOOT_B))

    assert autoboot.state == "pending"
    assert _state_file(tmp_path)["shutdown"] is None
    cleared = autoboot.cleared_shutdown
    assert cleared["reason"] == "bench work" and cleared["boot_id"] == BOOT_A
    assert cleared["current_boot_id"] == BOOT_B and cleared["cleared_at"]
    manager = _Manager()
    asyncio.run(_run_until(_DaemonRuntime(manager, autoboot=autoboot), lambda: autoboot.state == "booted"))
    assert manager.boots == [("hil", "auto-boot at daemon start")]
    # In the timeline of the flight the boot opened, once, before the boot's own event.
    names = [name for name, _ in manager.events]
    assert names == ["shutdown_hold_cleared", "auto_boot"]
    fields = manager.events[0][1]
    assert fields["cause"] == "power_cycle" and fields["reason"] == "bench work"
    assert fields["held_boot_id"] == BOOT_A and fields["boot_id"] == BOOT_B
    # The daemon after that, in the same OS boot, has nothing left to clear.
    assert _autoboot(tmp_path, "hil", policy=_policy(tmp_path, BOOT_B)).cleared_shutdown is None


def test_a_legacy_hold_without_a_boot_id_counts_as_an_earlier_power_cycle(tmp_path):
    path = tmp_path / "state" / "boot.json"
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({
        "autoboot": True, "shutdown": {"at": "2026-12-08T10:00:00Z", "reason": "iii system shutdown"},
    }), encoding="utf-8")

    autoboot = _autoboot(tmp_path, "opti_track", policy=_policy(tmp_path, BOOT_A))

    assert autoboot.state == "pending"
    assert _state_file(tmp_path)["shutdown"] is None
    assert autoboot.cleared_shutdown["boot_id"] is None
    assert "recorded without a boot id" in autoboot.snapshot()["detail"]


def test_a_hold_that_cannot_be_cleared_in_the_file_is_cleared_for_this_daemon_start(tmp_path):
    import os

    _policy(tmp_path, BOOT_A).record_shutdown("bench work")
    state = tmp_path / "state"
    state.chmod(0o500)
    try:
        if os.access(state, os.W_OK):
            pytest.skip("the state directory stays writable (running as root)")
        autoboot = _autoboot(tmp_path, "hil", policy=_policy(tmp_path, BOOT_B))
        assert autoboot.state == "pending"
        assert "could not be written" in autoboot.snapshot()["detail"]
        assert autoboot.snapshot()["operator_shutdown"] is None
    finally:
        state.chmod(0o700)
    assert _state_file(tmp_path)["shutdown"]["boot_id"] == BOOT_A


def test_a_hold_is_kept_when_the_boot_id_cannot_be_read(tmp_path, monkeypatch):
    _policy(tmp_path, BOOT_A).record_shutdown("bench work")
    monkeypatch.setattr(autoboot_policy, "BOOT_ID_PATH", tmp_path / "missing")

    autoboot = _autoboot(tmp_path, "real", policy=BootPolicy(tmp_path / "state" / "boot.json"))

    assert autoboot.policy.boot_id is None
    assert autoboot.state == "held" and "could not be read" in autoboot.detail
    assert _state_file(tmp_path)["shutdown"]["reason"] == "bench work"


def test_an_explicit_boot_lifts_the_hold_in_the_same_os_boot(tmp_path):
    _policy(tmp_path, BOOT_A).record_shutdown("bench work")
    autoboot = _autoboot(tmp_path, "real", policy=_policy(tmp_path, BOOT_A))
    assert autoboot.state == "held"
    manager = _Manager()
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    async def boot():
        task = asyncio.create_task(runtime.run())
        response = await asyncio.to_thread(runtime.dispatch, {"command": "boot", "profile": "real"})
        runtime.stop()
        await task
        return response

    assert asyncio.run(boot())["ok"]
    assert _state_file(tmp_path)["shutdown"] is None
    # Nothing was cleared by a power cycle, so no such event.
    assert [name for name, _ in manager.events] == []
    assert _autoboot(tmp_path, "real", policy=_policy(tmp_path, BOOT_A)).state == "pending"


def test_with_auto_boot_off_a_power_cycle_still_clears_the_hold_and_the_next_boot_records_it(tmp_path):
    policy = _policy(tmp_path, BOOT_A)
    policy.set_autoboot(False)
    policy.record_shutdown("bench work")

    autoboot = _autoboot(tmp_path, "real", policy=_policy(tmp_path, BOOT_B))

    assert autoboot.state == "off"
    assert _state_file(tmp_path)["shutdown"] is None and _state_file(tmp_path)["autoboot"] is False
    detail = autoboot.snapshot()["detail"]
    assert detail.startswith("auto-boot is off") and "shutdown hold from an earlier power cycle cleared" in detail
    manager = _Manager()
    runtime = _DaemonRuntime(manager, autoboot=autoboot)

    async def boot():
        task = asyncio.create_task(runtime.run())
        response = await asyncio.to_thread(runtime.dispatch, {"command": "boot", "profile": "real"})
        runtime.stop()
        await task
        return response

    assert asyncio.run(boot())["ok"]
    assert [name for name, _ in manager.events] == ["shutdown_hold_cleared"]


def test_status_shows_a_hold_cleared_by_a_power_cycle(tmp_path):
    _policy(tmp_path, BOOT_A).record_shutdown("bench work")
    autoboot = _autoboot(tmp_path, "hil", policy=_policy(tmp_path, BOOT_B))

    status = asyncio.run(_handle_request(_Manager(), {"command": "status"}, autoboot=autoboot))["result"]["autoboot"]

    assert status["state"] == "pending" and status["operator_shutdown"] is None
    assert status["cleared_shutdown"]["reason"] == "bench work"
    assert status["boot_id"] == BOOT_B
    assert "shutdown hold from an earlier power cycle cleared" in status["detail"]
    assert "bench work" in status["detail"]
    # It stays in the status after the boot: what this daemon start did.
    autoboot.begin()
    autoboot.succeeded({})
    detail = autoboot.snapshot()["detail"]
    assert detail.startswith("booted profile hil") and "earlier power cycle cleared" in detail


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
