"""Live progress of lifecycle operations (items 8 and 9 of the 2026-12-08 field follow-ups).

The daemon reports every lifecycle operation as steps; the CLI, the Runtime
API (the GUI) and the MCP tools follow the same operation. These tests cover
the progress model, the daemon's operations and stream, the system manager's
steps for each operation, and the 2-second ``runtime_status`` timeout during a
boot (the state lock was held across the boot's slow work).
"""

import asyncio
from threading import Event, Lock, Thread
import time
from types import SimpleNamespace

import pytest

from iii_drone_supervision import lifecycle_progress
from iii_drone_supervision.lifecycle_progress import LifecycleProgress, NULL_REPORTER, response_outcome
from iii_drone_supervision.system_daemon import _DaemonRuntime, _progress_command
from iii_drone_supervision.system_manager import EntityRuntimeState, SystemManager
import iii_drone_supervision.system_manager as system_manager_module


def _states(operation):
    return {step["id"]: step["state"] for step in operation["steps"]}


# -- the progress model -----------------------------------------------------------------


def test_an_operation_is_queued_runs_step_by_step_and_ends():
    progress = LifecycleProgress()
    operation_id = progress.queue({"command": "restart", "cold": True, "operation_id": "op-1", "source": "gui"},
                                  queued_behind="boot")
    queued = progress.snapshot("op-1")
    assert operation_id == "op-1"
    assert queued["state"] == "queued" and queued["queued_behind"] == "boot"
    assert queued["title"] == "Restart (cold)" and queued["source"] == "gui"

    reporter = progress.begin({"command": "restart", "cold": True, "operation_id": "op-1"})
    reporter.phase("Shut down")
    reporter.step("tf", "tf", "running", "deactivating", entity="tf")
    reporter.step("tf", None, "done", "finalized")
    reporter.phase("Boot")
    reporter.step("service:micro_ros_agent", "DDS agent", "running", "waiting for /fmu/out/vehicle_status")
    reporter.step("never", "Never reached")
    running = progress.snapshot()
    assert running["id"] == "op-1" and running["state"] == "running"
    assert running["phases"] == ["Shut down", "Boot"]
    assert _states(running) == {
        "Shut down/tf": "done",
        "Boot/service:micro_ros_agent": "running",
        "Boot/never": "pending",
    }
    assert running["steps"][0]["elapsed_s"] is not None and running["steps"][2]["elapsed_s"] is None

    reporter.finish(ok=True, result="III restarted.")
    done = progress.snapshot("op-1")
    assert done["state"] == "succeeded" and done["result"] == "III restarted."
    # Still coming up when it ended without a failure: waiting, not failed.
    assert _states(done)["Boot/service:micro_ros_agent"] == "waiting"
    assert _states(done)["Boot/never"] == "skipped"
    assert done["finished_at"] is not None


def test_a_failed_operation_says_why_and_never_calls_an_interrupted_step_failed():
    progress = LifecycleProgress()
    reporter = progress.begin({"command": "start"})
    reporter.phase("Start")
    reporter.step("tf", "tf", "failed", "activate failed: timeout")
    reporter.step("mapper", "mapper", "running", "configuring")
    reporter.finish(ok=False, error="System start failed")
    operation = progress.snapshot()
    assert operation["state"] == "failed" and operation["error"] == "System start failed"
    steps = {step["id"]: step for step in operation["steps"]}
    assert steps["Start/tf"]["state"] == "failed"
    assert steps["Start/mapper"]["state"] == "skipped" and steps["Start/mapper"]["detail"].startswith("interrupted")


def test_follow_returns_new_events_and_waits_for_the_next_one():
    progress = LifecycleProgress()
    reporter = progress.begin({"command": "boot", "profile": "sim", "operation_id": "b"})
    reporter.phase("Boot")
    first = progress.follow("b", since=0)
    assert first["operation"]["id"] == "b" and first["events"]
    seq = first["seq"]

    # Nothing new: the long poll waits, and wakes for the next step.
    def later():
        time.sleep(0.2)
        reporter.step("flight", "Open the flight record", "running")

    Thread(target=later).start()
    started = time.monotonic()
    second = progress.follow("b", since=seq, wait_sec=5.0)
    assert 0.1 < time.monotonic() - started < 3.0
    assert [event["step"]["id"] for event in second["events"]] == ["Boot/flight"]

    # A finished operation answers at once.
    reporter.finish(ok=True)
    last = progress.follow("b", since=progress.follow("b")["seq"], wait_sec=5.0)
    assert last["operation"]["state"] == "succeeded" and last["events"] == []


def test_follow_of_an_operation_on_its_way_waits_for_it():
    progress = LifecycleProgress()

    def queue_later():
        time.sleep(0.2)
        progress.queue({"command": "stop", "operation_id": "late"})

    Thread(target=queue_later).start()
    reply = progress.follow("late", since=0, wait_sec=5.0)
    assert reply["operation"]["id"] == "late" and reply["operation"]["state"] == "queued"


def test_a_held_open_operation_ends_with_its_clients_steps(monkeypatch):
    progress = LifecycleProgress()
    reporter = progress.begin({"command": "restart", "cold": True, "operation_id": "apply", "hold_open": True,
                               "title": "Apply pending constants"})
    reporter.phase("Boot")
    reporter.step("flight", "Open the flight record", "done")
    reporter.finish(ok=True)
    assert progress.snapshot("apply")["state"] == "running"

    progress.update("apply", steps=[{"key": "confirm", "label": "Confirm the constants", "state": "running",
                                     "phase": "Confirm"}])
    operation = progress.update("apply", steps=[{"key": "confirm", "state": "done", "phase": "Confirm",
                                                 "detail": "3 constants in force"}],
                                finish={"ok": True, "result": "3 constants in force."})
    assert operation["state"] == "succeeded" and operation["title"] == "Apply pending constants"
    assert _states(operation)["Confirm/confirm"] == "done"

    # A client that never finishes: failed after the bound.
    clock = {"now": 1000.0}
    progress = LifecycleProgress(monotonic=lambda: clock["now"])
    reporter = progress.begin({"command": "restart", "operation_id": "lost", "hold_open": True})
    reporter.finish(ok=True)
    clock["now"] += lifecycle_progress.HOLD_OPEN_TIMEOUT_S + 1
    lost = progress.snapshot("lost")
    assert lost["state"] == "failed" and "did not finish its own steps" in lost["error"]


def test_the_null_reporter_does_nothing():
    assert not NULL_REPORTER
    NULL_REPORTER.phase("Boot")
    assert NULL_REPORTER.step("x", "x", "running") is None
    NULL_REPORTER.finish(ok=True)


def test_a_reply_says_whether_the_command_succeeded():
    assert response_outcome({"ok": True, "result": {"success": True}}) == (True, None)
    assert response_outcome({"ok": True, "result": {"success": False, "error": "boom"}}) == (False, "boom")
    assert response_outcome({"ok": False, "error": "refused"}) == (False, "refused")


# -- the daemon -------------------------------------------------------------------------


class _ReportingManager:
    """A manager that reports steps like the real one."""

    booted = True

    def __init__(self):
        self.progress = None

    def _reporter(self):
        return self.progress or NULL_REPORTER

    async def restart(self, *, cold, select_nodes, include_dependencies):
        reporter = self._reporter()
        reporter.phase("Stop", operation="bringdown", final_transition="active")
        reporter.step("tf", "tf", "running", "deactivating", entity="tf")
        reporter.step("tf", None, "done", "inactive")
        reporter.phase("Start", operation="bringup", final_transition="active")
        reporter.step("tf", "tf", "running", "activating", entity="tf")
        await asyncio.sleep(0.3)
        reporter.step("tf", None, "done", "active")
        return {"success": True}

    def start(self, **kwargs):
        self._reporter().phase("Start")
        self._reporter().step("tf", "tf", "failed", "activate failed")
        return {"success": False, "error": "System start failed before all managed nodes reached ACTIVE."}

    def runtime_snapshot(self):
        return {"booted": True}


def _run_daemon(runtime, requests):
    """Dispatch requests from threads while the daemon's loop runs; their replies."""
    replies = {}

    async def exercise():
        loop_task = asyncio.create_task(runtime.run())
        threads = []
        for name, request in requests:
            thread = Thread(target=lambda name=name, request=request: replies.__setitem__(name, runtime.dispatch(request)))
            thread.start()
            threads.append(thread)
            await asyncio.sleep(0.05)
        while any(thread.is_alive() for thread in threads):
            await asyncio.sleep(0.02)
        runtime.stop()
        await loop_task

    asyncio.run(exercise())
    return replies


def test_every_lifecycle_command_is_an_operation_the_daemon_streams():
    manager = _ReportingManager()
    runtime = _DaemonRuntime(manager)
    request = {"command": "restart", "cold": False, "select_nodes": [], "include_dependencies": False,
               "operation_id": "warm-1", "source": "cli"}
    seen = []

    def follow():
        since = 0
        while True:
            reply = _progress_command(runtime.progress, {"command": "lifecycle_progress", "operation_id": "warm-1",
                                                         "since": since, "wait_sec": 2.0})
            assert reply["ok"]
            result = reply["result"]
            since = result["seq"]
            for event in result["events"]:
                if event.get("step"):
                    seen.append((event["step"]["id"], event["step"]["state"]))
            if result["operation"] and result["operation"]["state"] in ("succeeded", "failed"):
                return

    follower = Thread(target=follow)
    follower.start()
    replies = _run_daemon(runtime, [("restart", request)])
    follower.join(timeout=10)

    assert replies["restart"]["ok"] and replies["restart"]["operation_id"] == "warm-1"
    assert replies["restart"]["result"]["operation_id"] == "warm-1"
    # The follower saw each step's states live, in order.
    assert ("Start/tf", "running") in seen and seen[-1] == ("Start/tf", "done")
    assert seen.index(("Stop/tf", "done")) < seen.index(("Start/tf", "running"))
    operation = runtime.progress.snapshot("warm-1")
    assert operation["state"] == "succeeded" and operation["source"] == "cli"
    assert operation["title"] == "Restart (warm)"
    # The manager reports into nothing once the command ended.
    assert manager.progress is None


def test_a_failed_command_and_a_refused_one_are_failed_operations():
    class _Gate:
        def command_gate(self, command):
            if command == "shutdown":
                return {"ok": False, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS", "error": "PX4 log still downloading"}
            return None

    manager = _ReportingManager()
    runtime = _DaemonRuntime(manager, flight_data=_Gate())
    replies = _run_daemon(runtime, [
        ("start", {"command": "start", "activate": True, "select_nodes": [], "include_dependencies": False}),
        ("shutdown", {"command": "shutdown", "select_nodes": [], "include_dependencies": False}),
    ])
    start = runtime.progress.snapshot(replies["start"]["operation_id"])
    assert start["state"] == "failed" and "ACTIVE" in start["error"]
    assert _states(start) == {"Start/tf": "failed"}
    shutdown = runtime.progress.snapshot(replies["shutdown"]["operation_id"])
    assert shutdown["state"] == "failed" and shutdown["error"] == "PX4 log still downloading"


def test_a_queued_operation_says_what_it_waits_behind():
    manager = _ReportingManager()
    runtime = _DaemonRuntime(manager)
    snapshots = {}

    def watch():
        reply = _progress_command(runtime.progress, {"command": "lifecycle_progress", "operation_id": "second",
                                                     "wait_sec": 5.0})
        snapshots["second"] = reply["result"]["operation"]

    watcher = Thread(target=watch)
    watcher.start()
    _run_daemon(runtime, [
        ("first", {"command": "restart", "cold": False, "select_nodes": [], "include_dependencies": False}),
        ("second", {"command": "start", "activate": True, "select_nodes": [], "include_dependencies": False,
                    "operation_id": "second"}),
    ])
    watcher.join(timeout=10)
    assert snapshots["second"]["state"] == "queued" and snapshots["second"]["queued_behind"] == "restart"


def test_progress_requests_are_validated():
    progress = LifecycleProgress()
    assert _progress_command(None, {"command": "lifecycle_progress"})["ok"] is False
    assert _progress_command(progress, {"command": "lifecycle_progress_update"})["error"] == "operation_id is required"
    unknown = _progress_command(progress, {"command": "lifecycle_progress_update", "operation_id": "x", "steps": []})
    assert unknown["code"] == "LIFECYCLE_OPERATION_UNKNOWN"
    empty = _progress_command(progress, {"command": "lifecycle_progress"})
    assert empty["ok"] and empty["result"]["operation"] is None


# -- the system manager's steps ---------------------------------------------------------------


class _Snapshot(SimpleNamespace):
    pass


class _BootService:
    """A boot-level entity whose readiness the test drives."""

    def __init__(self, service_id, *, state="starting", ready=False):
        self.spec = SimpleNamespace(boot_scoped=True, ready_timeout_sec=30.0, service_id=service_id)
        self.service_id = service_id
        self.state = state
        self.ready = ready
        self.alive = False

    def start(self):
        self.alive = True
        return {"success": True, "already_running": False, "pid": 4242}

    def snapshot(self):
        detail = {"starting": "waiting for topic(s): /fmu/out/vehicle_status (3 s of 30 s)",
                  "exited": "exited with return code 1; restarting in 2.0 s"}.get(self.state)
        return _Snapshot(alive=self.alive and self.state != "exited", ready=self.state == "ready",
                         state=self.state if self.alive else "stopped", state_detail=detail,
                         ready_reason=detail or "ready", start_count=1, exit_count=0, pid=4242, generation=1,
                         last_returncode=None, command="agent")

    def destroy(self):
        self.alive = False


def _boot_manager(monkeypatch, *, on_boot_seconds=0.0, services=None):
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = False
    manager._profile_name = None
    manager._launch_generation = 0
    manager._entity_states = {}
    manager._service_runtimes = {}
    manager._launch_service = None
    manager._launch_task = None
    manager._supervisor = None
    manager._node = None
    manager._ensure_ros_runtime = lambda: None
    manager.tmux_session_spec = lambda: {}
    manager._return_with_health = lambda payload: payload
    manager._degraded_and_drifted_entities = lambda: {}
    manager.lifecycle_drift = lambda: {}

    class _FlightData:
        def on_boot(self, profile):
            time.sleep(on_boot_seconds)

        def open_flight(self):
            return ("2026-12-09_10-00-00Z", "/tmp/logs")

        def event(self, *args, **kwargs):
            pass

        def write_log(self, *args):
            pass

    manager._flight_data = _FlightData()

    class _Supervisor:
        def __init__(self, *_args, **_kwargs):
            pass

        def destroy(self):
            pass

    class _LaunchService:
        def include_launch_description(self, _description):
            return None

        async def run_async(self):
            # The launch starts the node processes.
            await asyncio.sleep(0.05)
            for state in manager._entity_states.values():
                state.alive = True
                state.start_count += 1
                state.generation = manager._launch_generation
            await asyncio.sleep(3600)

    def build_launch_description(profile_name, generation):
        with manager._lock:
            manager._entity_states = {key: EntityRuntimeState(entity_id=key) for key in ("tf", "mapper")}
        return object()

    def build_services(profile_name):
        manager._service_runtimes = dict(services or {})

    monkeypatch.setattr(system_manager_module, "Supervisor", _Supervisor)
    monkeypatch.setattr(system_manager_module, "LaunchService", _LaunchService)
    monkeypatch.setattr(system_manager_module, "get_system_profile",
                        lambda name: SimpleNamespace(name=name, build_supervision_config=lambda: {}))
    manager._build_launch_description = build_launch_description
    manager._build_services = build_services
    return manager


def test_runtime_status_answers_at_once_during_a_slow_boot(monkeypatch):
    """Item 9's root cause: the boot held the state lock (and the daemon's loop)
    while it opened the flight and built the launch graph and the supervisor,
    so ``runtime_status`` timed out after 2 s during every boot."""
    monkeypatch.setenv(system_manager_module.BOOT_SETTLE_ENV, "0.3")
    manager = _boot_manager(monkeypatch, on_boot_seconds=1.5)
    answered = []

    async def exercise():
        boot = asyncio.create_task(manager.boot("sim"))
        await asyncio.sleep(0.2)
        # While the flight opens: the status reader and the event loop are free.
        loop_started = time.monotonic()
        await asyncio.sleep(0.01)
        loop_delay = time.monotonic() - loop_started

        def read():
            started = time.monotonic()
            snapshot = manager.runtime_snapshot()
            answered.append((time.monotonic() - started, snapshot["booted"], snapshot["profile"]))

        reader = Thread(target=read)
        reader.start()
        while reader.is_alive():
            await asyncio.sleep(0.01)
        result = await boot
        manager._launch_task.cancel()
        return loop_delay, result

    loop_delay, result = asyncio.run(exercise())
    assert result["booted"] is True
    assert loop_delay < 0.2
    took, booted, profile = answered[0]
    assert took < 0.3, f"runtime_snapshot waited {took:.2f} s behind the boot"
    assert booted is False and profile == "sim"  # booting, not booted yet


def test_a_boot_reports_each_step_and_a_late_entity_as_waiting_not_failed(monkeypatch):
    monkeypatch.setenv(system_manager_module.BOOT_SETTLE_ENV, "0.6")
    agent = _BootService("micro_ros_agent", state="starting")
    server = _BootService("configuration_server", state="ready")
    manager = _boot_manager(monkeypatch, services={"micro_ros_agent": agent, "configuration_server": server})
    progress = LifecycleProgress()
    manager.progress = progress.begin({"command": "boot", "profile": "sim", "operation_id": "boot"})

    async def exercise():
        result = await manager.boot("sim")
        manager._launch_task.cancel()
        return result

    result = asyncio.run(exercise())
    manager.progress.finish(ok=True)
    operation = progress.snapshot("boot")
    steps = {step["id"]: step for step in operation["steps"]}
    assert result["booted"] is True
    assert steps["Boot/flight"]["state"] == "done" and "2026-12-09_10-00-00Z" in steps["Boot/flight"]["detail"]
    assert steps["Boot/prepare"]["state"] == "done"
    assert steps["Boot/processes"]["state"] == "done" and steps["Boot/processes"]["detail"] == "all 2 started"
    assert steps["Boot/service:configuration_server"]["state"] == "done"
    # Starting when the boot ended: waiting (start waits for it), no error.
    agent_step = steps["Boot/service:micro_ros_agent"]
    assert agent_step["state"] == "waiting" and "/fmu/out/vehicle_status" in agent_step["detail"]
    assert agent_step["label"] == "DDS agent (micro_ros_agent)"
    assert operation["state"] == "succeeded"
    assert any("iii system start waits for them" in warning for warning in operation["warnings"])
    assert not any(step["state"] == "failed" for step in operation["steps"])


def test_a_boot_entity_that_exits_is_failed(monkeypatch):
    monkeypatch.setenv(system_manager_module.BOOT_SETTLE_ENV, "0.3")
    agent = _BootService("arming_authority", state="exited")
    manager = _boot_manager(monkeypatch, services={"arming_authority": agent})
    progress = LifecycleProgress()
    manager.progress = progress.begin({"command": "boot", "profile": "sim", "operation_id": "boot"})

    async def exercise():
        await manager.boot("sim")
        manager._launch_task.cancel()

    asyncio.run(exercise())
    steps = {step["id"]: step for step in progress.snapshot("boot")["steps"]}
    assert steps["Boot/service:arming_authority"]["state"] == "failed"
    assert "exited" in steps["Boot/service:arming_authority"]["detail"]


def _start_manager():
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._entity_states = {
        "tf": EntityRuntimeState(entity_id="tf", alive=True, start_count=1),
        "mapper": EntityRuntimeState(entity_id="mapper", alive=True, start_count=1),
    }
    manager._supervisor = None
    manager.degraded_entities = lambda: {}
    return manager


def test_node_steps_follow_the_supervisors_transitions_and_a_dead_process_is_failed():
    manager = _start_manager()
    progress = LifecycleProgress()
    manager.progress = progress.begin({"command": "start", "operation_id": "s"})
    manager.progress.phase("Start", operation="bringup", final_transition="active")
    manager._declare_node_steps(["tf", "mapper"])
    assert _states(progress.snapshot("s")) == {"Start/tf": "pending", "Start/mapper": "pending"}

    manager._on_transition("tf", "bringup", "config", "begin", None)
    assert progress.snapshot("s")["steps"][0]["detail"] == "configuring"
    manager._on_transition("tf", "bringup", "config", "done", None)
    step = progress.snapshot("s")["steps"][0]
    assert (step["state"], step["detail"]) == ("running", "configured")  # not the target yet
    manager._on_transition("tf", "bringup", "active", "done", None)
    manager._on_transition("mapper", "bringup", "active", "already", None)
    states = progress.snapshot("s")["steps"]
    assert [(step["state"], step["detail"]) for step in states] == [("done", "active"), ("done", "already active")]

    # Its process exits during the start: the node is failed, never active.
    manager._make_process_exited_callback("mapper", 0)(SimpleNamespace(pid=None, returncode=-11), None)
    manager._verify_started({"success": True}, activate=True)
    steps = {step["id"]: step for step in progress.snapshot("s")["steps"]}
    assert steps["Start/mapper"]["state"] == "failed" and "exited" in steps["Start/mapper"]["detail"]
    assert steps["Start/verify"]["state"] == "failed" and "failed: mapper" in steps["Start/verify"]["detail"]


def test_a_failed_transition_and_a_degraded_optional_node():
    manager = _start_manager()
    manager.degraded_entities = lambda: {"mapper": {"capability": "powerline_mapping", "reason": "no radar"}}
    progress = LifecycleProgress()
    manager.progress = progress.begin({"command": "start", "operation_id": "s"})
    manager.progress.phase("Start", operation="bringup", final_transition="active")
    manager._on_transition("tf", "bringup", "active", "failed", "activate failed: timed out")
    manager._verify_started({"success": False}, activate=True)
    operation = progress.snapshot("s")
    steps = {step["id"]: step for step in operation["steps"]}
    assert steps["Start/tf"]["state"] == "failed" and steps["Start/tf"]["detail"] == "activate failed: timed out"
    assert steps["Start/mapper"]["state"] == "failed" and "degraded (optional): no radar" in steps["Start/mapper"]["detail"]
    assert any("powerline_mapping" in warning for warning in operation["warnings"])


def test_a_deactivated_node_is_failed_after_its_start():
    from lifecycle_msgs.msg import State

    manager = _start_manager()
    manager._supervisor = SimpleNamespace(
        cached_node_states=lambda: {"tf": SimpleNamespace(id=State.PRIMARY_STATE_INACTIVE, label="inactive"),
                                    "mapper": SimpleNamespace(id=State.PRIMARY_STATE_ACTIVE, label="active")},
    )
    progress = LifecycleProgress()
    manager.progress = progress.begin({"command": "start", "operation_id": "s"})
    manager.progress.phase("Start", operation="bringup", final_transition="active")
    manager._on_transition("tf", "bringup", "active", "done", None)
    manager._on_transition("mapper", "bringup", "active", "done", None)
    manager._verify_started({"success": True}, activate=True)
    steps = {step["id"]: step for step in progress.snapshot("s")["steps"]}
    assert steps["Start/tf"]["state"] == "failed" and steps["Start/tf"]["detail"] == "inactive, not active"
    assert steps["Start/mapper"]["state"] == "done"


def test_shutdown_steps_expect_exits_and_report_each_entity(monkeypatch):
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = True
    manager._launch_generation = 1
    manager._entity_states = {"tf": EntityRuntimeState(entity_id="tf", alive=True, pid=None, generation=1)}
    manager._launch_service = None
    manager._launch_task = None
    manager._flight_data = None
    manager._ensure_ros_runtime = lambda: None
    manager._return_with_health = lambda payload: payload
    manager.managed_node_ids = lambda: ["tf"]
    agent = _BootService("micro_ros_agent", state="ready")
    agent.alive = True
    manager._service_runtimes = {"micro_ros_agent": agent}

    class _Supervisor:
        def shutdown(self, **kwargs):
            manager._on_transition("tf", "bringdown", "active", "done", None)
            manager._on_transition("tf", "shutdown", "shutdown", "done", "finalized")
            # The process ends with the shutdown: no failure in this phase.
            manager._progress.entity_exited("tf", "its process exited (return code 0)")

        def destroy(self):
            pass

    manager._supervisor = _Supervisor()
    progress = LifecycleProgress()
    manager.progress = progress.begin({"command": "shutdown", "operation_id": "down"})
    result = asyncio.run(manager.shutdown_runtime(select_nodes=[], include_dependencies=False))
    assert result["success"] is True
    steps = {step["id"]: step for step in progress.snapshot("down")["steps"]}
    assert steps["Shut down/tf"]["state"] == "done" and steps["Shut down/tf"]["detail"] == "finalized"
    assert steps["Shut down/launch"]["state"] == "done"
    assert steps["Shut down/service:micro_ros_agent"]["state"] == "done"
    assert steps["Shut down/service:micro_ros_agent"]["detail"] == "stopped"


# -- the services' honest state -------------------------------------------------------------


def test_a_service_reports_starting_within_its_deadline_and_failure_after_it(tmp_path, monkeypatch):
    from iii_drone_supervision.service_manager import ServiceProcess
    from iii_drone_supervision.system_spec import SystemServiceSpec

    spec = SystemServiceSpec(
        service_id="demo_boot",
        command_factory=lambda profile: "sleep 30",
        ready_timeout_sec=0.5,
        restart_on_exit=False,
        scope="boot",
    )
    service = ServiceProcess(spec, "sim", None, tmp_path)
    monkeypatch.setattr(service._monitor, "readiness", lambda: (False, "waiting for topic(s): /x"))
    try:
        assert (service.snapshot().state, service.snapshot().state_detail) == ("stopped", "not started yet")
        service.start()
        starting = service.snapshot()
        assert starting.state == "starting" and "waiting for topic(s): /x" in starting.state_detail
        time.sleep(0.6)
        late = service.snapshot()
        assert late.state == "not_ready" and "deadline 0 s" not in late.state_detail
        assert "not ready" in late.state_detail
        service.stop()
        assert (service.snapshot().state, service.snapshot().state_detail) == ("stopped", "stopped")
    finally:
        service.destroy()

    exits = SystemServiceSpec(
        service_id="demo_exit",
        command_factory=lambda profile: "exit 3",
        restart_on_exit=False,
    )
    service = ServiceProcess(exits, "sim", None, tmp_path / "exit")
    try:
        service.start()
        deadline = time.monotonic() + 5.0
        while service.snapshot().state != "exited" and time.monotonic() < deadline:
            time.sleep(0.05)
        exited = service.snapshot()
        assert exited.state == "exited" and exited.state_detail == "exited with return code 3"
    finally:
        service.destroy()


def test_the_status_carries_each_services_state():
    manager = SystemManager.__new__(SystemManager)
    agent = _BootService("micro_ros_agent", state="starting")
    agent.alive = True
    manager._service_runtimes = {"micro_ros_agent": agent}
    status = manager._service_statuses()["micro_ros_agent"]
    assert status["state"] == "starting" and "/fmu/out/vehicle_status" in status["state_detail"]


def test_software_status_never_reads_the_software_in_a_status_reply(tmp_path):
    from iii_drone_supervision.flight_data.controller import FlightDataController

    reads = []
    gate = Event()

    def slow_software():
        reads.append("read")
        gate.wait(5.0)
        return {"source": "git", "summary": "abc1234"}

    controller = FlightDataController(root=tmp_path, software=slow_software, threads=False,
                                      link_factory=lambda: None)
    started = time.monotonic()
    status = controller.status_software()
    assert time.monotonic() - started < 0.5
    assert status == {"source": "pending", "summary": "being read"}
    assert reads == []
    # The housekeeping job reads it; status replies use it from then on.
    gate.set()
    controller.housekeeping()
    assert controller.status_software()["summary"] == "abc1234"
