"""Automatic recovery of entities that go down on their own (recovery.py).

2026-12-08: the cable camera's image stream stalled while usb_cam stayed
alive; the wrapper deactivated itself, nothing brought it back, the health
said ready for 18 minutes and mission selection was refused until a manual
restart. These tests cover the reasons, the tracker, and each way down (exit,
stall, deactivation) giving a not-ready health and then a recovery.
"""

from __future__ import annotations

import asyncio
from datetime import timedelta
from threading import Lock
import signal

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from lifecycle_msgs.msg import State

from iii_drone_supervision import system_daemon
from iii_drone_supervision.managed_node_wrapper import ManagedNodeWrapper, process_health_kind
from iii_drone_supervision.managed_process import ManagedProcess
from iii_drone_supervision.recovery import (
    FAULT_DRIFT,
    FAULT_HEALTH,
    FAULT_PROCESS,
    RecoveryTracker,
    RestartPolicy,
)
from iii_drone_supervision.system_manager import EntityRuntimeState, SystemManager
from iii_drone_supervision.system_spec import get_system_profile


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


# -- RestartPolicy and RecoveryTracker -------------------------------------------------


def test_the_backoff_doubles_from_two_to_thirty_seconds():
    policy = RestartPolicy()
    assert [policy.delay(attempt) for attempt in range(1, 7)] == [2.0, 4.0, 8.0, 16.0, 30.0, 30.0]
    assert policy.max_attempts == 5 and policy.stable_after_sec == 60.0


def test_a_fault_schedules_attempts_with_the_backoff_and_fails_after_five():
    clock = _Clock()
    tracker = RecoveryTracker(clock)
    event = tracker.fault("cable_camera", "topic silent", specificity=FAULT_HEALTH)
    assert event == {"event": "recovery_scheduled", "node": "cable_camera", "reason": "topic silent",
                     "attempt": 1, "max_attempts": 5, "delay_s": 2.0}
    assert tracker.due() == []
    clock.now += 2.0
    assert tracker.due() == ["cable_camera"]

    delays = []
    for attempt in range(1, 6):
        assert tracker.begin_attempt("cable_camera")["attempt"] == attempt
        assert tracker.state("cable_camera") == "recovering"
        event = tracker.attempt_failed("cable_camera", "no image")
        if event["event"] == "recovery_scheduled":
            delays.append(event["delay_s"])
            clock.now += event["delay_s"]
    assert delays == [4.0, 8.0, 16.0, 30.0]
    assert event["event"] == "recovery_failed" and event["attempts"] == 5
    assert tracker.state("cable_camera") == "failed"
    assert tracker.due() == []
    snapshot = tracker.snapshot()["cable_camera"]
    assert snapshot["state"] == "failed"
    assert "gave up after 5 of 5 attempts" in snapshot["detail"]
    assert "iii system restart --select-nodes cable_camera" in snapshot["detail"]

    # The operator's restart takes over.
    tracker.reset(["cable_camera"])
    assert tracker.state("cable_camera") == "ok" and tracker.snapshot() == {}


def test_the_most_specific_reason_wins_and_a_respawn_makes_the_attempt_due():
    clock = _Clock()
    tracker = RecoveryTracker(clock)
    tracker.fault("tf", "process killed by SIGKILL", specificity=FAULT_PROCESS)
    assert tracker.fault("tf", "lifecycle state unconfigured", specificity=FAULT_DRIFT) is None
    assert tracker.snapshot()["tf"]["reason"] == "process killed by SIGKILL"
    assert tracker.fault("tf", "topic /x silent 3.4 s (limit 2 s), pid 9 alive", specificity=FAULT_HEALTH) is None
    assert tracker.snapshot()["tf"]["reason"] == "topic /x silent 3.4 s (limit 2 s), pid 9 alive"
    assert tracker.due() == []
    tracker.fault("tf", "process respawned (pid 10)", specificity=FAULT_PROCESS, due_now=True)
    assert tracker.due() == ["tf"]
    # The respawned process's reason is not more specific than the wrapper's.
    assert tracker.snapshot()["tf"]["reason"] == "topic /x silent 3.4 s (limit 2 s), pid 9 alive"


def test_a_respawn_keeps_the_exit_as_the_reason():
    """SIM 2026-12-10: a killed wrapper showed "why: process respawned (pid N)"."""
    tracker = RecoveryTracker(_Clock())
    tracker.fault("sim_assets", "process killed by SIGKILL", specificity=FAULT_PROCESS)
    assert tracker.fault("sim_assets", "process respawned (pid 10)", specificity=FAULT_PROCESS, due_now=True) is None
    assert tracker.due() == ["sim_assets"]
    assert tracker.snapshot()["sim_assets"]["reason"] == "process killed by SIGKILL"
    # A respawn seen first (its exit unobserved) is the reason it has.
    tracker.fault("tf", "process respawned (pid 11)", specificity=FAULT_PROCESS, due_now=True)
    assert tracker.snapshot()["tf"]["reason"] == "process respawned (pid 11)"


def test_a_recovery_that_holds_ends_the_episode_and_one_that_does_not_continues_it():
    clock = _Clock()
    tracker = RecoveryTracker(clock)
    tracker.fault("tf", "exit", specificity=FAULT_PROCESS)
    clock.now += 2.0
    tracker.begin_attempt("tf")
    assert tracker.attempt_succeeded("tf")["event"] == "node_recovered"
    # Down again within 60 s: attempt 2 with the longer delay.
    clock.now += 10.0
    event = tracker.fault("tf", "exit", specificity=FAULT_PROCESS)
    assert (event["attempt"], event["delay_s"]) == (2, 4.0)
    clock.now += 4.0
    tracker.begin_attempt("tf")
    tracker.attempt_succeeded("tf")
    assert tracker.snapshot()["tf"]["state"] == "ok"
    # Held for 60 s: forgotten; the next fault starts again at attempt 1.
    clock.now += 60.0
    assert tracker.snapshot() == {}
    event = tracker.fault("tf", "exit", specificity=FAULT_PROCESS)
    assert (event["attempt"], event["delay_s"]) == (1, 2.0)


def test_the_respawn_delay_follows_the_backoff():
    clock = _Clock()
    tracker = RecoveryTracker(clock)
    policy = RestartPolicy()
    assert tracker.respawn_delay("tf", policy) == 2.0
    tracker.fault("tf", "exit", specificity=FAULT_PROCESS, policy=policy)
    assert tracker.respawn_delay("tf", policy) == 2.0
    clock.now += 2.0
    tracker.begin_attempt("tf")
    assert tracker.respawn_delay("tf", policy) == 4.0
    for _ in range(4):
        tracker.attempt_failed("tf", "again")
        clock.now += 30.0
        tracker.begin_attempt("tf")
    tracker.attempt_failed("tf", "again")
    assert tracker.state("tf") == "failed"
    assert tracker.respawn_delay("tf", policy) == 30.0


# -- ManagedProcess.health(): why it is not running -------------------------------------


class _Logger:
    def __init__(self):
        self.messages = []

    def __getattr__(self, level):
        return lambda message: self.messages.append((level, message))


class _Time:
    def __init__(self, seconds):
        self.seconds = seconds

    def __sub__(self, other):
        return type("Duration", (), {"nanoseconds": int((self.seconds - other.seconds) * 1e9)})()


class _Node:
    def __init__(self):
        self.logger = _Logger()
        self.time = 100.0

    def get_logger(self):
        return self.logger

    def get_clock(self):
        node = self
        return type("Clock", (), {"now": lambda self: _Time(node.time)})()


class _Process:
    def __init__(self, pid=321, returncode=None):
        self.pid = pid
        self.returncode = returncode

    def poll(self):
        return self.returncode


def _managed_process(monitor=None):
    process = ManagedProcess.__new__(ManagedProcess)
    process._parent_node = _Node()
    process._is_started = True
    process._process = _Process()
    process._last_exit = None
    process._started_at = _Time(100.0)
    monitors = [monitor] if monitor else None
    process.process_management_configuration = type("Config", (), {"process_monitor_command": monitors})()
    process._monitor_topic_configs = [monitor] if monitor else []
    process._last_monitor_message_ok_times = [None] if monitor else []
    process._last_monitor_message_ok_time_locks = [Lock()] if monitor else []
    process._monitor_problems = [None] if monitor else []
    process._monitor_problems_warned = set()
    return process


CAMERA_MONITOR = {"type": "topic", "topic": "/sensor/cable_camera/image_raw",
                  "message_type": "sensor_msgs/msg/Image", "timeout_sec": 2}


def test_health_tells_an_exit_and_a_signal_apart():
    process = _managed_process()
    assert process.health() == (True, "running (pid 321)")
    assert process.is_running() is True
    process._process.returncode = 1
    assert process.health() == (False, "exited with rc 1")
    assert process.is_running() is False
    process._process.returncode = -signal.SIGKILL
    assert process.health() == (False, "killed by SIGKILL")


def test_health_reports_a_silent_topic_with_its_duration_and_limit():
    process = _managed_process(dict(CAMERA_MONITOR))
    process._parent_node.time = 101.5
    assert process.health() == (
        False,
        "no valid message on topic /sensor/cable_camera/image_raw since the start 1.5 s (limit 2 s), pid 321 alive",
    )
    process._monitor_topic_callback(object(), topic_monitor_index=0)
    assert process.health()[0] is True
    # The 2026-12-08 stall: usb_cam alive, no image.
    process._parent_node.time += 3.4
    assert process.health() == (
        False, "topic /sensor/cable_camera/image_raw silent 3.4 s (limit 2 s), pid 321 alive"
    )


def test_a_failing_check_field_is_warned_once_and_named_in_the_reason():
    monitor = {**CAMERA_MONITOR, "check_field": "header.frame_id", "check_value": "camera"}
    process = _managed_process(monitor)
    message = type("Message", (), {})()
    process._monitor_topic_callback(message, topic_monitor_index=0)
    process._monitor_topic_callback(message, topic_monitor_index=0)
    warnings = [text for level, text in process._parent_node.logger.messages if level == "warn"]
    assert len(warnings) == 1 and "check_field 'header.frame_id'" in warnings[0]
    process._parent_node.time += 3.0
    ok, reason = process.health()
    assert ok is False and "AttributeError" in reason and "check_field 'header.frame_id'" in reason
    assert process_health_kind(reason) == "check_failed"
    # A wrong value is named too.
    header = type("Header", (), {"frame_id": "other"})()
    process._monitor_topic_callback(type("Message", (), {"header": header})(), topic_monitor_index=0)
    assert "is 'other', wanted 'camera'" in process.health()[1]


# -- the wrapper reports why before it deactivates --------------------------------------


class _Publisher:
    def __init__(self):
        self.published = []

    def publish(self, message):
        self.published.append(message)


def test_the_wrapper_logs_and_publishes_the_reason_before_it_deactivates():
    process = _managed_process(dict(CAMERA_MONITOR))
    process._parent_node.time = 104.0
    wrapper = ManagedNodeWrapper.__new__(ManagedNodeWrapper)
    wrapper.process_management_configuration = type(
        "Config", (), {"node_name": "cable_camera_manager", "node_namespace": "managed_nodes",
                       "path": "/share/cable_camera.yaml", "process_monitor_period": timedelta(seconds=1)}
    )()
    wrapper.managed_process = process
    wrapper.process_monitor_timer = None
    wrapper._error = False
    wrapper._process_monitor_active = True
    wrapper._logger = _Logger()
    wrapper.get_logger = lambda: wrapper._logger
    wrapper._process_health_publisher = _Publisher()
    order = []
    wrapper._process_health_publisher.publish = lambda message: order.append(("published", message))
    wrapper.trigger_deactivate = lambda: order.append(("deactivate", None))

    ManagedNodeWrapper.process_monitor_callback(wrapper)

    assert [step for step, _ in order] == ["published", "deactivate"]
    status = order[0][1]
    assert status.level == DiagnosticStatus.ERROR
    assert status.name == "/managed_nodes/cable_camera_manager"
    assert status.message.startswith("no valid message on topic /sensor/cable_camera/image_raw")
    values = {item.key: item.value for item in status.values}
    assert values["kind"] == "stalled" and values["process_pid"] == "321" and values["wrapper_pid"]
    errors = [text for level, text in wrapper._logger.messages if level == "error"]
    assert errors and errors[0].startswith("Process health check failed: no valid message on topic")


# -- the system manager: exit, stall and deactivation each lead to recovery -------------


class _FlightData:
    def __init__(self):
        self.events = []
        self.logs = {}

    def event(self, name, **fields):
        self.events.append((name, fields))

    def write_log(self, entity_id, text):
        self.logs[entity_id] = self.logs.get(entity_id, "") + (text.decode() if isinstance(text, bytes) else text)

    def open_flight(self):
        return None


def _state(state_id, label):
    state = State()
    state.id = state_id
    state.label = label
    return state


ACTIVE = _state(State.PRIMARY_STATE_ACTIVE, "active")
INACTIVE = _state(State.PRIMARY_STATE_INACTIVE, "inactive")


class _Supervisor:
    """The supervisor as the recovery uses it; ``activate_ok`` decides the attempt."""

    def __init__(self, keys):
        self.observations = {key: (ACTIVE, "event", 0.0) for key in keys}
        self.activate_ok = True
        self.starts = []
        self._degraded = {}

    def lifecycle_observations(self):
        return dict(self.observations)

    def lifecycle_settled(self):
        return True

    def degraded_nodes(self):
        return dict(self._degraded)

    def cached_node_states(self):
        return {key: state for key, (state, _source, _age) in self.observations.items()}

    def refresh_node_state(self, key):
        return self.actual.get(key) if hasattr(self, "actual") else None

    def wait_for_managed_nodes(self, node_keys=None, timeout_sec=None, on_wait=None):
        return True, []

    def start(self, **kwargs):
        self.starts.append(kwargs)
        for key in kwargs["select_nodes"]:
            self.observations[key] = (ACTIVE if self.activate_ok else INACTIVE, "event", 0.0)
        return self.activate_ok, [{"key": key, "transition": "active"} for key in kwargs["select_nodes"]]

    def invalidate_node_state(self, key):
        pass


def _manager(profile="real", keys=("cable_camera", "mission_executor", "tf")):
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = True
    manager._profile_name = profile
    manager._node = None
    manager._ensure_ros_runtime = lambda: None
    manager._entity_states = {
        key: EntityRuntimeState(entity_id=key, alive=True, desired_active=True, pid=100 + index,
                                start_count=1, generation=1)
        for index, key in enumerate(keys)
    }
    manager._service_statuses = lambda: {"micro_ros_agent": {"ready": True, "reason": "ready"}}
    manager._supervisor = _Supervisor(keys)
    manager._flight_data = _FlightData()
    clock = _Clock()
    manager._recovery = RecoveryTracker(clock)
    manager._clock = clock
    profile_spec = get_system_profile(profile)
    manager._node_entities = {
        f"{entity.managed_node.node_namespace.rstrip('/')}/{entity.managed_node.node_name}": entity.entity_id
        for entity in profile_spec.managed_entities()
    }
    return manager


def _events(manager, *names):
    return [(name, fields) for name, fields in manager._flight_data.events if not names or name in names]


def _health(manager):
    return manager.health_status_message()


def _subsystem(message, key):
    return next(subsystem for subsystem in message.subsystems if subsystem.subsystem_id == key)


def _run_due(manager):
    manager._clock.now += 60.0
    due = manager.recovery_due()
    assert due, "an attempt is due"
    return manager.run_recovery_attempt(due[0])


def _process_health(name, reason, wrapper_pid, *, ok=False, kind="stalled"):
    status = DiagnosticStatus()
    status.level = DiagnosticStatus.OK if ok else DiagnosticStatus.ERROR
    status.name = name
    status.message = reason
    status.values = [KeyValue(key="wrapper_pid", value=str(wrapper_pid)), KeyValue(key="kind", value=kind)]
    return status


def test_a_stalled_camera_is_not_ready_with_its_reason_and_then_recovered():
    manager = _manager()
    assert _health(manager).ready is True

    # The wrapper reports the stall (before its transition event).
    reason = "topic /sensor/cable_camera/image_raw silent 3.4 s (limit 2 s), pid 555 alive"
    manager._on_process_health(_process_health("/managed_nodes/cable_camera_manager", reason, 100))
    manager._supervisor.observations["cable_camera"] = (INACTIVE, "event", 0.1)
    manager._report_lifecycle_drift()

    message = _health(manager)
    assert message.ready is False
    assert message.degraded_reasons[0] == (
        f"cable_camera: recovering: {reason}; automatic recovery attempt 1 of 5 in 2 s"
    )
    camera = _subsystem(message, "cable_camera")
    assert camera.ready is False and camera.status == camera.STATUS_DEGRADED
    snapshot = manager.runtime_snapshot()
    assert snapshot["managed_nodes"]["cable_camera"] == "degraded"
    assert snapshot["degraded_entities"]["cable_camera"]["recovery"] == "pending"
    assert snapshot["recovery"]["cable_camera"]["reason"] == reason
    assert manager.status()["recovery"]["cable_camera"]["state"] == "pending"

    result = _run_due(manager)
    assert result == {"success": True, "entity": "cable_camera", "attempt": 1}
    assert manager._supervisor.starts[-1]["keep_dependents_active"] is True
    assert _health(manager).ready is True
    assert [name for name, _ in _events(manager)] == ["recovery_scheduled", "recovery_attempt", "node_recovered"]
    recovered = _events(manager, "node_recovered")[0][1]
    assert recovered["node"] == "cable_camera" and recovered["reason"] == reason and recovered["attempt"] == 1


def test_a_process_exit_of_a_required_entity_makes_the_system_not_active_until_recovered():
    manager = _manager()
    exited = SystemManager._make_process_exited_callback(manager, "tf", 1)
    exited(type("Event", (), {"pid": 102, "returncode": -9})(), None)

    snapshot = manager.runtime_snapshot()
    assert snapshot["active"] is False
    assert snapshot["managed_nodes"]["tf"] == "inactive"
    message = _health(manager)
    assert message.ready is False and message.system_active is False
    assert message.degraded_reasons[0].startswith("tf: recovering: process killed by SIGKILL;")
    assert _events(manager, "recovery_scheduled")[0][1]["reason"] == "process killed by SIGKILL"

    # Launch respawns it: the attempt is due at once and activates it.
    started = SystemManager._make_process_started_callback(manager, "tf", 1)
    started(type("Event", (), {"pid": 777})(), None)
    assert manager.recovery_due() == ["tf"]
    assert manager.run_recovery_attempt("tf")["success"] is True
    assert manager.runtime_snapshot()["active"] is True
    assert _health(manager).ready is True


def test_a_node_that_deactivated_without_a_reason_is_recovered_from_its_lifecycle_state():
    manager = _manager()
    manager._supervisor.observations["mission_executor"] = (INACTIVE, "query", 2.0)
    manager._report_lifecycle_drift()

    message = _health(manager)
    assert message.ready is False
    assert message.degraded_reasons[0].startswith(
        "mission_executor: recovering: lifecycle state inactive (per query 2 s ago), not active as wanted"
    )
    assert _run_due(manager)["success"] is True
    assert _health(manager).ready is True


def test_a_wrong_state_answer_does_not_transition_an_active_node():
    """SIM 2026-12-10: get_state said "unconfigured" for an ACTIVE maneuver_controller;
    the attempt sent configure to it and to its active dependencies."""
    manager = _manager()
    manager._supervisor.observations["mission_executor"] = (_state(State.PRIMARY_STATE_UNCONFIGURED, "unconfigured"),
                                                           "query", 0.0)
    manager._report_lifecycle_drift()
    assert _health(manager).ready is False
    manager._supervisor.actual = {"mission_executor": ACTIVE}
    assert _run_due(manager)["success"] is True
    assert manager._supervisor.starts == []
    assert [name for name, _ in _events(manager)][-1] == "node_recovered"


def test_a_camera_that_stays_down_fails_after_five_attempts_with_an_error_health():
    manager = _manager()
    manager._supervisor.activate_ok = False
    manager._supervisor.observations["cable_camera"] = (INACTIVE, "event", 0.0)
    manager._report_lifecycle_drift()
    for _ in range(5):
        result = _run_due(manager)
        assert result["success"] is False
    assert manager.recovery_due() == []
    message = _health(manager)
    assert message.ready is False
    assert message.system_state == message.SYSTEM_STATE_ERROR
    assert _subsystem(message, "cable_camera").status == 4  # STATUS_ERROR
    assert message.degraded_reasons[0].startswith("cable_camera: failed: ")
    assert "gave up after 5 of 5 attempts" in message.degraded_reasons[0]
    names = [name for name, _ in _events(manager)]
    assert names.count("recovery_attempt") == 5
    assert names[-1] == "recovery_failed"
    assert _events(manager, "recovery_failed")[0][1]["attempts"] == 5

    # The operator's start resets it: nothing pending, nothing failed.
    manager._start_stack = lambda **_kwargs: {"success": True, "managed_nodes": []}
    manager._verify_started = lambda *_args, **_kwargs: None
    manager._declare_start_nodes = lambda *_args: None
    manager._boot_service_ids = lambda: set()
    manager.start(activate=True, select_nodes=["cable_camera"], include_dependencies=False)
    assert manager.recovery_status() == {}


def test_an_operator_stop_is_not_recovered():
    manager = _manager()
    manager._set_desired_active(["tf"], False)
    exited = SystemManager._make_process_exited_callback(manager, "tf", 1)
    exited(type("Event", (), {"pid": 102, "returncode": 0})(), None)
    assert manager.recovery_status() == {}
    assert _events(manager, "recovery_scheduled") == []


def test_a_process_health_report_of_an_earlier_wrapper_process_is_ignored():
    manager = _manager()
    # Transient local: the sample of the wrapper before its respawn.
    manager._on_process_health(_process_health("/managed_nodes/cable_camera_manager", "exited with rc 1", 4242))
    assert manager.recovery_status() == {}
    # An OK report clears nothing and schedules nothing.
    manager._on_process_health(_process_health("/managed_nodes/cable_camera_manager", "running (pid 9)", 100, ok=True))
    assert manager.recovery_status() == {}
    assert manager.status()["processes"]["cable_camera"]["process_health"]["ok"] is True


def test_the_respawn_delay_of_a_crashing_process_follows_the_backoff():
    manager = _manager(keys=("tf",))

    class _Action:
        _ExecuteLocal__respawn_delay = 2.0

    action = _Action()
    manager._launch_actions = {"tf": action}
    exited = SystemManager._make_process_exited_callback(manager, "tf", 1)
    exited(type("Event", (), {"pid": 100, "returncode": 1})(), None)
    assert action._ExecuteLocal__respawn_delay == 2.0
    manager._recovery.make_due("tf")
    manager._clock.now += 2.0
    manager._recovery.begin_attempt("tf")
    manager._update_respawn_delays()
    assert action._ExecuteLocal__respawn_delay == 4.0
    manager._reset_recovery()
    assert action._ExecuteLocal__respawn_delay == 2.0


# -- the daemon runs the attempts as lifecycle operations --------------------------------


class _RecoveringManager:
    def __init__(self):
        self.progress = None
        self.booted = True
        self.attempts = []
        self.due = ["cable_camera"]

    def recovery_due(self):
        return list(self.due)

    def next_recovery_attempt(self, entity_id):
        return 2, 5, "topic silent"

    def run_recovery_attempt(self, entity_id):
        assert self.progress is not None
        self.progress.step("verify", "Verify the node", "done", "ACTIVE again")
        self.attempts.append(entity_id)
        self.due = []
        return {"success": True, "entity": entity_id, "attempt": 2}


class _Holds:
    def __init__(self):
        self.holds = []

    def hold(self, owner, reason):
        self.holds.append(owner)

    def release(self, owner):
        pass


def test_the_daemon_runs_a_due_attempt_as_a_recover_operation_without_an_arming_hold():
    manager = _RecoveringManager()
    holds = _Holds()
    runtime = system_daemon._DaemonRuntime(manager, arming_holds=holds)
    seen_lifecycle = []
    original = manager.run_recovery_attempt

    def attempt(entity_id):
        seen_lifecycle.append(runtime.lifecycle_commands())
        return original(entity_id)

    manager.run_recovery_attempt = attempt

    async def run_once():
        task = asyncio.create_task(runtime.run())
        for _ in range(100):
            await asyncio.sleep(0.02)
            if manager.attempts:
                break
        runtime.stop()
        await task

    asyncio.run(run_once())

    assert manager.attempts == ["cable_camera"]
    assert seen_lifecycle == [["recover"]]  # a PX4 reboot waits for it
    assert runtime.lifecycle_commands() == []
    assert holds.holds == []
    operation = runtime.progress.snapshot()
    assert operation["command"] == "recover"
    assert operation["title"] == "Automatic recovery (cable_camera, attempt 2 of 5)"
    assert operation["source"] == "auto-recovery"
    assert operation["state"] == "succeeded"


def test_a_dead_wrapper_does_not_leave_its_wrapped_process_group_running(monkeypatch):
    import iii_drone_supervision.system_manager as system_manager_module

    manager = _manager()
    killed = []
    monkeypatch.setattr(system_manager_module.os, "killpg", lambda pgid, sig: killed.append((pgid, sig)))
    running = _process_health("/managed_nodes/cable_camera_manager", "running (pid 4711)", 100, ok=True,
                              kind="running")
    running.values.append(KeyValue(key="process_pid", value="4711"))
    manager._on_process_health(running)

    exited = SystemManager._make_process_exited_callback(manager, "cable_camera", 1)
    exited(type("Event", (), {"pid": 100, "returncode": -9})(), None)

    assert killed == [(4711, signal.SIGKILL)]
    assert "killed the process group 4711" in manager._flight_data.logs["cable_camera"]


def test_a_group_stopped_on_purpose_is_not_killed_again(monkeypatch):
    import iii_drone_supervision.system_manager as system_manager_module

    manager = _manager()
    killed = []
    monkeypatch.setattr(system_manager_module.os, "killpg", lambda pgid, sig: killed.append((pgid, sig)))
    running = _process_health("/managed_nodes/cable_camera_manager", "running (pid 4711)", 100, ok=True)
    running.values.append(KeyValue(key="process_pid", value="4711"))
    manager._on_process_health(running)
    stopped = _process_health("/managed_nodes/cable_camera_manager", "stopped", 100, kind="stopped")
    stopped.level = DiagnosticStatus.STALE
    manager._on_process_health(stopped)
    assert manager.recovery_status() == {}

    exited = SystemManager._make_process_exited_callback(manager, "cable_camera", 1)
    exited(type("Event", (), {"pid": 100, "returncode": 0})(), None)
    assert killed == []


def test_the_health_is_republished_every_second_while_booted():
    class _Node:
        def __init__(self):
            self.timers = []
            self.destroyed = []

        def create_timer(self, period, callback, callback_group=None):
            timer = type("Timer", (), {"cancel": lambda self: None, "period": period, "callback": callback})()
            self.timers.append(timer)
            return timer

        def destroy_timer(self, timer):
            self.destroyed.append(timer)

    manager = SystemManager.__new__(SystemManager)
    manager._node = _Node()
    manager._health_publisher = object()
    manager._start_health_timer()
    manager._start_health_timer()  # once
    assert [timer.period for timer in manager._node.timers] == [1.0]
    published = []
    manager.publish_health_status = lambda: published.append(True)
    manager._node.timers[0].callback()
    assert published == [True]
    manager._stop_health_timer()
    assert manager._node.destroyed == manager._node.timers


def test_an_entity_exit_during_the_daemons_stop_is_no_fault():
    """SIGTERM: the daemon is stopping first; its children's exits are its stop, never recovered."""
    manager = _manager()
    manager.begin_daemon_stop()
    exited = SystemManager._make_process_exited_callback(manager, "tf", 1)
    exited(type("Event", (), {"pid": 102, "returncode": -15})(), None)

    assert [(name, fields["reason"]) for name, fields in _events(manager)] == [
        ("node_stopped", "daemon stop (return code -15)")]
    assert manager.recovery_due() == []
    assert not _events(manager, "recovery_scheduled", "node_recovered")
