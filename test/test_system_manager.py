from lifecycle_msgs.msg import State
from launch import LaunchContext
from launch.actions import ExecuteProcess, GroupAction, SetEnvironmentVariable
from launch.utilities import perform_substitutions
from types import SimpleNamespace
from threading import Lock
import asyncio
import subprocess
import pytest

from iii_drone_supervision.system_manager import EntityRuntimeState, SystemManager
import iii_drone_supervision.system_manager as system_manager_module


@pytest.fixture(autouse=True)
def _no_ros_runtime(monkeypatch):
    """The managers here are built with __new__ and never boot ROS: the lazy
    _ensure_ros_runtime would create a real system_manager node and health
    publisher in the inherited ROS domain (a live stack's) and publish half
    built health states from managers without a lock."""
    monkeypatch.setattr(SystemManager, "_ensure_ros_runtime", lambda self: None)


class _FlightData:
    """Records what the manager hands the flight data module."""

    def __init__(self, logs_dir=None):
        self.logs = {}
        self.events = []
        self.logs_dir = logs_dir
        self.boots = []
        self.shutdowns = 0

    def write_log(self, entity_id, text):
        if isinstance(text, bytes):
            text = text.decode()
        self.logs[entity_id] = self.logs.get(entity_id, "") + text

    def event(self, name, **fields):
        self.events.append((name, fields))

    def log_dir(self, entity_id):
        return f"{self.logs_dir}/{entity_id}"

    def open_flight(self):
        return ("2026-12-02_14-02-10Z", str(self.logs_dir)) if self.logs_dir else None

    def on_boot(self, profile):
        self.boots.append(profile)

    def on_shutdown(self):
        self.shutdowns += 1


def test_launch_description_propagates_selected_profile_to_children(tmp_path, monkeypatch):
    entity = SimpleNamespace(
        entity_id="configuration_server",
        launch_factory=lambda _profile_name, environment=None: ExecuteProcess(cmd=["true"], additional_env=environment),
    )
    profile = SimpleNamespace(entities=(entity,), entity_map=lambda: {"configuration_server": entity}, service_map=dict)
    manager = SystemManager.__new__(SystemManager)
    manager._make_process_started_callback = lambda *_args: lambda *_callback_args: None
    manager._make_process_io_callback = lambda *_args: lambda *_callback_args: None
    manager._make_process_exited_callback = lambda *_args: lambda *_callback_args: None
    manager._flight_data = _FlightData(tmp_path / "flight" / "logs")

    monkeypatch.setattr(system_manager_module, "get_system_profile", lambda _name: profile)
    monkeypatch.setattr(system_manager_module, "resolve_ros_params_file", lambda _name: "/tmp/hil.yaml")

    description = manager._build_launch_description("hil", generation=1)
    group = next(action for action in description.entities if isinstance(action, GroupAction))
    context = LaunchContext()
    process = next(action for action in group.get_sub_entities() if isinstance(action, ExecuteProcess))
    environment = {
        perform_substitutions(context, name): perform_substitutions(context, value)
        for name, value in process.process_description.additional_env
    }
    # Only the process gets them, never the daemon (no SetEnvironmentVariable).
    assert not any(isinstance(action, SetEnvironmentVariable) for action in group.get_sub_entities())

    assert environment["III_SYSTEM_PROFILE"] == "hil"
    # The process marker of the post-shutdown sweep (process_sweep).
    import os
    from pathlib import Path
    assert environment["III_SUPERVISED_RUNTIME"] == str(Path(os.environ["III_SYSTEM_RUNTIME_DIR"]).resolve())
    assert environment["III_SUPERVISED_ENTITY"] == "configuration_server"
    # Node logs are the daemon's captured output; no per-entity ROS log dir.
    assert "ROS_LOG_DIR" not in environment
    assert not any(name.startswith("III_SESSION") for name in environment)
    assert manager.log_dir("configuration_server") == str(tmp_path / "flight" / "logs" / "configuration_server")
    with pytest.raises(KeyError):
        manager.log_dir("not_an_entity")


class _ProcessEvent:
    pid = 42
    returncode = 0
    text = b"traceback line\n"


def test_process_callbacks_update_entity_runtime_state(tmp_path):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "trajectory_generator": EntityRuntimeState(entity_id="trajectory_generator"),
    }

    manager._flight_data = _FlightData()
    manager._booted = True
    start_callback = SystemManager._make_process_started_callback(manager, "trajectory_generator", 1)
    exit_callback = SystemManager._make_process_exited_callback(manager, "trajectory_generator", 1)

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager._lock = _NullLock()

    start_callback(_ProcessEvent(), None)
    assert manager._entity_states["trajectory_generator"].alive is True
    assert manager._entity_states["trajectory_generator"].start_count == 1
    assert manager._entity_states["trajectory_generator"].pid == 42
    assert "RUN START" in manager._flight_data.logs["trajectory_generator"]
    # The first start of a process: the flight expects its log from now on.
    assert manager._flight_data.events == [("process_started", {"node": "trajectory_generator", "pid": 42})]

    exit_callback(_ProcessEvent(), None)
    assert manager._entity_states["trajectory_generator"].alive is False
    assert manager._entity_states["trajectory_generator"].pid is None
    assert manager._entity_states["trajectory_generator"].exit_count == 1
    assert "RUN END" in manager._flight_data.logs["trajectory_generator"]
    assert manager._flight_data.events == [
        ("process_started", {"node": "trajectory_generator", "pid": 42}),
        ("node_stopped", {"node": "trajectory_generator", "reason": "process exited (return code 0)"}),
    ]


def test_respawned_desired_active_process_schedules_lifecycle_recovery(tmp_path, monkeypatch):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "mission_executor": EntityRuntimeState(
            entity_id="mission_executor",
            alive=False,
            start_count=1,
            desired_active=True,
        ),
    }

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager._lock = _NullLock()
    manager._booted = True
    manager._supervisor = object()
    manager._flight_data = _FlightData()
    callback = SystemManager._make_process_started_callback(manager, "mission_executor", 3)
    callback(_ProcessEvent(), None)

    # No thread of its own any more: the daemon runs the attempt as an
    # operation, at once (launch already waited its respawn delay).
    assert manager.recovery_due() == ["mission_executor"]
    assert manager._flight_data.events == [
        ("node_started", {"node": "mission_executor", "reason": "process respawned", "pid": 42}),
        ("recovery_scheduled", {"node": "mission_executor", "reason": "process respawned (pid 42)",
                                "attempt": 1, "max_attempts": 5, "delay_s": 0.0}),
    ]
    assert manager.recovery_status()["mission_executor"]["state"] == "pending"


def test_first_process_start_does_not_schedule_lifecycle_recovery(tmp_path, monkeypatch):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "mission_executor": EntityRuntimeState(
            entity_id="mission_executor",
            desired_active=True,
        ),
    }

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager._lock = _NullLock()
    manager._booted = True
    manager._supervisor = object()

    callback = SystemManager._make_process_started_callback(manager, "mission_executor", 3)
    callback(_ProcessEvent(), None)

    assert manager.recovery_due() == []


def test_health_status_message_aggregates_services_and_processes(monkeypatch):
    class _FakeSubsystemHealthStatus:
        STATUS_OK = 1
        STATUS_DEGRADED = 2
        STATUS_UNAVAILABLE = 3

        def __init__(self):
            self.subsystem_id = ""
            self.label = ""
            self.ready = False
            self.degraded = False
            self.status = 0
            self.reason = ""
            self.degraded_reasons = []
            self.owner = ""

    class _FakeSystemHealthStatus:
        SYSTEM_STATE_STOPPED = 1
        SYSTEM_STATE_RUNNING = 3
        SYSTEM_STATE_READY = 4
        SYSTEM_STATE_DEGRADED = 5

        def __init__(self):
            self.profile = ""
            self.system_state = 0
            self.daemon_ready = False
            self.runtime_booted = False
            self.system_active = False
            self.ready = False
            self.degraded = False
            self.degraded_reasons = []
            self.managed_node_count = 0
            self.active_managed_node_count = 0
            self.service_count = 0
            self.ready_service_count = 0
            self.subsystems = []

    monkeypatch.setattr(system_manager_module, "SubsystemHealthStatus", _FakeSubsystemHealthStatus)
    monkeypatch.setattr(system_manager_module, "SystemHealthStatus", _FakeSystemHealthStatus)

    manager = SystemManager.__new__(SystemManager)
    manager._node = None
    manager.runtime_snapshot = lambda: {
        "booted": True,
        "profile": "sim",
        "managed_nodes": {"mission": "active", "perception": "inactive"},
        "services": {
            "micro_ros_agent": {"ready": True, "reason": "ready"},
            "px4_gazebo": {"ready": False, "reason": "waiting for Gazebo"},
        },
        "processes": {
            "mission": {"alive": True},
            "perception": {"alive": False},
        },
    }

    message = manager.health_status_message()

    assert message.profile == "sim"
    assert message.runtime_booted is True
    assert message.system_active is False
    assert message.service_count == 2
    assert message.ready_service_count == 1
    assert message.degraded is True
    assert "px4_gazebo: waiting for Gazebo" in message.degraded_reasons
    assert any(subsystem.subsystem_id == "perception" for subsystem in message.subsystems)


def test_runtime_snapshot_requires_live_desired_processes_and_ready_services():
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = True
    manager._profile_name = "sim"
    manager._entity_states = {
        "mission": EntityRuntimeState(
            entity_id="mission",
            alive=True,
            desired_active=True,
            start_count=2,
            exit_count=1,
        ),
        "control": EntityRuntimeState(
            entity_id="control",
            alive=True,
            desired_active=True,
            recovery_in_progress=True,
        ),
    }
    manager._service_statuses = lambda: {"micro_ros_agent": {"ready": True}}

    recovering = manager.runtime_snapshot()
    assert recovering["active"] is False
    assert recovering["managed_nodes"]["control"] == "inactive"
    assert recovering["processes"]["mission"]["start_count"] == 2
    assert recovering["processes"]["mission"]["exit_count"] == 1

    manager._entity_states["control"].recovery_in_progress = False
    assert manager.runtime_snapshot()["active"] is True

    manager._service_statuses = lambda: {"micro_ros_agent": {"ready": False}}
    assert manager.runtime_snapshot()["active"] is False


def test_status_uses_transition_verified_cached_states_without_ros_refresh():
    class CachedSupervisor:
        def cached_node_states(self):
            return {"mission": type("StateValue", (), {"label": "active"})()}

        def _get_node_states(self):
            raise AssertionError("status performed synchronous lifecycle refresh")

    manager = SystemManager.__new__(SystemManager)
    manager._ensure_ros_runtime = lambda: None
    manager._booted = True
    manager._profile_name = "sim"
    manager._supervisor = CachedSupervisor()
    manager._service_statuses = lambda: {}
    manager._entity_states = {}

    status = manager.status()

    assert status["managed_nodes"] == {"mission": "active"}


def test_system_health_qos_is_transient_local():
    qos = system_manager_module.system_health_qos()

    assert qos.depth == 1
    assert qos.durability.name == "TRANSIENT_LOCAL"


def test_process_io_callback_writes_the_entity_output_into_flight_data(tmp_path):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {}
    manager._flight_data = _FlightData()
    callback = SystemManager._make_process_io_callback(manager, "configuration_server", 1, "stderr")

    callback(_ProcessEvent())

    assert manager._flight_data.logs == {"configuration_server": "traceback line\n"}


def test_process_io_callback_without_flight_data_is_harmless():
    manager = SystemManager.__new__(SystemManager)
    callback = SystemManager._make_process_io_callback(manager, "configuration_server", 1, "stdout")

    assert callback(_ProcessEvent()) is None


def test_stale_process_exit_does_not_mark_current_generation_dead(tmp_path):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "trajectory_generator": EntityRuntimeState(
            entity_id="trajectory_generator",
            alive=True,
            start_count=1,
            generation=2,
            pid=99,
        ),
    }

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager._lock = _NullLock()
    exit_callback = SystemManager._make_process_exited_callback(manager, "trajectory_generator", 1)

    exit_callback(_ProcessEvent(), None)

    assert manager._entity_states["trajectory_generator"].alive is True
    assert manager._entity_states["trajectory_generator"].pid == 99
    assert manager._entity_states["trajectory_generator"].exit_count == 0


def test_shutdown_runtime_is_idempotent_when_not_booted():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = False
    manager._flight_data = _FlightData()

    result = asyncio.run(manager.shutdown_runtime(select_nodes=[], include_dependencies=False))

    assert result["success"] is True
    assert "not booted" in result["message"]
    # A flight a daemon start opened ends with III's shutdown too.
    assert manager._flight_data.shutdowns == 1


def test_boot_rejects_silent_profile_change_when_already_booted():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "real"
    manager._ensure_ros_runtime = lambda: None
    manager._lock = Lock()

    with pytest.raises(
        RuntimeError,
        match="already booted with profile real.*before booting profile opti_track",
    ):
        asyncio.run(manager.boot("opti_track"))


def test_shutdown_runtime_reaps_launch_entity_that_survives_launch_shutdown():
    child = subprocess.Popen(["sleep", "60"])
    try:
        manager = SystemManager.__new__(SystemManager)
        manager._booted = True
        manager._lock = Lock()
        manager._launch_generation = 4
        manager._entity_states = {
            "stuck_node": EntityRuntimeState(
                entity_id="stuck_node",
                alive=True,
                generation=4,
                pid=child.pid,
            )
        }
        manager._service_runtimes = {}
        manager._launch_task = None
        manager._profile_name = "sim"
        manager._set_desired_active = lambda *_args, **_kwargs: None
        manager.managed_node_ids = lambda: ["stuck_node"]
        manager._return_with_health = lambda payload: payload

        class _Supervisor:
            def shutdown(self, **_kwargs):
                return None

            def destroy(self):
                return None

        class _LaunchService:
            def shutdown(self):
                return None

        manager._supervisor = _Supervisor()
        manager._launch_service = _LaunchService()

        manager._flight_data = _FlightData()
        result = asyncio.run(manager.shutdown_runtime(select_nodes=[], include_dependencies=False))

        assert result["success"] is True
        assert child.wait(timeout=2.0) is not None
        assert manager._flight_data.shutdowns == 1
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=2.0)


def test_start_waits_for_lifecycle_services_before_supervisor_start():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True

    class _Supervisor:
        def __init__(self):
            self.wait_called = False
            self.start_called = False

        def wait_for_managed_nodes(self):
            self.wait_called = True
            return True, []

        def start(self, **kwargs):
            self.start_called = True
            return True, [{"key": "tf", "transition": "active"}]

    supervisor = _Supervisor()
    manager._supervisor = supervisor

    result = manager.start(activate=True, select_nodes=[], include_dependencies=True)

    assert result["success"] is True
    assert supervisor.wait_called is True
    assert supervisor.start_called is True


def test_start_reports_missing_lifecycle_services_without_starting():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True

    class _Supervisor:
        def __init__(self):
            self.start_called = False

        def wait_for_managed_nodes(self):
            return False, ["tf"]

        def start(self, **kwargs):
            self.start_called = True
            return True, []

    supervisor = _Supervisor()
    manager._supervisor = supervisor

    result = manager.start(activate=True, select_nodes=[], include_dependencies=True)

    assert result["success"] is False
    assert "tf" in result["error"]
    assert supervisor.start_called is False


def test_start_reports_non_active_nodes_on_failed_activation():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True

    inactive = State()
    inactive.id = State.PRIMARY_STATE_INACTIVE
    inactive.label = "inactive"
    active = State()
    active.id = State.PRIMARY_STATE_ACTIVE
    active.label = "active"

    class _Supervisor:
        def wait_for_managed_nodes(self):
            return True, []

        def start(self, **kwargs):
            del kwargs
            return False, [{"key": "tf", "transition": "active"}]

        def _get_node_states(self):
            return {"mission_executor": inactive, "tf": active}

    manager._supervisor = _Supervisor()

    result = manager.start(activate=True, select_nodes=[], include_dependencies=True)

    assert result["success"] is False
    assert "mission_executor=inactive" in result["error"]
    assert "iii system logs mission_executor" in result["error"] or "iii system logs <node>" in result["error"]


class _FakeService:
    def __init__(self, *, alive=True, ready=False, ready_after_wait=False, reason="waiting for PX4"):
        self.spec = SimpleNamespace(ready_timeout_sec=0.0)
        self.start_called = False
        self.alive = alive
        self.ready = ready
        self.ready_after_wait = ready_after_wait
        self.reason = reason

    def start(self):
        self.start_called = True
        return {"success": True, "already_running": False, "pid": 100}

    def wait_ready(self, timeout_sec):
        del timeout_sec
        if self.ready_after_wait:
            self.ready = True
            self.reason = "ready"
        return self.ready, self.reason

    def snapshot(self):
        return SimpleNamespace(
            service_id="micro_ros_agent",
            alive=self.alive,
            ready=self.ready,
            start_count=1,
            exit_count=0,
            generation=1,
            pid=100 if self.alive else None,
            command="micro_ros_agent",
            current_log_path="/tmp/current.log",
            last_returncode=None,
            ready_reason=self.reason,
        )


def _ready_configuration_server():
    """The always-on configuration server: a boot-level entity, ready."""
    service = _FakeService(ready=True, reason="ready")
    service.spec = SimpleNamespace(ready_timeout_sec=0.0, boot_scoped=True, scope="boot")
    return service


def test_full_start_waits_for_blocked_service_nodes_after_starting_unblocked_nodes():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "sim"
    manager._service_runtimes = {
        "micro_ros_agent": _FakeService(ready=False, ready_after_wait=True),
        "configuration_server": _ready_configuration_server(),
        # SIM: the simulated charger/gripper board the driver waits for.
        "charger_gripper_board": _ready_configuration_server(),
    }

    class _Supervisor:
        def __init__(self):
            self.wait_node_keys = []
            self.start_calls = []

        def wait_for_managed_nodes(self, node_keys=None):
            self.wait_node_keys.append(node_keys)
            return True, []

        def start(self, **kwargs):
            self.start_calls.append(kwargs)
            return True, [{"key": "tf", "transition": "active"}]

    supervisor = _Supervisor()
    manager._supervisor = supervisor

    result = manager.start(activate=True, select_nodes=[], include_dependencies=False)

    assert result["success"] is True
    assert result["blocked_nodes"] == {}
    assert len(supervisor.start_calls) == 2
    assert "mission_executor" not in supervisor.start_calls[0]["select_nodes"]
    assert "custom_operation" not in supervisor.start_calls[0]["select_nodes"]
    assert set(supervisor.start_calls[1]["select_nodes"]) == {"mission_executor", "custom_operation"}
    assert supervisor.start_calls[0]["ignore_dependencies"] is False
    assert supervisor.start_calls[1]["ignore_dependencies"] is False
    assert manager._service_runtimes["micro_ros_agent"].start_called is True


def test_full_start_retries_all_nodes_after_unblocked_prestart_failure_once_services_ready():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "sim"
    manager._service_runtimes = {
        "micro_ros_agent": _FakeService(ready=False, ready_after_wait=True),
        "configuration_server": _ready_configuration_server(),
        # SIM: the simulated charger/gripper board the driver waits for.
        "charger_gripper_board": _ready_configuration_server(),
    }

    class _Supervisor:
        def __init__(self):
            self.start_calls = []

        def wait_for_managed_nodes(self, node_keys=None):
            del node_keys
            return True, []

        def start(self, **kwargs):
            self.start_calls.append(kwargs)
            selected = set(kwargs["select_nodes"])
            if "mission_executor" not in selected and "custom_operation" not in selected:
                return False, [{"key": "tf", "transition": "config"}]
            return True, [{"key": node_id, "transition": "active"} for node_id in sorted(selected)]

        def _get_node_states(self):
            inactive = State()
            inactive.id = State.PRIMARY_STATE_INACTIVE
            inactive.label = "inactive"
            active = State()
            active.id = State.PRIMARY_STATE_ACTIVE
            active.label = "active"
            return {"mission_executor": inactive, "custom_operation": inactive, "tf": active}

    supervisor = _Supervisor()
    manager._supervisor = supervisor

    result = manager.start(activate=True, select_nodes=[], include_dependencies=False)

    assert result["success"] is True
    assert "warning" in result
    assert "prestart_error" in result
    assert len(supervisor.start_calls) == 2
    assert "mission_executor" not in supervisor.start_calls[0]["select_nodes"]
    assert "custom_operation" not in supervisor.start_calls[0]["select_nodes"]
    assert "mission_executor" in supervisor.start_calls[1]["select_nodes"]
    assert "custom_operation" in supervisor.start_calls[1]["select_nodes"]
    assert manager._service_runtimes["micro_ros_agent"].ready is True


def test_selected_service_blocked_node_fails_without_lifecycle_transition():
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "sim"
    manager._service_runtimes = {
        "micro_ros_agent": _FakeService(ready=False),
        "configuration_server": _ready_configuration_server(),
        # SIM: the simulated charger/gripper board the driver waits for.
        "charger_gripper_board": _ready_configuration_server(),
    }

    class _Supervisor:
        def __init__(self):
            self.start_called = False

        def wait_for_managed_nodes(self, node_keys=None):
            del node_keys
            return True, []

        def start(self, **kwargs):
            del kwargs
            self.start_called = True
            return True, []

    supervisor = _Supervisor()
    manager._supervisor = supervisor

    result = manager.start(activate=True, select_nodes=["mission_executor"], include_dependencies=True)

    assert result["success"] is False
    assert "mission_executor" in result["blocked_nodes"]
    assert "micro_ros_agent" in result["error"]
    assert supervisor.start_called is False


def test_selected_start_failure_reports_only_requested_scope(monkeypatch):
    active = State()
    active.id = State.PRIMARY_STATE_ACTIVE
    active.label = "active"
    inactive = State()
    inactive.id = State.PRIMARY_STATE_INACTIVE
    inactive.label = "inactive"

    class _Supervisor:
        def _get_node_states(self):
            return {
                "mission_executor": inactive,
                "mmwave_sensor": inactive,
                "camera": inactive,
                "configuration_server": active,
            }

        def wait_for_managed_nodes(self, node_keys=None, timeout_sec=None):
            del timeout_sec
            assert node_keys == ["mission_executor"]
            return True, []

        def start(self, **kwargs):
            assert kwargs["select_nodes"] == ["mission_executor"]
            return False, []

    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "real"
    manager._service_runtimes = {}
    manager._supervisor = _Supervisor()
    monkeypatch.setattr(manager, "_ensure_ros_runtime", lambda: None)
    monkeypatch.setattr(manager, "_start_profile_services", lambda *_args, **_kwargs: [])
    monkeypatch.setattr(manager, "_nodes_blocked_by_services", lambda _nodes: {})
    monkeypatch.setattr(manager, "_return_with_health", lambda result: result)

    result = manager.start(
        activate=True,
        select_nodes=["mission_executor"],
        include_dependencies=False,
    )

    assert result["success"] is False
    assert "mission_executor=inactive" in result["error"]
    assert "mmwave_sensor" not in result["error"]
    assert "camera" not in result["error"]


def test_service_restart_restarts_active_dependents_after_service_is_ready(monkeypatch):
    class _RestartableService(_FakeService):
        def restart(self):
            self.alive = True
            self.ready = False
            self.ready_after_wait = True
            return {"success": True, "pid": 101}

    active = State()
    active.id = State.PRIMARY_STATE_ACTIVE
    inactive = State()
    inactive.id = State.PRIMARY_STATE_INACTIVE

    class _Supervisor:
        def __init__(self):
            self.stop_calls = []
            self.start_calls = []

        def _get_node_states(self):
            return {
                "mission_executor": active,
                "custom_operation": active,
                "tf": inactive,
            }

        def stop(self, **kwargs):
            self.stop_calls.append(kwargs)
            return True, [{"key": key} for key in kwargs["select_nodes"]]

        def start(self, **kwargs):
            self.start_calls.append(kwargs)
            return True, [{"key": key} for key in kwargs["select_nodes"]]

        def wait_for_managed_nodes(self, node_keys=None, timeout_sec=None):
            del timeout_sec
            return True, [] if node_keys else []

    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "sim"
    manager._service_runtimes = {
        "micro_ros_agent": _RestartableService(ready=True),
        "configuration_server": _ready_configuration_server(),
        # SIM: the simulated charger/gripper board the driver waits for.
        "charger_gripper_board": _ready_configuration_server(),
    }
    manager._supervisor = _Supervisor()
    monkeypatch.setattr(manager, "_return_with_health", lambda result: result)

    result = manager.service_restart("micro_ros_agent")

    assert result["success"] is True
    assert result["dependent_nodes"] == ["custom_operation", "mission_executor"]
    assert manager._supervisor.stop_calls[0]["ignore_dependencies"] is True
    assert manager._supervisor.start_calls[0]["ignore_dependencies"] is False
    assert set(manager._supervisor.start_calls[0]["select_nodes"]) == {
        "custom_operation",
        "mission_executor",
    }


_RELAY_WAITING = "waiting for topic(s): /opti_track/pose_relay/fresh"


class _UnreadyRelay(_FakeService):
    """The pose relay: a boot-level entity, waited for by a start but never restarted by one."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.spec = SimpleNamespace(ready_timeout_sec=0.0, boot_scoped=True, scope="boot")
        self.restarts = 0

    def restart(self):
        self.restarts += 1
        return {"success": True, "pid": 101}


def _opti_track_manager(monkeypatch, supervisor):
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "opti_track"
    manager._service_runtimes = {
        "micro_ros_agent": _FakeService(ready=True, reason="ready"),
        "opti_track_pose_relay": _UnreadyRelay(ready=False, reason=_RELAY_WAITING),
        "configuration_server": _ready_configuration_server(),
        # SIM: the simulated charger/gripper board the driver waits for.
        "charger_gripper_board": _ready_configuration_server(),
    }
    manager._supervisor = supervisor
    monkeypatch.setattr(manager, "_ensure_ros_runtime", lambda: None)
    monkeypatch.setattr(manager, "_return_with_health", lambda result: result)
    return manager


class _RecordingSupervisor:
    def __init__(self):
        self.start_calls = []

    def wait_for_managed_nodes(self, node_keys=None, timeout_sec=None):
        del node_keys, timeout_sec
        return True, []

    def start(self, **kwargs):
        self.start_calls.append(kwargs)
        return True, [{"key": key, "transition": "active"} for key in kwargs["select_nodes"]]


def test_opti_track_selected_mission_start_is_blocked_by_the_pose_relay(monkeypatch):
    supervisor = _RecordingSupervisor()
    manager = _opti_track_manager(monkeypatch, supervisor)

    result = manager.start(activate=True, select_nodes=["mission_executor"], include_dependencies=True)

    assert result["success"] is False
    assert result["blocked_nodes"] == {"mission_executor": {"opti_track_pose_relay": _RELAY_WAITING}}
    assert "opti_track_pose_relay" in result["error"]
    # A start never starts a boot-level entity (the configuration server).
    assert all(
        service.start_called != getattr(service.spec, "boot_scoped", False)
        for service in manager._service_runtimes.values()
    )
    # The relay runs from the boot: the start neither starts nor restarts it.
    relay = manager._service_runtimes["opti_track_pose_relay"]
    assert relay.start_called is False and relay.restarts == 0
    assert supervisor.start_calls == []


def test_opti_track_full_start_keeps_mission_nodes_behind_the_pose_relay(monkeypatch):
    # The agent is ready but motion capture is not flowing. Nothing may pull
    # mission_executor in through a dependency (custom_operation activates
    # through it), so both stay down while the rest of the graph starts.
    supervisor = _RecordingSupervisor()
    manager = _opti_track_manager(monkeypatch, supervisor)

    result = manager.start(activate=True, select_nodes=[], include_dependencies=False)

    assert result["success"] is False
    assert result["blocked_nodes"] == {
        "mission_executor": {"opti_track_pose_relay": _RELAY_WAITING},
        "custom_operation": {"opti_track_pose_relay": _RELAY_WAITING},
    }
    assert len(supervisor.start_calls) == 1
    assert set(supervisor.start_calls[0]["select_nodes"]) == {
        "trajectory_generator",
        "maneuver_controller",
        "tf",
    }
    # A boot-level relay that is not ready (no motion capture, no calibration)
    # is waited for, never restarted.
    assert "readiness_restart" not in result["services"]["opti_track_pose_relay"]
    assert manager._service_runtimes["opti_track_pose_relay"].restarts == 0


def test_opti_track_pose_relay_restart_cycles_both_gated_mission_nodes(monkeypatch):
    class _RestartableRelay(_FakeService):
        def restart(self):
            self.ready_after_wait = True
            return {"success": True, "pid": 101}

    active = State()
    active.id = State.PRIMARY_STATE_ACTIVE

    class _Supervisor(_RecordingSupervisor):
        def __init__(self):
            super().__init__()
            self.stop_calls = []

        def _get_node_states(self):
            return {"mission_executor": active, "custom_operation": active, "tf": active}

        def stop(self, **kwargs):
            self.stop_calls.append(kwargs)
            return True, [{"key": key} for key in kwargs["select_nodes"]]

    supervisor = _Supervisor()
    manager = _opti_track_manager(monkeypatch, supervisor)
    manager._service_runtimes["opti_track_pose_relay"] = _RestartableRelay(ready=True, reason="ready")

    result = manager.service_restart("opti_track_pose_relay")

    assert result["success"] is True
    assert result["dependent_nodes"] == ["custom_operation", "mission_executor"]
    assert set(supervisor.stop_calls[0]["select_nodes"]) == {"custom_operation", "mission_executor"}
    assert set(supervisor.start_calls[0]["select_nodes"]) == {"custom_operation", "mission_executor"}


def test_selected_cold_restart_refreshes_launch_process(monkeypatch):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "mission_executor": EntityRuntimeState(
            entity_id="mission_executor",
            alive=True,
            pid=10,
        ),
    }

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager._lock = _NullLock()
    killed = []

    def fake_kill(pid, sig):
        killed.append((pid, sig))
        manager._entity_states["mission_executor"].pid = 11
        manager._entity_states["mission_executor"].alive = True

    monkeypatch.setattr(system_manager_module.os, "kill", fake_kill)

    result = asyncio.run(manager._restart_launch_processes(["mission_executor"], timeout_sec=1.0))

    assert result["success"] is True
    assert killed == [(10, system_manager_module.signal.SIGKILL)]
    assert result["entities"]["mission_executor"]["old_pid"] == 10
    assert result["entities"]["mission_executor"]["new_pid"] == 11


def test_selected_cold_restart_signals_all_processes_before_waiting(monkeypatch):
    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "tf": EntityRuntimeState(entity_id="tf", alive=True, pid=10),
        "mission_executor": EntityRuntimeState(
            entity_id="mission_executor", alive=True, pid=20
        ),
    }

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager._lock = _NullLock()
    killed = []

    def fake_kill(pid, sig):
        killed.append((pid, sig))

    async def fake_sleep(_seconds):
        assert killed == [
            (10, system_manager_module.signal.SIGKILL),
            (20, system_manager_module.signal.SIGKILL),
        ]
        manager._entity_states["tf"].pid = 11
        manager._entity_states["tf"].alive = True
        manager._entity_states["mission_executor"].pid = 21
        manager._entity_states["mission_executor"].alive = True

    monkeypatch.setattr(system_manager_module.os, "kill", fake_kill)
    monkeypatch.setattr(system_manager_module.asyncio, "sleep", fake_sleep)

    result = asyncio.run(
        manager._restart_launch_processes(
            ["tf", "mission_executor"], timeout_sec=1.0
        )
    )

    assert result["success"] is True
    assert result["entities"]["tf"]["new_pid"] == 11
    assert result["entities"]["mission_executor"]["new_pid"] == 21


def test_process_start_and_exit_invalidate_cached_lifecycle_state(tmp_path, monkeypatch):
    invalidated = []

    class _Thread:
        def __init__(self, **_kwargs):
            pass

        def start(self):
            pass

    class _NullLock:
        def __enter__(self):
            return None

        def __exit__(self, exc_type, exc, tb):
            return False

    manager = SystemManager.__new__(SystemManager)
    manager._entity_states = {
        "maneuver_controller": EntityRuntimeState(
            entity_id="maneuver_controller",
            start_count=1,
            desired_active=True,
        ),
    }
    manager._lock = _NullLock()
    manager._supervisor = SimpleNamespace(invalidate_node_state=invalidated.append)
    manager.publish_health_status = lambda: None
    monkeypatch.setattr(system_manager_module, "Thread", _Thread)

    start_callback = SystemManager._make_process_started_callback(manager, "maneuver_controller", 2)
    exit_callback = SystemManager._make_process_exited_callback(manager, "maneuver_controller", 2)

    start_callback(_ProcessEvent(), None)
    assert invalidated == ["maneuver_controller"]

    exit_callback(_ProcessEvent(), None)
    assert invalidated == ["maneuver_controller", "maneuver_controller"]


def test_respawn_recovery_keeps_the_dependents_of_the_respawned_node_active(tmp_path):
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._entity_states = {
        "hough_transformer": EntityRuntimeState(
            entity_id="hough_transformer",
            alive=True,
            generation=4,
            pid=42,
            start_count=2,
            desired_active=True,
        ),
    }

    class _Supervisor:
        def __init__(self):
            self.calls = []

        def start(self, **kwargs):
            self.calls.append(kwargs)
            return True, [{"key": "hough_transformer", "transition": "active"}]

        def degraded_nodes(self):
            return {}

        def cached_node_states(self):
            state = State()
            state.id = State.PRIMARY_STATE_ACTIVE
            state.label = "active"
            return {"hough_transformer": state}

    manager._lock = Lock()
    manager._supervisor = _Supervisor()
    manager._wait_for_lifecycle_nodes = lambda keys, timeout_sec: (True, [])
    manager.publish_health_status = lambda: None
    manager._fault("hough_transformer", "process respawned (pid 42)", 2, due_now=True)

    result = manager.run_recovery_attempt("hough_transformer")

    assert result["success"] is True
    assert manager._supervisor.calls == [{
        "activate": True,
        "select_nodes": ["hough_transformer"],
        "ignore_dependencies": False,
        "keep_dependents_active": True,
    }]
    assert manager.recovery_status()["hough_transformer"]["state"] == "ok"



def test_stop_and_start_write_node_events_into_the_open_flight():
    manager = SystemManager.__new__(SystemManager)
    manager._flight_data = _FlightData()

    manager._note_started(
        [{"key": "tf", "transition": "config"}, {"key": "tf", "transition": "active"}],
        {"micro_ros_agent": {"success": True, "already_running": False}, "relay": {"success": True, "already_running": True}},
        activate=True,
    )

    assert manager._flight_data.events == [
        ("node_started", {"node": "micro_ros_agent", "reason": "system start"}),
        ("node_started", {"node": "tf", "reason": "system start"}),
    ]


def _lifecycle_state(state_id, label):
    state = State()
    state.id = state_id
    state.label = label
    return state


class _ObservingSupervisor:
    """The supervisor's lifecycle cache as the manager reads it."""

    def __init__(self, observations, busy=False):
        self.observations = observations
        self.busy = busy

    def lifecycle_observations(self):
        return dict(self.observations)

    def lifecycle_settled(self):
        return not self.busy

    def degraded_nodes(self):
        return {}

    def cached_node_states(self):
        return {key: state for key, (state, _source, _age) in self.observations.items()}


def _real_profile_manager(observations, busy=False):
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = True
    manager._profile_name = "real"
    manager._ensure_ros_runtime = lambda: None
    manager._entity_states = {
        key: EntityRuntimeState(entity_id=key, alive=True, desired_active=True)
        for key in observations
    }
    manager._service_statuses = lambda: {"micro_ros_agent": {"ready": True}}
    manager._supervisor = _ObservingSupervisor(observations, busy)
    return manager


def test_an_optional_node_that_left_active_on_its_own_is_degraded_not_active():
    # 2026-12-08: the cable camera wrapper deactivated itself; status said
    # "cable_camera: active" for 15 min while the executor refused the mission.
    manager = _real_profile_manager({
        "cable_camera": (_lifecycle_state(State.PRIMARY_STATE_INACTIVE, "inactive"), "event", 3.0),
        "mission_executor": (_lifecycle_state(State.PRIMARY_STATE_ACTIVE, "active"), "query", 1.0),
    })

    snapshot = manager.runtime_snapshot()
    assert snapshot["managed_nodes"] == {"cable_camera": "degraded", "mission_executor": "active"}
    assert snapshot["degraded_entities"]["cable_camera"]["capability"] == "perception"
    assert snapshot["degraded_entities"]["cable_camera"]["reason"] == (
        "inactive (per event 3 s ago), not active as wanted"
    )
    # A degraded capability does not stop the system from running.
    assert snapshot["active"] is True

    status = manager.status()
    assert status["managed_nodes"]["cable_camera"] == "inactive"
    assert "cable_camera" in status["degraded_entities"]


def test_a_required_node_that_left_active_on_its_own_makes_the_system_not_active():
    manager = _real_profile_manager({
        "mission_executor": (_lifecycle_state(State.PRIMARY_STATE_INACTIVE, "inactive"), "query", 2.0),
    })

    snapshot = manager.runtime_snapshot()
    assert snapshot["managed_nodes"] == {"mission_executor": "inactive"}
    assert snapshot["active"] is False
    assert snapshot["lifecycle_drift"]["mission_executor"]["source"] == "query"


def test_a_restarted_node_is_active_again_and_unknown_states_are_not_drift():
    manager = _real_profile_manager({
        "cable_camera": (_lifecycle_state(State.PRIMARY_STATE_ACTIVE, "active"), "event", 0.5),
        # Never answered yet (the cache starts unknown): no evidence either way.
        "mmwave": (_lifecycle_state(State.PRIMARY_STATE_UNKNOWN, "UNKNOWN"), "none", None),
    })

    snapshot = manager.runtime_snapshot()
    assert snapshot["managed_nodes"] == {"cable_camera": "active", "mmwave": "active"}
    assert snapshot["lifecycle_drift"] == {}


def test_states_during_a_lifecycle_operation_and_of_nodes_not_wanted_active_are_not_drift():
    observations = {"cable_camera": (_lifecycle_state(State.PRIMARY_STATE_INACTIVE, "inactive"), "event", 0.1)}
    assert _real_profile_manager(observations, busy=True).lifecycle_drift() == {}

    # Degraded by the last start (camera missing): reported with that reason only.
    degraded = _real_profile_manager(observations)
    degraded._supervisor.degraded_nodes = lambda: {
        "cable_camera": {"capability": "perception", "reason": "activate failed"}
    }
    assert degraded.lifecycle_drift() == {}
    assert degraded.runtime_snapshot()["degraded_entities"]["cable_camera"]["reason"] == "activate failed"

    stopped = _real_profile_manager(observations)
    stopped._entity_states["cable_camera"].desired_active = False
    assert stopped.lifecycle_drift() == {}


def test_a_node_leaving_active_on_its_own_is_recorded_in_the_open_flight_once():
    active = _lifecycle_state(State.PRIMARY_STATE_ACTIVE, "active")
    inactive = _lifecycle_state(State.PRIMARY_STATE_INACTIVE, "inactive")
    manager = _real_profile_manager({"cable_camera": (inactive, "event", 0.0)})
    manager._flight_data = _FlightData()
    published = []
    manager.publish_health_status = lambda: published.append(True)

    # The event, then the periodic sweep: reported once.
    manager._on_lifecycle_state_observed("cable_camera", active, inactive, "event")
    manager._report_lifecycle_drift()
    # The restart's own transitions are not judged while they settle.
    manager._supervisor.busy = True
    manager._report_lifecycle_drift()
    manager._supervisor.busy = False
    manager._supervisor.observations["cable_camera"] = (active, "query", 0.1)
    manager._report_lifecycle_drift()

    assert manager._flight_data.events == [
        ("node_not_active", {"node": "cable_camera", "state": "inactive", "source": "event"}),
        # Nothing reported a more specific reason: the daemon recovers it.
        ("recovery_scheduled", {"node": "cable_camera",
                                "reason": "lifecycle state inactive (per event 0 s ago), not active as wanted",
                                "attempt": 1, "max_attempts": 5, "delay_s": 2.0}),
        # In automatic recovery from here on: its return is node_recovered
        # (test_recovery.py), not node_active.
    ]
    assert "is not ACTIVE although nothing stopped it: inactive (per event 0 s ago)" in manager._flight_data.logs["cable_camera"]
    assert published == [True, True]


def test_a_node_stopped_by_the_operator_is_not_reported_as_back():
    inactive = _lifecycle_state(State.PRIMARY_STATE_INACTIVE, "inactive")
    manager = _real_profile_manager({"cable_camera": (inactive, "query", 0.0)})
    manager._flight_data = _FlightData()
    manager.publish_health_status = lambda: None
    manager._report_lifecycle_drift()
    manager._entity_states["cable_camera"].desired_active = False
    manager._report_lifecycle_drift()

    assert [name for name, _fields in manager._flight_data.events] == ["node_not_active", "recovery_scheduled"]


class _BootService(_FakeService):
    """A boot-level entity (the DDS agent, the arming authority)."""

    def __init__(self, service_id, **kwargs):
        super().__init__(**kwargs)
        self.spec = SimpleNamespace(ready_timeout_sec=0.0, boot_scoped=True, scope="boot")
        self.service_id = service_id
        self.calls = []

    def start(self):
        self.calls.append("start")
        already = self.alive
        self.alive = True
        return {"success": True, "already_running": already, "pid": 100}

    def stop(self):
        self.calls.append("stop")
        self.alive = False
        return {"success": True, "already_stopped": False}

    def restart(self):
        self.calls.append("restart")
        return {"success": True, "already_running": False, "pid": 101}

    def restart_state(self):
        return {"restarts": 0, "quick_exits": 0, "next_restart_in_s": None}


class _StoppingSupervisor(_RecordingSupervisor):
    def __init__(self):
        super().__init__()
        self.stop_calls = []

    def _get_node_states(self):
        return {}

    def stop(self, **kwargs):
        self.stop_calls.append(kwargs)
        return True, [{"key": key, "transition": "inactive"} for key in kwargs["select_nodes"] or ["mission_executor"]]


def _boot_level_manager(monkeypatch):
    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._profile_name = "opti_track"
    manager._flight_data = _FlightData()
    manager._entity_states = {}
    manager._lock = Lock()
    manager._service_runtimes = {
        "micro_ros_agent": _BootService("micro_ros_agent", alive=False, ready=False),
        "arming_authority": _BootService("arming_authority", alive=False, ready=False),
        "configuration_server": _BootService("configuration_server", alive=False, ready=False),
        "opti_track_pose_relay": _BootService("opti_track_pose_relay", alive=False, ready=True),
    }
    manager._supervisor = _StoppingSupervisor()
    monkeypatch.setattr(manager, "_ensure_ros_runtime", lambda: None)
    monkeypatch.setattr(manager, "_return_with_health", lambda result: result)
    monkeypatch.setattr(manager, "_set_desired_active", lambda *args, **kwargs: None)
    return manager


def test_boot_level_entities_start_at_boot_and_stop_and_start_leave_them_alone(monkeypatch):
    manager = _boot_level_manager(monkeypatch)
    agent = manager._service_runtimes["micro_ros_agent"]
    authority = manager._service_runtimes["arming_authority"]
    relay = manager._service_runtimes["opti_track_pose_relay"]

    server = manager._service_runtimes["configuration_server"]

    results = manager._start_boot_services(reason="system boot")
    assert set(results) == {"micro_ros_agent", "arming_authority", "configuration_server", "opti_track_pose_relay"}
    assert agent.calls == ["start"] and authority.calls == ["start"] and relay.calls == ["start"]
    assert server.calls == ["start"]
    assert ("node_started", {"node": "arming_authority", "reason": "system boot"}) in manager._flight_data.events
    assert ("node_started", {"node": "opti_track_pose_relay", "reason": "system boot"}) in manager._flight_data.events
    # Not part of the flight stack (the PX4 reboot's "III running" check).
    assert manager.running_entities() == set()

    # A full stop stops the stack only: the pose relay keeps feeding PX4.
    result = manager.stop(cleanup=False, select_nodes=[], include_dependencies=False)
    assert result["success"] is True
    assert set(result.get("services", {})) == set()
    assert agent.calls == ["start"] and authority.calls == ["start"] and relay.calls == ["start"]
    # The configuration server survives the stack's stop.
    assert server.calls == ["start"] and server.alive

    # A start never starts, stops or restarts them; it waits for their readiness.
    agent.ready = True
    started = manager._start_profile_services([], wait_ready=False)
    assert set(started) == set()
    assert agent.calls == ["start"] and authority.calls == ["start"] and relay.calls == ["start"]
    assert server.calls == ["start"]

    # Named in --select-nodes, they are acted on.
    stops = len(manager._supervisor.stop_calls)
    result = manager.stop(cleanup=False, select_nodes=["arming_authority"], include_dependencies=False)
    assert result["services"]["arming_authority"]["success"] is True
    # Only the named entity: no lifecycle stop of the stack.
    assert authority.calls == ["start", "stop"] and len(manager._supervisor.stop_calls) == stops
    assert ("node_stopped", {"node": "arming_authority", "reason": "system stop (named)"}) in manager._flight_data.events
    result = manager.start(activate=True, select_nodes=["arming_authority"], include_dependencies=False)
    assert result["success"] is True and authority.calls == ["start", "stop", "start"]
    assert manager._supervisor.start_calls == []


def test_a_start_does_not_wait_for_a_boot_level_entity_stopped_by_hand(monkeypatch):
    manager = _boot_level_manager(monkeypatch)
    results = {}
    manager._wait_for_service_blocks({"mission_executor": {"micro_ros_agent": "not running"}}, results)
    agent = manager._service_runtimes["micro_ros_agent"]
    assert agent.calls == []  # neither started nor restarted
    assert "iii system service start micro_ros_agent" in results["micro_ros_agent"]["reason"]
    # Alive but not ready (PX4 absent): waited for, never restarted.
    agent.alive = True
    manager._wait_for_service_blocks({"mission_executor": {"micro_ros_agent": "waiting"}}, results)
    assert agent.calls == []


def test_the_status_shows_the_scope_of_each_service(monkeypatch):
    manager = _boot_level_manager(monkeypatch)
    statuses = manager._service_statuses()
    assert statuses["arming_authority"]["scope"] == "boot"
    assert statuses["opti_track_pose_relay"]["scope"] == "boot"
    assert statuses["micro_ros_agent"]["restarts"] == 0


def test_a_failed_boot_leaves_nothing_behind_and_can_be_tried_again(monkeypatch):
    """The daemon's auto-boot retries a failed boot: the failure must not leave
    services, a supervisor or a running launch behind."""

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
    manager._flight_data = None
    manager._ensure_ros_runtime = lambda: None
    manager.tmux_session_spec = lambda: {}
    manager._return_with_health = lambda payload: payload
    manager._start_boot_services = lambda **_kwargs: {}
    monkeypatch.setattr(system_manager_module.time, "sleep", lambda _seconds: None)

    destroyed = []

    class _Service:
        def destroy(self):
            destroyed.append("service")

    class _Supervisor:
        def __init__(self, *_args, **_kwargs):
            if attempts["supervisor_failures"]:
                attempts["supervisor_failures"] -= 1
                raise RuntimeError("supervisor could not be created")

        def destroy(self):
            destroyed.append("supervisor")

    class _LaunchService:
        def include_launch_description(self, _description):
            return None

        async def run_async(self):
            attempts["launched"] += 1
            await asyncio.sleep(0)

    attempts = {"supervisor_failures": 1, "launched": 0}

    def build_services(profile_name):
        manager._service_runtimes = {"micro_ros_agent": _Service()}

    monkeypatch.setattr(system_manager_module, "Supervisor", _Supervisor)
    monkeypatch.setattr(system_manager_module, "LaunchService", _LaunchService)
    manager._build_launch_description = lambda profile_name, generation: object()
    manager._build_services = build_services

    async def exercise():
        with pytest.raises(RuntimeError, match="supervisor could not be created"):
            await manager.boot("hil")
        failed_state = (manager._booted, manager._service_runtimes, manager._launch_task, manager._profile_name)
        result = await manager.boot("hil")
        await asyncio.sleep(0)
        return failed_state, result

    failed_state, result = asyncio.run(exercise())

    # Nothing of the failed attempt runs: no launch, no services, no profile.
    assert failed_state == (False, {}, None, None)
    assert destroyed == ["service"]
    assert result["booted"] is True and manager._booted is True
    assert attempts["launched"] == 1


def test_a_start_waits_for_the_configuration_server_like_the_dds_agent(monkeypatch):
    manager = _boot_level_manager(monkeypatch)
    manager._start_boot_services(reason="system boot")
    server = manager._service_runtimes["configuration_server"]
    agent = manager._service_runtimes["micro_ros_agent"]
    agent.ready = True

    # Every entity with managed parameter nodes needs it ready.
    blocked = manager._nodes_blocked_by_services([])
    assert set(blocked) >= {"trajectory_generator", "maneuver_controller", "mission_executor", "tf"}
    assert all("configuration_server" in services for services in blocked.values() if "opti_track_pose_relay" not in services)

    # A selected start waits for it while it is still starting...
    waited = []

    def wait_while_starting():
        waited.append("configuration_server")
        server.ready = True
        return True, "ready"

    server.wait_while_starting = wait_while_starting
    manager._start_profile_services(["trajectory_generator"], wait_ready=True)
    assert waited == ["configuration_server"]
    assert manager._nodes_blocked_by_services(["trajectory_generator"]) == {}

    # ...and the whole-system start waits for it; neither restarts it.
    server.ready = False
    server.ready_after_wait = True
    results = {}
    manager._wait_for_service_blocks({"trajectory_generator": {"configuration_server": "waiting"}}, results)
    assert results["configuration_server"]["ready"] is True
    assert server.calls == ["start"]


def test_every_boot_gives_its_services_one_new_boot_identity(monkeypatch):
    # The configuration server tells its first start in a new boot (every node
    # process reads the active set anew) from a restart within the boot.
    created = []

    class _Process:
        def __init__(self, spec, profile_name, node, log, **kwargs):
            created.append((spec.service_id, kwargs.get("environment")))

    monkeypatch.setattr(system_manager_module, "ServiceProcess", _Process)
    manager = SystemManager.__new__(SystemManager)
    manager._node = None
    manager._service_runtimes = {}
    manager._build_services("sim")
    first = {service_id: environment for service_id, environment in created}
    created.clear()
    manager._build_services("sim")
    second = {service_id: environment for service_id, environment in created}

    boot_ids = {environment["III_SYSTEM_BOOT_ID"] for environment in first.values()}
    assert len(boot_ids) == 1 and "configuration_server" in first
    assert {environment["III_SYSTEM_BOOT_ID"] for environment in second.values()} != boot_ids


def test_another_runtime_in_the_ros_graph_is_reported():
    """SIM 2026-12-10: runtimes sharing ROS domain 0 transitioned each other's nodes."""
    manager = SystemManager.__new__(SystemManager)
    events = []
    steps = []
    manager._flight_event = lambda name, **fields: events.append((name, fields))

    class _Node:
        def __init__(self, names):
            self.names = names

        def get_node_names_and_namespaces(self):
            return self.names

    class _Progress:
        def step(self, key, label=None, state=None, detail=None, **_kwargs):
            steps.append((key, state, detail))

    own = [("system_manager", "/supervision"), ("arming_holds", "/supervision"), ("tf_sim_launch_manager", "/managed_nodes")]
    manager._node = _Node(own)
    assert manager._report_foreign_runtimes(_Progress()) == 0
    assert events == [] and steps == []

    manager._node = _Node(own + [("system_manager", "/supervision"), ("tf_sim_launch_manager", "/managed_nodes")])
    assert manager._report_foreign_runtimes(_Progress()) == 1
    assert events[0][0] == "foreign_runtime"
    assert steps[0][0] == "isolation" and steps[0][1] == "failed" and "ROS_DOMAIN_ID" in steps[0][2]


def test_a_process_the_daemon_starts_during_a_launch_is_never_marked(tmp_path, monkeypatch):
    """The marker and the entity variables reach the launched process only; the
    daemon's os.environ never carries them, so a process the daemon starts
    meanwhile (the flight recorder) is never swept at a shutdown."""
    import os
    import threading
    import time
    from pathlib import Path
    from launch import LaunchService
    from iii_drone_supervision import process_sweep

    entity = SimpleNamespace(
        entity_id="tf",
        launch_factory=lambda _profile_name, environment=None: ExecuteProcess(
            cmd=["sleep", "30"], additional_env=environment),
    )
    profile = SimpleNamespace(entities=(entity,), entity_map=lambda: {"tf": entity}, service_map=dict)
    manager = SystemManager.__new__(SystemManager)
    started = []
    manager._make_process_started_callback = lambda *_args: lambda event, _context: started.append(event.pid)
    manager._make_process_io_callback = lambda *_args: lambda *_callback_args: None
    manager._make_process_exited_callback = lambda *_args: lambda *_callback_args: None
    manager._flight_data = _FlightData(tmp_path / "flight" / "logs")
    monkeypatch.setattr(system_manager_module, "get_system_profile", lambda _name: profile)
    monkeypatch.setattr(system_manager_module, "resolve_ros_params_file", lambda _name: "/tmp/sim.yaml")
    description = manager._build_launch_description("sim", generation=1)

    launch_service = LaunchService(noninteractive=True)
    launch_service.include_launch_description(description)
    marked_names = (process_sweep.RUNTIME_ENV, process_sweep.ENTITY_ENV, "III_SYSTEM_PROFILE")
    for name in marked_names:
        monkeypatch.delenv(name, raising=False)
    daemon_marked = []
    recorders = []
    outcome = {}

    def recorder_path():
        # What the daemon starts while the launch runs: os.environ, inherited.
        deadline = time.monotonic() + 30.0
        while not started and time.monotonic() < deadline:
            if any(name in os.environ for name in marked_names):
                daemon_marked.append(sorted(name for name in marked_names if name in os.environ))
            if len(recorders) < 20:
                recorders.append(subprocess.Popen(["sleep", "30"]))
        if started:
            raw = Path(f"/proc/{started[0]}/environ").read_bytes().split(b"\0")
            outcome["launched"] = dict(item.decode().split("=", 1) for item in raw if b"=" in item)
        launch_service.shutdown()

    watcher = threading.Thread(target=recorder_path)
    watcher.start()
    try:
        launch_service.run(shutdown_when_idle=False)
    finally:
        watcher.join(timeout=10)
        for recorder in recorders:
            recorder.kill()
            recorder.wait(timeout=5)

    assert daemon_marked == []
    assert outcome["launched"][process_sweep.ENTITY_ENV] == "tf"
    assert outcome["launched"]["III_SYSTEM_PROFILE"] == "sim"
    token = outcome["launched"][process_sweep.RUNTIME_ENV]
    recorder_pids = {recorder.pid for recorder in recorders}
    assert recorder_pids and not recorder_pids & {item["pid"] for item in process_sweep.find_supervised_processes(token)}
