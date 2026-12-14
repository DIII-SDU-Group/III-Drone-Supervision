from pathlib import Path
from threading import Event, Lock

import pytest
import yaml
from lifecycle_msgs.msg import State
from rclpy.logging import LoggingSeverity

from iii_drone_supervision.managed_node_client import ManagedNodeClient
from iii_drone_supervision.process_management_configuration import ProcessManagementConfiguration
from iii_drone_supervision.supervisor import Supervisor
import iii_drone_supervision.supervisor as supervisor_module


class _TimerRecordingNode:
    def __init__(self):
        self.timer_calls = []

    def create_timer(self, *args, **kwargs):
        self.timer_calls.append((args, kwargs))
        return object()


def test_disabled_node_monitoring_creates_only_the_slow_non_blocking_state_sweep(monkeypatch):
    supervisor = Supervisor.__new__(Supervisor)
    supervisor._managed_nodes_dict = {}
    supervisor._managed_node_clients = {}
    supervisor._monitor_node_states = False
    supervisor._monitor_period_ms = 1000
    supervisor.monitor_callback_group = object()
    supervisor.node = _TimerRecordingNode()
    supervisor.monitor_timer = None

    supervisor._init_managed_node_clients()

    # Not the old blocking per-period sweep (monitor_callback every
    # monitor_period_ms): one timer at the slow refresh period whose callback
    # only sends non-blocking get_state requests.
    assert supervisor.monitor_timer is None
    assert len(supervisor.node.timer_calls) == 1
    args, _kwargs = supervisor.node.timer_calls[0]
    assert args[0] == supervisor_module.STATE_REFRESH_PERIOD_S >= 5.0
    assert args[1] == supervisor._state_sweep

    # Initializing the clients again (shutdown does) adds no second timer.
    supervisor._init_managed_node_clients()
    assert len(supervisor.node.timer_calls) == 1


def test_node_state_snapshot_queries_independent_clients_concurrently():
    entered = 0
    entered_lock = Lock()
    both_entered = Event()

    class BlockingClient:
        def __init__(self, label):
            self.label = label

        def refresh_state(self, timeout_ms=None):
            nonlocal entered
            assert timeout_ms == 250
            with entered_lock:
                entered += 1
                if entered == 2:
                    both_entered.set()
            assert both_entered.wait(timeout=1.0)
            return type("StateValue", (), {"label": self.label})()

    supervisor = Supervisor.__new__(Supervisor)
    supervisor._request_state_timeout_ms = 30000
    supervisor._max_threads = 2
    supervisor._managed_node_clients = {
        "one": BlockingClient("active"),
        "two": BlockingClient("inactive"),
    }

    states = supervisor._get_node_states()

    assert states["one"].label == "active"
    assert states["two"].label == "inactive"


def _write_yaml(path: Path, payload: dict):
    path.write_text(yaml.safe_dump(payload))
    return path


def test_process_management_configuration_expands_environment_variables(tmp_path, monkeypatch):
    monkeypatch.setenv("III_WORKDIR", str(tmp_path))

    config_path = _write_yaml(
        tmp_path / "managed_node.yaml",
        {
            "node_name": "node",
            "node_namespace": "ns",
            "command": "echo hello",
            "working_directory": "$III_WORKDIR",
            "process_monitor_period_sec": 1,
        },
    )

    config = ProcessManagementConfiguration(str(config_path))

    assert config.node_name == "node"
    assert config.node_namespace == "ns"
    assert config.working_directory == str(tmp_path)
    assert config.process_monitor_command is None


@pytest.mark.parametrize("filename", ["tf_real_launch.yaml", "tf_sim_launch.yaml"])
def test_tf_launch_configuration_has_a_systemd_safe_log_level_default(
    filename, monkeypatch
):
    monkeypatch.delenv("DRONE_FRAME_BROADCASTER_LOG_LEVEL", raising=False)
    config_path = Path(__file__).resolve().parents[1] / "node_management_config" / filename

    config = ProcessManagementConfiguration(str(config_path))

    assert "${DRONE_FRAME_BROADCASTER_LOG_LEVEL:-info}" in config.command
    assert "drone_frame_broadcaster.drone_frame_broadcaster:=" in config.command


def test_process_management_configuration_rejects_invalid_timeout_without_monitor(tmp_path):
    config_path = _write_yaml(
        tmp_path / "invalid.yaml",
        {
            "node_name": "node",
            "node_namespace": "",
            "command": "echo hello",
            "working_directory": str(tmp_path),
            "process_monitor_period_sec": 1,
            "process_start_timeout_sec": 3,
        },
    )

    with pytest.raises(ValueError, match="require a process monitor command"):
        ProcessManagementConfiguration(str(config_path))


def test_process_management_configuration_maps_log_level_and_timeouts(tmp_path):
    config_path = _write_yaml(
        tmp_path / "managed_node.yaml",
        {
            "node_name": "node",
            "node_namespace": "ns",
            "log_level": "warn",
            "command": "echo hello",
            "working_directory": str(tmp_path),
            "process_monitor_command": [{"type": "command", "command": "true"}],
            "process_monitor_period_sec": 2,
            "process_start_timeout_sec": 6,
            "process_stop_timeout_sec": 8,
        },
    )

    config = ProcessManagementConfiguration(str(config_path))

    assert config.log_level == LoggingSeverity.WARN
    assert config.process_monitor_period.total_seconds() == 2
    assert config.process_start_timeout.total_seconds() == 6
    assert config.process_stop_timeout.total_seconds() == 8


def test_process_management_configuration_rejects_unknown_fields(tmp_path):
    config_path = _write_yaml(
        tmp_path / "invalid.yaml",
        {
            "node_name": "node",
            "node_namespace": "ns",
            "command": "echo hello",
            "working_directory": str(tmp_path),
            "process_monitor_period_sec": 1,
            "unexpected": True,
        },
    )

    with pytest.raises(ValueError, match="Unknown fields"):
        ProcessManagementConfiguration(str(config_path))


def test_process_management_configuration_rejects_invalid_process_monitor_command(tmp_path):
    config_path = _write_yaml(
        tmp_path / "invalid_monitor.yaml",
        {
            "node_name": "node",
            "node_namespace": "ns",
            "command": "echo hello",
            "working_directory": str(tmp_path),
            "process_monitor_command": [
                {
                    "type": "topic",
                    "topic": "/status",
                    "message_type": "std_msgs/msg/Header",
                    "timeout_sec": "3",
                }
            ],
            "process_monitor_period_sec": 1,
        },
    )

    with pytest.raises(ValueError, match="timeout_sec"):
        ProcessManagementConfiguration(str(config_path))


def test_process_management_configuration_requires_topic_message_type(tmp_path):
    config_path = _write_yaml(
        tmp_path / "invalid_monitor.yaml",
        {
            "node_name": "node",
            "node_namespace": "ns",
            "command": "echo hello",
            "working_directory": str(tmp_path),
            "process_monitor_command": [{"type": "topic", "topic": "/status", "timeout_sec": 3}],
            "process_monitor_period_sec": 1,
        },
    )

    with pytest.raises(ValueError, match="message_type"):
        ProcessManagementConfiguration(str(config_path))


def test_managed_node_client_monitor_is_noop_after_destroy():
    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client._destroyed = True
    client.get_state_client = None
    client._state = State()
    client._state.id = State.PRIMARY_STATE_UNKNOWN
    client._state.label = "UNKNOWN"

    client.monitor_callback()

    assert client._update_state() is client._state


def test_managed_node_client_verifies_state_after_unmonitored_transition():
    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client.monitor_state = False
    client._request_state_timeout_ms = 100
    client._state = State()
    client._state.id = State.PRIMARY_STATE_INACTIVE
    client._state.label = "inactive"
    client._request_transition = lambda transition_id: True

    still_inactive = State()
    still_inactive.id = State.PRIMARY_STATE_INACTIVE
    still_inactive.label = "inactive"
    client.refresh_state = lambda timeout_ms=None: still_inactive

    assert client.request_activate() is False


class _ManagedNodeClient:
    def __init__(self, state_id):
        self._state_ids = [state_id] if not isinstance(state_id, list) else state_id
        self.refresh_count = 0

    @property
    def state(self):
        return type("StateValue", (), {"id": self._state_ids[-1]})()

    def refresh_state(self, timeout_ms=None):
        del timeout_ms
        self.refresh_count += 1
        state_id = self._state_ids[min(self.refresh_count - 1, len(self._state_ids) - 1)]
        return type("StateValue", (), {"id": state_id})()


class _Logger:
    def info(self, message):
        del message

    def debug(self, message):
        del message

    def warn(self, message):
        del message

    def error(self, message):
        del message

    def fatal(self, message):
        del message


class _Node:
    def get_logger(self):
        return _Logger()


def _make_supervisor(managed_nodes: dict, node_states: dict | None = None) -> Supervisor:
    supervisor = Supervisor.__new__(Supervisor)
    supervisor._managed_nodes_dict = managed_nodes
    supervisor._max_threads = 1
    supervisor.node = _Node()
    transitions = supervisor._expand_managed_node_transitions(managed_nodes)
    transition_tree, _, _ = supervisor._construct_transition_tree(transitions)
    supervisor._transition_tree = transition_tree
    supervisor._managed_node_clients = {
        key: _ManagedNodeClient((node_states or {}).get(key, State.PRIMARY_STATE_UNCONFIGURED))
        for key in managed_nodes
    }
    return supervisor


def test_supervisor_transition_tree_contains_dependency_edges():
    managed_nodes = {
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
        },
        "mission": {
            "node_name": "mission",
            "node_namespace": "/core",
            "config_depend": {"perception": "config"},
            "active_depend": {"perception": "active"},
        },
    }

    Supervisor.validate_supervision_config(
        {
            "monitor_period_ms": 100,
            "request_state_timeout_ms": 500,
            "max_threads": 2,
            "managed_nodes": managed_nodes,
        }
    )

    supervisor = Supervisor.__new__(Supervisor)
    transitions = supervisor._expand_managed_node_transitions(managed_nodes)
    transition_tree, leaf_keys, root_keys = supervisor._construct_transition_tree(transitions)

    assert "perception_config" in transition_tree
    assert "mission_active" in transition_tree
    assert "perception_config" in leaf_keys
    assert "mission_active" in root_keys
    assert "perception_active" in transition_tree["mission_active"]["depends_on"]


def test_supervisor_validation_rejects_unknown_dependencies():
    with pytest.raises(AssertionError, match="not found"):
        Supervisor.validate_supervision_config(
            {
                "monitor_period_ms": 100,
                "request_state_timeout_ms": 500,
                "max_threads": 2,
                "managed_nodes": {
                    "mission": {
                        "node_name": "mission",
                        "node_namespace": "/core",
                        "active_depend": {"missing": "active"},
                    }
                },
            }
        )


def test_supervisor_evaluates_dangling_dependency_chain():
    managed_nodes = {
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
        },
        "mission": {
            "node_name": "mission",
            "node_namespace": "/core",
            "config_depend": {"perception": "config"},
            "active_depend": {"perception": "active"},
        },
    }
    supervisor = _make_supervisor(
        managed_nodes,
        {
            "perception": State.PRIMARY_STATE_UNCONFIGURED,
            "mission": State.PRIMARY_STATE_ACTIVE,
        },
    )

    dangling_nodes = supervisor._evaluate_dependency_chain()

    assert ("mission", "active") in dangling_nodes
    assert ("mission", "config") in dangling_nodes


def test_supervisor_reports_failure_when_final_ready_node_transition_fails():
    class _FailingActivationClient:
        @property
        def state(self):
            value = State()
            value.id = State.PRIMARY_STATE_INACTIVE
            value.label = "inactive"
            return value

        @property
        def is_configured(self):
            return True

        @property
        def is_active(self):
            return False

        def request_activate(self):
            return False

    supervisor = _make_supervisor(
        {
            "mission": {
                "node_name": "mission",
                "node_namespace": "/mission",
            }
        },
        {"mission": State.PRIMARY_STATE_INACTIVE},
    )
    supervisor._managed_node_clients["mission"] = _FailingActivationClient()

    success, managed = supervisor._manage_nodes("bringup", "activation")

    assert success is False
    assert managed == [{"key": "mission", "transition": "config"}]


def test_supervisor_build_transition_tree_can_ignore_cross_node_dependencies():
    managed_nodes = {
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
        },
        "mission": {
            "node_name": "mission",
            "node_namespace": "/core",
            "active_depend": {"perception": "active"},
        },
    }
    supervisor = _make_supervisor(managed_nodes)

    transition_tree = supervisor._build_transition_tree(
        "bringup",
        "activation",
        ["mission"],
        ignore_dependencies=True,
    )

    assert set(transition_tree) == {"mission_config", "mission_active"}


def test_supervisor_get_ready_nodes_for_bringup_returns_dependency_free_transitions():
    managed_nodes = {
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
        },
        "mission": {
            "node_name": "mission",
            "node_namespace": "/core",
            "active_depend": {"perception": "active"},
        },
    }
    supervisor = _make_supervisor(managed_nodes)
    transition_tree = supervisor._build_transition_tree("bringup", "activation", [])

    ready_nodes = supervisor._get_ready_nodes("bringup", transition_tree)

    assert "perception_config" in ready_nodes
    assert "mission_active" not in ready_nodes


def test_supervisor_wait_for_managed_nodes_refreshes_until_available():
    managed_nodes = {
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
        },
    }
    supervisor = _make_supervisor(
        managed_nodes,
        {"perception": [State.PRIMARY_STATE_UNKNOWN, State.PRIMARY_STATE_UNCONFIGURED]},
    )

    success, missing = supervisor.wait_for_managed_nodes(timeout_sec=1.0, poll_sec=0.01)

    assert success is True
    assert missing == []
    assert supervisor._managed_node_clients["perception"].refresh_count == 2


class _TransitionClient:
    """Lifecycle client that applies the requested transitions and records them."""

    def __init__(self, key, state_id, log):
        self._key = key
        self._state_id = state_id
        self._log = log

    @property
    def state(self):
        return type("StateValue", (), {"id": self._state_id})()

    def refresh_state(self, timeout_ms=None):
        del timeout_ms
        return self.state

    @property
    def is_configured(self):
        return self._state_id in (State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE)

    @property
    def is_active(self):
        return self._state_id == State.PRIMARY_STATE_ACTIVE

    def _apply(self, transition, state_id):
        self._log.append((self._key, transition))
        self._state_id = state_id
        return True

    def request_configure(self):
        return self._apply("configure", State.PRIMARY_STATE_INACTIVE)

    def request_activate(self):
        return self._apply("activate", State.PRIMARY_STATE_ACTIVE)

    def request_deactivate(self):
        return self._apply("deactivate", State.PRIMARY_STATE_INACTIVE)

    def request_cleanup(self):
        return self._apply("cleanup", State.PRIMARY_STATE_UNCONFIGURED)


def _respawned_dependency_supervisor(log):
    managed_nodes = {
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
        },
        "mission": {
            "node_name": "mission",
            "node_namespace": "/core",
            "config_depend": {"perception": "config"},
            "active_depend": {"perception": "active"},
        },
    }
    supervisor = _make_supervisor(managed_nodes)
    supervisor._managed_node_clients = {
        "perception": _TransitionClient("perception", State.PRIMARY_STATE_UNCONFIGURED, log),
        "mission": _TransitionClient("mission", State.PRIMARY_STATE_ACTIVE, log),
    }
    return supervisor


def test_respawned_node_recovers_without_bringing_its_dependents_down():
    # HIL 2026-10-05: recovering a respawned hough_transformer brought down
    # (deactivated and cleaned up) mission_executor and maneuver_controller,
    # which depend on it, and only the respawned node came back up.
    log = []
    supervisor = _respawned_dependency_supervisor(log)

    success, _ = supervisor._manage_nodes(
        "bringup", "activation", select_nodes=["perception"], keep_dependents_active=True
    )

    assert success is True
    assert log == [("perception", "configure"), ("perception", "activate")]
    assert supervisor._managed_node_clients["mission"].is_active


def test_boot_bringup_still_brings_dangling_dependents_down_first():
    log = []
    supervisor = _respawned_dependency_supervisor(log)

    supervisor._manage_nodes("bringup", "activation", select_nodes=["perception"])

    assert log[:2] == [("mission", "deactivate"), ("mission", "cleanup")]


class _UnacquiredClient(_TransitionClient):
    """A just-started node: one quick state refresh (the dangling-node check)
    does not reach it; a second does."""

    def __init__(self, key, log):
        super().__init__(key, State.PRIMARY_STATE_UNKNOWN, log)
        self.refreshes = 0

    def refresh_state(self, timeout_ms=None):
        del timeout_ms
        self.refreshes += 1
        if self._state_id == State.PRIMARY_STATE_UNKNOWN and self.refreshes >= 2:
            self._state_id = State.PRIMARY_STATE_UNCONFIGURED
        return self.state

    def request_configure(self):
        if self._state_id != State.PRIMARY_STATE_UNCONFIGURED:
            return False  # as ManagedNodeClient while the state is unknown
        return super().request_configure()


def test_selected_start_gates_on_the_dependencies_it_brings_up(monkeypatch):
    # powerline-slam, 2026-10-05: `start --select-nodes powerline_slam
    # --include-dependencies` 2 s after boot refreshed only the selected node;
    # tf's state was never read and its configure was refused.
    monkeypatch.setattr(supervisor_module.rclpy, "ok", lambda: True)
    log = []
    supervisor = _make_supervisor({
        "tf": {"node_name": "tf", "node_namespace": "/managed_nodes"},
        "perception": {
            "node_name": "perception",
            "node_namespace": "/core",
            "config_depend": {"tf": "active"},
            "active_depend": {"tf": "active"},
        },
    })
    supervisor._managed_node_clients = {
        "tf": _UnacquiredClient("tf", log),
        "perception": _UnacquiredClient("perception", log),
    }

    success, _ = supervisor.start(activate=True, select_nodes=["perception"], ignore_dependencies=False)

    assert success is True
    assert log == [
        ("tf", "configure"), ("tf", "activate"),
        ("perception", "configure"), ("perception", "activate"),
    ]



def test_topic_monitor_takes_unchecked_messages_serialized():
    # Only the arrival of an unchecked monitor message matters: the cable
    # camera monitor deserialized ~6 MB/s of images in Python (2026-10-06).
    from iii_drone_supervision.managed_process import ManagedProcess

    class _Node:
        def __init__(self):
            self.calls = []

        def create_subscription(self, message_class, topic, callback, qos_profile, **kwargs):
            self.calls.append((topic, kwargs))
            return object()

    process = ManagedProcess.__new__(ManagedProcess)
    node = _Node()
    process._create_subscription(node, {"topic": "/camera/image_raw", "message_type": "sensor_msgs/msg/Image"}, 0)
    process._create_subscription(
        node,
        {"topic": "/drone/is_alive", "message_type": "std_msgs/msg/Header", "check_field": "frame_id"},
        1,
    )

    assert node.calls == [("/camera/image_raw", {"raw": True}), ("/drone/is_alive", {"raw": False})]


class _RefreshRecordingClient:
    long_node_name = "/managed_nodes/cable_camera_manager"

    def __init__(self):
        self.requests = 0

    def request_state_async(self, answer_timeout_s):
        assert answer_timeout_s == supervisor_module.STATE_ANSWER_TIMEOUT_S
        self.requests += 1
        return True


def _observing_supervisor():
    supervisor = Supervisor.__new__(Supervisor)
    supervisor._managed_node_clients = {"cable_camera": _RefreshRecordingClient(), "mmwave": _RefreshRecordingClient()}
    supervisor.changes = []
    supervisor.state_change_callback = lambda key, previous, new, source: supervisor.changes.append(
        (key, previous.label, new.label, source)
    )
    return supervisor


def _state(state_id, label):
    state = State()
    state.id = state_id
    state.label = label
    return state


def test_the_state_sweep_asks_every_node_once_and_pauses_during_lifecycle_operations():
    supervisor = _observing_supervisor()

    assert supervisor.refresh_states_async() == 2

    supervisor._begin_operation()
    assert supervisor.refresh_states_async() == 0
    supervisor._end_operation()

    assert [client.requests for client in supervisor._managed_node_clients.values()] == [1, 1]
    # Cost bound: one request per node per period.
    assert supervisor_module.STATE_REFRESH_PERIOD_S >= 5.0


def test_state_changes_are_reported_only_outside_the_supervisors_own_operations():
    supervisor = _observing_supervisor()
    active = _state(State.PRIMARY_STATE_ACTIVE, "active")
    inactive = _state(State.PRIMARY_STATE_INACTIVE, "inactive")

    supervisor._begin_operation()
    supervisor._on_observed_state("cable_camera", active, inactive, "event")
    supervisor._end_operation()
    assert supervisor.changes == []

    supervisor._on_observed_state("cable_camera", active, inactive, "event")
    assert supervisor.changes == [("cable_camera", "active", "inactive", "event")]


def test_states_are_judged_only_once_an_operation_has_settled(monkeypatch):
    supervisor = _observing_supervisor()
    now = [1000.0]
    monkeypatch.setattr(supervisor_module, "monotonic", lambda: now[0])

    assert supervisor.lifecycle_settled() is True
    supervisor._begin_operation()
    assert supervisor.lifecycle_settled() is False
    supervisor._end_operation()
    # Its transition events may still be in flight.
    now[0] += supervisor_module.OPERATION_SETTLE_S / 2
    assert supervisor.lifecycle_settled() is False
    now[0] += supervisor_module.OPERATION_SETTLE_S
    assert supervisor.lifecycle_settled() is True


def test_each_sweep_refreshes_then_lets_the_manager_report():
    supervisor = _observing_supervisor()
    calls = []
    supervisor.state_sweep_callback = lambda: calls.append(
        [client.requests for client in supervisor._managed_node_clients.values()]
    )

    supervisor._state_sweep()

    assert calls == [[1, 1]]


def test_start_and_stop_count_as_operations_even_when_they_fail():
    supervisor = _observing_supervisor()
    seen = []

    def run(*_args, **_kwargs):
        seen.append(supervisor._operation_in_progress())
        raise RuntimeError("transition failed")

    supervisor._run_start = run
    supervisor._run_stop = run
    for operation in (supervisor.start, supervisor.stop):
        with pytest.raises(RuntimeError):
            operation()
    assert seen == [True, True]
    assert supervisor._operation_in_progress() is False
