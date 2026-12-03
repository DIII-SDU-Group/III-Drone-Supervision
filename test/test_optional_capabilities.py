"""A missing peripheral degrades its capability instead of failing the start.

The real profile's graph with lifecycle fakes: a missing cable camera, a
missing radar or a missing charger/gripper serial port leaves only the
entities of that capability (and the optional ones depending on them) down.
Control, the mission executor and custom operations come up, and the
supervisor reports each degraded entity with its reason.
"""

from lifecycle_msgs.msg import State
import pytest

from iii_drone_supervision.supervisor import Supervisor
import iii_drone_supervision.supervisor as supervisor_module
from iii_drone_supervision.system_spec import get_system_profile


class _Logger:
    def __getattr__(self, _name):
        return lambda *_args, **_kwargs: None


class _Node:
    def get_logger(self):
        return _Logger()


class _LifecycleFake:
    """Applies requested transitions; fails the ones listed for its node."""

    def __init__(self, key, fail, log, *, reachable=True):
        self._key = key
        self._fail = fail
        self._log = log
        self._state_id = State.PRIMARY_STATE_UNCONFIGURED if reachable else State.PRIMARY_STATE_UNKNOWN
        self.last_transition_failure = ""

    @property
    def state(self):
        return type("StateValue", (), {"id": self._state_id, "label": str(self._state_id)})()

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
        if transition in self._fail:
            self.last_transition_failure = "the node returned FAILURE or ERROR (its log has the cause)"
            return False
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


def _real_supervisor(failures: dict[str, set[str]], unreachable: set[str] = frozenset()):
    config = get_system_profile("real").build_supervision_config()
    supervisor = Supervisor.__new__(Supervisor)
    supervisor._managed_nodes_dict = config["managed_nodes"]
    supervisor._max_threads = 4
    supervisor.node = _Node()
    transitions = supervisor._expand_managed_node_transitions(config["managed_nodes"])
    supervisor._transition_tree, _, _ = supervisor._construct_transition_tree(transitions)
    log = []
    supervisor._managed_node_clients = {
        key: _LifecycleFake(key, failures.get(key, set()), log, reachable=key not in unreachable)
        for key in config["managed_nodes"]
    }
    return supervisor


def _active(supervisor) -> set[str]:
    return {key for key, client in supervisor._managed_node_clients.items() if client.is_active}


CONTROL = {
    "configuration_server",
    "tf",
    "trajectory_generator",
    "maneuver_controller",
    "mission_executor",
    "custom_operation",
}
PERCEPTION = {"cable_camera", "mmwave", "hough_transformer", "pl_dir_computer", "pl_mapper"}
OVERVIEW = {"powerline_overview_provider", "pylon_overview_provider"}
PAYLOAD = {"charger_gripper"}


@pytest.mark.parametrize(
    ("missing", "failure", "down"),
    [
        # The camera wrapper's activation fails when no frame arrives.
        ("cable_camera", {"activate"}, {"cable_camera", "hough_transformer", "pl_dir_computer", "pl_mapper",
                                         "powerline_overview_provider"}),
        # The radar driver opens its serial ports in on_configure.
        ("mmwave", {"configure"}, {"mmwave", "pl_mapper", "powerline_overview_provider"}),
        # The charger/gripper opens its serial port in on_activate.
        ("charger_gripper", {"activate"}, {"charger_gripper"}),
    ],
)
def test_a_missing_peripheral_degrades_only_its_capability(missing, failure, down):
    supervisor = _real_supervisor({missing: failure})

    success, _ = supervisor._manage_nodes("bringup", "activation")

    assert success is True
    everything = CONTROL | PERCEPTION | OVERVIEW | PAYLOAD
    assert _active(supervisor) == everything - down
    assert CONTROL <= _active(supervisor)
    degraded = supervisor.degraded_nodes()
    assert set(degraded) == down
    assert degraded[missing]["reason"].startswith(
        ("activate failed:" if "activate" in failure else "configure failed:")
    )
    assert "FAILURE or ERROR" in degraded[missing]["reason"]
    for dependent in down - {missing}:
        assert degraded[dependent]["reason"].startswith("not started: needs ")
    capabilities = {entry["capability"] for entry in degraded.values()}
    assert capabilities <= {"perception", "overview", "payload"}


def test_a_peripheral_brought_up_later_clears_its_degraded_entry():
    supervisor = _real_supervisor({"charger_gripper": {"activate"}})
    supervisor._manage_nodes("bringup", "activation")
    assert set(supervisor.degraded_nodes()) == {"charger_gripper"}

    # The serial port is plugged in; the next start brings it up.
    supervisor._managed_node_clients["charger_gripper"]._fail = set()
    success, _ = supervisor._manage_nodes("bringup", "activation")

    assert success is True
    assert supervisor.degraded_nodes() == {}
    assert "charger_gripper" in _active(supervisor)


def test_a_failing_control_entity_still_fails_the_start():
    supervisor = _real_supervisor({"maneuver_controller": {"activate"}})

    success, _ = supervisor._manage_nodes("bringup", "activation")

    assert success is False
    assert "mission_executor" not in _active(supervisor)


def test_an_optional_node_without_lifecycle_services_does_not_block_the_start(monkeypatch):
    # A peripheral process that never offers its lifecycle services (it keeps
    # crashing) is waited for once, then left out.
    monkeypatch.setattr(supervisor_module.rclpy, "ok", lambda: True)
    supervisor = _real_supervisor({}, unreachable={"mmwave"})
    original_wait = supervisor.wait_for_managed_nodes
    monkeypatch.setattr(
        supervisor,
        "wait_for_managed_nodes",
        lambda node_keys=None, timeout_sec=15.0, poll_sec=0.2: original_wait(
            node_keys=node_keys, timeout_sec=0.05, poll_sec=0.01
        ),
    )

    success, _ = supervisor.start(activate=True)

    assert success is True
    assert CONTROL <= _active(supervisor)
    degraded = supervisor.degraded_nodes()
    assert set(degraded) == {"mmwave", "pl_mapper", "powerline_overview_provider"}
    assert "lifecycle services are not available" in degraded["mmwave"]["reason"]


def test_a_required_node_without_lifecycle_services_still_fails_the_start(monkeypatch):
    monkeypatch.setattr(supervisor_module.rclpy, "ok", lambda: True)
    supervisor = _real_supervisor({}, unreachable={"trajectory_generator"})
    original_wait = supervisor.wait_for_managed_nodes
    monkeypatch.setattr(
        supervisor,
        "wait_for_managed_nodes",
        lambda node_keys=None, timeout_sec=15.0, poll_sec=0.2: original_wait(
            node_keys=node_keys, timeout_sec=0.05, poll_sec=0.01
        ),
    )

    success, _ = supervisor.start(activate=True)

    assert success is False


# --- What the daemon reports ---------------------------------------------------

from threading import Lock  # noqa: E402

from iii_drone_supervision.system_manager import EntityRuntimeState, SystemManager  # noqa: E402
import iii_drone_supervision.system_manager as system_manager_module  # noqa: E402


class _DegradedSupervisor:
    def __init__(self, degraded):
        self._degraded = degraded

    def degraded_nodes(self):
        return dict(self._degraded)

    def cached_node_states(self):
        return {}


def _manager_with_a_missing_camera():
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = True
    manager._profile_name = "real"
    manager._ensure_ros_runtime = lambda: None
    manager._log_location = lambda: {}
    manager._service_statuses = lambda: {"micro_ros_agent": {"ready": True, "reason": "ready"}}
    manager._entity_states = {
        "mission_executor": EntityRuntimeState(entity_id="mission_executor", alive=True, desired_active=True),
        "custom_operation": EntityRuntimeState(entity_id="custom_operation", alive=True, desired_active=True),
        # The wrapper process runs; its activation failed (no camera frames).
        "cable_camera": EntityRuntimeState(entity_id="cable_camera", alive=True, desired_active=False),
    }
    manager._supervisor = _DegradedSupervisor(
        {"cable_camera": {"capability": "perception", "reason": "activate failed: no answer within 30 s"}}
    )
    return manager


def test_the_runtime_snapshot_stays_active_and_names_the_degraded_entity():
    snapshot = _manager_with_a_missing_camera().runtime_snapshot()

    # Missions, custom operations and III Mission are not gated on it.
    assert snapshot["active"] is True
    assert snapshot["managed_nodes"]["cable_camera"] == "degraded"
    assert snapshot["degraded_entities"] == {
        "cable_camera": {"capability": "perception", "reason": "activate failed: no answer within 30 s"}
    }


def test_status_lists_the_degraded_entity_and_its_reason():
    status = _manager_with_a_missing_camera().status()

    assert status["degraded_entities"]["cable_camera"]["capability"] == "perception"


def test_health_is_degraded_with_the_entity_and_reason_but_the_system_is_active(monkeypatch):
    class _Subsystem:
        STATUS_OK, STATUS_DEGRADED, STATUS_UNAVAILABLE = 1, 2, 3

        def __init__(self):
            self.degraded_reasons = []

    class _System:
        SYSTEM_STATE_STOPPED, SYSTEM_STATE_RUNNING, SYSTEM_STATE_READY, SYSTEM_STATE_DEGRADED = 1, 3, 4, 5

    monkeypatch.setattr(system_manager_module, "SubsystemHealthStatus", _Subsystem)
    monkeypatch.setattr(system_manager_module, "SystemHealthStatus", _System)
    manager = _manager_with_a_missing_camera()
    manager._node = None

    message = manager.health_status_message()

    assert message.system_active is True
    assert message.degraded is True
    assert message.system_state == _System.SYSTEM_STATE_DEGRADED
    assert message.degraded_reasons == [
        "cable_camera: perception unavailable: activate failed: no answer within 30 s"
    ]
    camera = next(subsystem for subsystem in message.subsystems if subsystem.subsystem_id == "cable_camera")
    assert camera.degraded is True and camera.status == _Subsystem.STATUS_DEGRADED
