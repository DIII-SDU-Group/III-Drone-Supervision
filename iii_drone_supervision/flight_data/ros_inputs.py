"""The ROS inputs of the flight cut decision (docs/flight-data.md "Flights").

- ``/mission/status`` (``MissionModeStatus``: ``mission_active``,
  ``active_catalog_id``), published by the mission executor at 2 Hz,
  reliable and transient local;
- ``/mission/custom_operation/mode_status`` (``CustomOperationModeStatus``:
  ``operation_active``, ``active_operation``), published by the custom
  operation node at 2 Hz, best effort and transient local;
- ``/payload/charger_gripper/gripper_status`` (``GripperStatus``,
  ``CLOSED`` = 1), published by the charger gripper (``real``: best effort,
  volatile; ``sim``: reliable, volatile). ``opti_track`` and ``hil`` run no
  gripper, so it stays unknown there and a disarm during a custom operation
  cuts.

Each subscription is the compatible end of its publishers (best effort where
a publisher is; transient local only where every publisher is) with depth 1.
The node is never added to the daemon's executor: a thread takes the newest
message of each topic about every ``poll_s`` (a private executor's
``spin_once``), so a 100 Hz gripper status costs one Python callback per
poll instead of one per message.

An input not received for ``stale_after_s`` is unknown (``None``); the cut
policy then keeps its last known value.

The mission status also names the active entry's content
(``active_entry_hash``, ``catalog_hash``, the specification's and behaviour
trees' asset ids): ``RosInputSnapshot.mission_content``, for the flight's
``missions/`` copy and the ``mission_started`` event.

Two more inputs are not part of the cut decision: the configuration server's
flight record feed (``iii_drone_configuration.flight_record_feed``), JSON in
``std_msgs/String``, reliable and transient local: the active set (depth 1)
and the parameter updates (depth ``UPDATES_DEPTH``). Each message is handed
to ``on_active_set`` / ``on_parameter_update`` (parsed) on the polling thread.

API:

- ``RosInputSnapshot(mission_active, mission_id, custom_operation_active,
  custom_operation_id, gripper_closed, mission_content)``.
- ``InputState(stale_after_s, clock)``: pure; ``.mission(active, id)``,
  ``.custom_operation(active, id)``, ``.gripper(closed)``, ``.snapshot()``.
- ``RosInputs(stale_after_s=3.0, poll_s=0.2, <topic overrides>)``: ``start()``, ``stop()``,
  ``snapshot()``, ``status()``; ``watch_topics({topic: type})`` subscribes
  (best effort, depth 1) to the recording's required topics and
  ``topic_ages()`` says how long ago each last delivered a message (None:
  never), for the pre-arm recording gate. Never raises into the daemon: without
  ``rclpy`` or the interfaces every input stays unknown and ``status()`` says
  why.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import threading
import time
from typing import Any, Callable


MISSION_STATUS_TOPIC = "/mission/status"
ACTIVE_SET_TOPIC = "/configuration/configuration_server/active_set"
PARAMETER_UPDATES_TOPIC = "/configuration/configuration_server/parameter_updates"
UPDATES_DEPTH = 200
CUSTOM_OPERATION_STATUS_TOPIC = "/mission/custom_operation/mode_status"
GRIPPER_STATUS_TOPIC = "/payload/charger_gripper/gripper_status"
GRIPPER_STATUS_CLOSED = 1

DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_POLL_S = 0.2


@dataclass(frozen=True)
class RosInputSnapshot:
    mission_active: bool | None = None
    mission_id: str = ""
    custom_operation_active: bool | None = None
    custom_operation_id: str = ""
    gripper_closed: bool | None = None
    # The active mission's content: entry_hash, catalog_hash,
    # specification_asset_id, behavior_tree_asset_ids (empty when unknown).
    mission_content: tuple[tuple[str, Any], ...] = ()


def mission_content_of(msg: Any) -> dict[str, Any]:
    """The content fields of a ``MissionModeStatus``."""
    return {
        "entry_hash": str(getattr(msg, "active_entry_hash", "") or ""),
        "catalog_hash": str(getattr(msg, "catalog_hash", "") or ""),
        "specification_asset_id": str(getattr(msg, "active_specification_asset_id", "") or ""),
        "behavior_tree_asset_ids": tuple(str(item) for item in (getattr(msg, "active_behavior_tree_asset_ids", None) or ())),
    }


class InputState:
    """The latest value of each input and when it arrived; stale -> ``None``."""

    def __init__(self, stale_after_s: float = DEFAULT_STALE_AFTER_S, clock: Callable[[], float] = time.monotonic):
        self._stale = stale_after_s
        self._clock = clock
        self._lock = threading.Lock()
        self._mission: tuple[bool, str, float] | None = None
        self._mission_content: tuple[tuple[str, Any], ...] = ()
        self._custom_operation: tuple[bool, str, float] | None = None
        self._gripper: tuple[bool, float] | None = None

    def mission(self, active: bool, mission_id: str = "", content: dict[str, Any] | None = None) -> None:
        with self._lock:
            self._mission = (bool(active), str(mission_id or "") if active else "", self._clock())
            self._mission_content = tuple(sorted((key, value) for key, value in (content or {}).items() if value)) if active else ()

    def custom_operation(self, active: bool, operation_id: str = "") -> None:
        with self._lock:
            self._custom_operation = (bool(active), str(operation_id or "") if active else "", self._clock())

    def gripper(self, closed: bool) -> None:
        with self._lock:
            self._gripper = (bool(closed), self._clock())

    def _fresh(self, received: float) -> bool:
        return self._clock() - received <= self._stale

    def snapshot(self) -> RosInputSnapshot:
        with self._lock:
            mission, operation, gripper = self._mission, self._custom_operation, self._gripper
            content = self._mission_content
        mission_fresh = mission is not None and self._fresh(mission[2])
        operation_fresh = operation is not None and self._fresh(operation[2])
        gripper_fresh = gripper is not None and self._fresh(gripper[1])
        return RosInputSnapshot(
            mission_active=mission[0] if mission_fresh else None,
            mission_id=mission[1] if mission_fresh else "",
            custom_operation_active=operation[0] if operation_fresh else None,
            custom_operation_id=operation[1] if operation_fresh else "",
            gripper_closed=gripper[0] if gripper_fresh else None,
            mission_content=content if mission_fresh else (),
        )

    def ages(self) -> dict[str, float | None]:
        now = self._clock()
        with self._lock:
            return {
                "mission": None if self._mission is None else round(now - self._mission[2], 1),
                "custom_operation": None if self._custom_operation is None else round(now - self._custom_operation[2], 1),
                "gripper": None if self._gripper is None else round(now - self._gripper[1], 1),
            }


def _qos(*, reliable: bool, transient_local: bool, depth: int = 1) -> Any:
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if transient_local else DurabilityPolicy.VOLATILE,
    )


class RosInputs:
    """Subscribes the three inputs on an un-spun node and polls them."""

    def __init__(
        self,
        *,
        stale_after_s: float = DEFAULT_STALE_AFTER_S,
        poll_s: float = DEFAULT_POLL_S,
        clock: Callable[[], float] = time.monotonic,
        node_name: str = "flight_data_inputs",
        mission_topic: str = MISSION_STATUS_TOPIC,
        custom_operation_topic: str = CUSTOM_OPERATION_STATUS_TOPIC,
        gripper_topic: str = GRIPPER_STATUS_TOPIC,
        on_active_set: Callable[[dict], None] | None = None,
        on_parameter_update: Callable[[dict], None] | None = None,
    ):
        self._on_active_set = on_active_set
        self._on_parameter_update = on_parameter_update
        self._spin_lock = threading.Lock()
        self._watched: dict[str, float | None] = {}
        self._watch_errors: dict[str, str] = {}
        self.state = InputState(stale_after_s, clock)
        self._topics = (mission_topic, custom_operation_topic, gripper_topic)
        self._poll_s = poll_s
        self._node_name = node_name
        self._node: Any = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._error: str | None = None
        self._clock = clock

    # -- lifecycle ---------------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        try:
            self._create_node()
        except Exception as exc:  # no rclpy, no interfaces, no context
            self._error = f"flight data ROS inputs unavailable: {exc}"
            self._destroy_node()
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="flight-data-ros-inputs", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout)
        self._thread = None
        self._destroy_node()

    def _create_node(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from iii_drone_interfaces.msg import CustomOperationModeStatus, MissionModeStatus
        from magnetic_charger_gripper_interfaces.msg import GripperStatus

        if not rclpy.ok():
            rclpy.init(args=["--ros-args", "--disable-external-lib-logs"])
        node = rclpy.create_node(self._node_name, namespace="/supervision")
        self._node = node
        state = self.state
        mission_topic, custom_operation_topic, gripper_topic = self._topics
        node.create_subscription(
            MissionModeStatus,
            mission_topic,
            lambda msg: state.mission(bool(msg.mission_active), msg.active_catalog_id, mission_content_of(msg)),
            _qos(reliable=True, transient_local=True),
        )
        node.create_subscription(
            CustomOperationModeStatus,
            custom_operation_topic,
            lambda msg: state.custom_operation(bool(msg.operation_active), msg.active_operation),
            _qos(reliable=False, transient_local=True),
        )
        node.create_subscription(
            GripperStatus,
            gripper_topic,
            lambda msg: state.gripper(int(msg.gripper_status) == GRIPPER_STATUS_CLOSED),
            _qos(reliable=False, transient_local=False),
        )
        from std_msgs.msg import String

        for topic, handler, depth in (
            (ACTIVE_SET_TOPIC, self._on_active_set, 1),
            (PARAMETER_UPDATES_TOPIC, self._on_parameter_update, UPDATES_DEPTH),
        ):
            if handler is None:
                continue
            node.create_subscription(
                String,
                topic,
                lambda msg, handler=handler: self._deliver(handler, msg.data),
                _qos(reliable=True, transient_local=True, depth=depth),
            )
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        self._executor = executor

    def watch_topics(self, topics: dict[str, str]) -> None:
        """Follow these topics' arrival (best effort, depth 1; polled like the rest)."""
        import importlib

        with self._spin_lock:
            node = self._node
            for topic, type_name in topics.items():
                if topic in self._watched or topic in self._watch_errors:
                    continue
                if node is None:
                    self._watch_errors[topic] = "no ROS node"
                    continue
                try:
                    package, kind, name = type_name.split("/")
                    message_type = getattr(importlib.import_module(f"{package}.{kind}"), name)
                    self._watched[topic] = None
                    node.create_subscription(
                        message_type,
                        topic,
                        lambda _msg, topic=topic: self._watched.__setitem__(topic, self._clock()),
                        _qos(reliable=False, transient_local=False),
                    )
                except Exception as exc:
                    self._watched.pop(topic, None)
                    self._watch_errors[topic] = f"cannot subscribe ({type_name}): {exc}"

    def topic_ages(self) -> dict[str, float | None]:
        now = self._clock()
        ages: dict[str, float | None] = {
            topic: (None if received is None else round(now - received, 1))
            for topic, received in list(self._watched.items())
        }
        for topic in self._watch_errors:
            ages.setdefault(topic, None)
        return ages

    def _deliver(self, handler: Callable[[dict], None], data: str) -> None:
        try:
            document = json.loads(data)
        except ValueError:
            self._error = "flight data: an unreadable configuration feed message"
            return
        if not isinstance(document, dict):
            return
        try:
            handler(document)
        except Exception as exc:  # the recorder's failure never stops the inputs
            self._error = f"flight data: handling a configuration feed message failed: {exc}"

    def _destroy_node(self) -> None:
        executor, node = self._executor, self._node
        self._executor = None
        self._node = None
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=0.5)
            except Exception:  # silent: teardown or cleanup, best effort
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # silent: teardown or cleanup, best effort
                pass

    def _run(self) -> None:
        while not self._stop.is_set():
            executor = self._executor
            if executor is None:
                return
            try:
                # Depth 1 per cut input: at most one waiting message each,
                # plus some of a burst of parameter updates (rare; the rest
                # waits in the reader's queue for the next poll).
                with self._spin_lock:
                    for _ in range(8):
                        executor.spin_once(timeout_sec=0.0)
            except Exception as exc:  # the context shut down under us
                self._error = f"flight data ROS inputs stopped: {exc}"
                return
            self._stop.wait(self._poll_s)

    # -- readings ----------------------------------------------------------------

    def snapshot(self) -> RosInputSnapshot:
        return self.state.snapshot()

    def status(self) -> dict[str, Any]:
        return {
            "running": self._thread is not None and self._thread.is_alive(),
            "ages_s": self.state.ages(),
            "error": self._error,
        }
