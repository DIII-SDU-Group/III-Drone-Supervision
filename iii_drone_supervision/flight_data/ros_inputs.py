"""The ROS inputs of the flight cut decision (docs/flight-data.md "Flights").

- ``/mission/status`` (``MissionModeStatus``: ``mission_active``,
  ``active_catalog_id``), published by the mission executor at 2 Hz,
  reliable and transient local;
- ``/mission/custom_operation/mode_status`` (``CustomOperationModeStatus``:
  ``operation_active``, ``active_operation``), published by the custom
  operation node at 2 Hz, best effort and transient local;
- ``/payload/charger_gripper/gripper_status`` (``GripperStatus``,
  ``CLOSED`` = 1), published by the charger gripper (``real``: best effort,
  volatile, every 10 ms; ``sim``: reliable, volatile). ``opti_track`` and
  ``hil`` run no gripper, so it stays unknown there and a disarm during a
  custom operation cuts.

Each subscription is the compatible end of its publishers (best effort where
a publisher is; transient local only where every publisher is) with depth 1.
The node is never added to the daemon's executor: a thread takes the newest
message of each topic about every ``poll_s`` (a private executor's
``spin_once``), so a 100 Hz gripper status costs one Python callback per
poll instead of one per message.

An input not received for ``stale_after_s`` is unknown (``None``); the cut
policy then keeps its last known value.

The same node carries the daemon's end of the PX4 log download arming lock
(``arming_lock``): it publishes the lock token on
``/supervision/flight_data/px4_log_download`` (``std_msgs/UInt32``, reliable,
volatile) every ``LOCK_PUBLISH_S`` and at once on a change, and takes the
mission executor's confirmations from ``/mission/px4_log_download_arming_check``.

API:

- ``RosInputSnapshot(mission_active, mission_id, custom_operation_active,
  custom_operation_id, gripper_closed)``.
- ``InputState(stale_after_s, clock)``: pure; ``.mission(active, id)``,
  ``.custom_operation(active, id)``, ``.gripper(closed)``, ``.snapshot()``.
- ``RosInputs(stale_after_s=3.0, poll_s=0.2, <topic overrides>)``: ``start()``, ``stop()``,
  ``snapshot()``, ``status()``, ``set_download_lock(token)``,
  ``arming_check_ack() -> (token, monotonic time) | None``. Never raises into the daemon: without
  ``rclpy`` or the interfaces every input stays unknown and ``status()`` says
  why.
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import Any, Callable


MISSION_STATUS_TOPIC = "/mission/status"
CUSTOM_OPERATION_STATUS_TOPIC = "/mission/custom_operation/mode_status"
GRIPPER_STATUS_TOPIC = "/payload/charger_gripper/gripper_status"
GRIPPER_STATUS_CLOSED = 1

DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_POLL_S = 0.2
LOCK_PUBLISH_S = 0.5


@dataclass(frozen=True)
class RosInputSnapshot:
    mission_active: bool | None = None
    mission_id: str = ""
    custom_operation_active: bool | None = None
    custom_operation_id: str = ""
    gripper_closed: bool | None = None


class InputState:
    """The latest value of each input and when it arrived; stale -> ``None``."""

    def __init__(self, stale_after_s: float = DEFAULT_STALE_AFTER_S, clock: Callable[[], float] = time.monotonic):
        self._stale = stale_after_s
        self._clock = clock
        self._lock = threading.Lock()
        self._mission: tuple[bool, str, float] | None = None
        self._custom_operation: tuple[bool, str, float] | None = None
        self._gripper: tuple[bool, float] | None = None

    def mission(self, active: bool, mission_id: str = "") -> None:
        with self._lock:
            self._mission = (bool(active), str(mission_id or "") if active else "", self._clock())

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
        mission_fresh = mission is not None and self._fresh(mission[2])
        operation_fresh = operation is not None and self._fresh(operation[2])
        gripper_fresh = gripper is not None and self._fresh(gripper[1])
        return RosInputSnapshot(
            mission_active=mission[0] if mission_fresh else None,
            mission_id=mission[1] if mission_fresh else "",
            custom_operation_active=operation[0] if operation_fresh else None,
            custom_operation_id=operation[1] if operation_fresh else "",
            gripper_closed=gripper[0] if gripper_fresh else None,
        )

    def ages(self) -> dict[str, float | None]:
        now = self._clock()
        with self._lock:
            return {
                "mission": None if self._mission is None else round(now - self._mission[2], 1),
                "custom_operation": None if self._custom_operation is None else round(now - self._custom_operation[2], 1),
                "gripper": None if self._gripper is None else round(now - self._gripper[1], 1),
            }


def _qos(*, reliable: bool, transient_local: bool) -> Any:
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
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
    ):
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
        # The PX4 log download arming lock (arming_lock).
        self._lock_token = 0
        self._lock_published: tuple[int, float] | None = None
        self._lock_publisher: Any = None
        self._lock_message: Any = None
        self._ack: tuple[int, float] | None = None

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
        from iii_drone_interfaces.msg import CustomOperationModeStatus, GripperStatus, MissionModeStatus

        if not rclpy.ok():
            rclpy.init(args=["--ros-args", "--disable-external-lib-logs"])
        node = rclpy.create_node(self._node_name, namespace="/supervision")
        self._node = node
        state = self.state
        mission_topic, custom_operation_topic, gripper_topic = self._topics
        node.create_subscription(
            MissionModeStatus,
            mission_topic,
            lambda msg: state.mission(bool(msg.mission_active), msg.active_catalog_id),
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
        self._create_arming_lock(node)
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        self._executor = executor

    def _create_arming_lock(self, node: Any) -> None:
        from std_msgs.msg import UInt32
        from .arming_lock import ACK_TOPIC, LOCK_TOPIC

        qos = _qos(reliable=True, transient_local=False)
        self._lock_message = UInt32
        self._lock_publisher = node.create_publisher(UInt32, LOCK_TOPIC, qos)

        def acknowledged(msg: Any) -> None:
            self._ack = (int(msg.data), self._clock())

        node.create_subscription(UInt32, ACK_TOPIC, acknowledged, qos)

    def _publish_lock(self) -> None:
        publisher, message = self._lock_publisher, self._lock_message
        if publisher is None or message is None:
            return
        token, now = self._lock_token, self._clock()
        last = self._lock_published
        if last is not None and last[0] == token and now - last[1] < LOCK_PUBLISH_S:
            return
        publisher.publish(message(data=int(token)))
        self._lock_published = (token, now)

    def _destroy_node(self) -> None:
        executor, node = self._executor, self._node
        self._executor = None
        self._node = None
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=0.5)
            except Exception:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass

    def _run(self) -> None:
        while not self._stop.is_set():
            executor = self._executor
            if executor is None:
                return
            try:
                self._publish_lock()
                # Depth 1 per topic: at most one waiting message each.
                for _ in range(5):
                    executor.spin_once(timeout_sec=0.0)
            except Exception as exc:  # the context shut down under us
                self._error = f"flight data ROS inputs stopped: {exc}"
                return
            self._stop.wait(self._poll_s)

    # -- readings ----------------------------------------------------------------

    def snapshot(self) -> RosInputSnapshot:
        return self.state.snapshot()

    # -- the PX4 log download arming lock --------------------------------------------

    def set_download_lock(self, token: int) -> None:
        """Publish ``token`` (0: released) from the next poll on."""
        self._lock_token = int(token)
        self._lock_published = None

    def arming_check_ack(self) -> tuple[int, float] | None:
        """The arming check's last confirmation: (token, monotonic time received)."""
        if self._thread is None or not self._thread.is_alive():
            return None
        return self._ack

    def status(self) -> dict[str, Any]:
        return {
            "running": self._thread is not None and self._thread.is_alive(),
            "ages_s": self.state.ages(),
            "error": self._error,
        }
