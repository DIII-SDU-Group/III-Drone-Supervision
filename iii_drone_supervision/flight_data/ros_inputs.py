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

Not part of the cut decision either, for the timeline only
(docs/flight-data.md "timeline.jsonl"): PX4's vehicle status
(``/fmu/out/vehicle_status_v1``: ``nav_state``, ``failsafe``; best effort,
2 Hz) for the ``px4_mode`` events, and the mission status's last Mission
Exit (``exit_reason``, ``exit_px4_nav_state``, ``exit_stamp``) and mode
registry (``mode_id`` -> ``display_name``) for ``mission_ended`` and the
external modes' names, and its last cancelled mission start
(``start_cancelled_*``: PX4 left III Mission during its hold) for
``mission_start_cancelled``. Without ``px4_msgs`` the vehicle status stays
unknown and ``status()`` says why.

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
- ``call_split(timeout_s) -> (ok, error)``: the boot's recorder's split
  service (``/rosbag2_recorder/split_bagfile``), called at a cut.
- ``on_gps(fix_type, time_utc_usec, timestamp, timestamp_sample,
  received_ns)``: each PX4 GPS sample (``/fmu/out/vehicle_gps_position``)
  with its DDS reception time, for chrony's PX4 GPS reference clock
  (``gps_time``).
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
VEHICLE_STATUS_TOPIC = "/fmu/out/vehicle_status_v1"
# PX4's GPS fix and UTC (px4_msgs SensorGps), for the onboard clock
# (gps_time: chrony's PX4 GPS reference clock).
GPS_TOPIC = "/fmu/out/vehicle_gps_position"
# The boot's recorder's split service (rosbag2_interfaces/srv/SplitBagfile):
# a cut closes the current bag file there (recorder.BagRecorder.split).
SPLIT_SERVICE = "/rosbag2_recorder/split_bagfile"
# PX4's VehicleStatus.nav_state names (px4_msgs NAVIGATION_STATE_*); 23-30
# are the external modes (III's mission modes, the Custom Operation), named
# from the mission status's mode registry where it knows them.
NAV_STATE_NAMES = {
    0: "Manual", 1: "Altitude", 2: "Position", 3: "Mission", 4: "Hold", 5: "Return", 6: "Position slow",
    10: "Acro", 12: "Descend", 13: "Termination", 14: "Offboard", 15: "Stabilized", 17: "Takeoff", 18: "Land",
    19: "Follow target", 20: "Precision land", 21: "Orbit", 22: "VTOL takeoff",
    **{23 + index: f"External {index + 1}" for index in range(8)},
}


def nav_state_name(nav_state: int, mode_names: dict[int, str] | None = None) -> str:
    """``Hold``, ``Inspection Demo`` (an external mode the mission registry names), ``nav_state 7``."""
    if mode_names and nav_state in mode_names:
        return mode_names[nav_state]
    return NAV_STATE_NAMES.get(int(nav_state), f"nav_state {int(nav_state)}")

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
    # PX4's mode (VehicleStatus.nav_state) and failsafe flag (None: unknown).
    px4_nav_state: int | None = None
    px4_failsafe: bool | None = None
    # The mission executor's last Mission Exit: (reason, PX4 nav_state, epoch
    # seconds), () when none; its mode registry ((mode_id, display name), ...).
    mission_exit: tuple[Any, ...] = ()
    mode_names: tuple[tuple[int, str], ...] = ()
    # The executor's last cancelled mission start: (mission id, seconds of the
    # hold, PX4 nav_state after, epoch seconds), () when none.
    start_cancelled: tuple[Any, ...] = ()


def start_cancelled_of(msg: Any) -> tuple[Any, ...]:
    """``(mission id, elapsed s, PX4 nav_state, epoch seconds)`` of a ``MissionModeStatus``'s last cancelled start, or ``()``."""
    stamp = getattr(msg, "start_cancelled_stamp", None)
    seconds = float(getattr(stamp, "sec", 0) or 0) + float(getattr(stamp, "nanosec", 0) or 0) / 1e9
    if seconds <= 0:
        return ()
    return (str(getattr(msg, "start_cancelled_mission_id", "") or ""),
            round(float(getattr(msg, "start_cancelled_elapsed_s", 0.0) or 0.0), 2),
            int(getattr(msg, "start_cancelled_px4_nav_state", 255)), round(seconds, 3))


def mission_exit_of(msg: Any) -> tuple[Any, ...]:
    """``(reason, PX4 nav_state, epoch seconds)`` of a ``MissionModeStatus``'s last Mission Exit, or ``()``."""
    reason = str(getattr(msg, "exit_reason", "") or "")
    stamp = getattr(msg, "exit_stamp", None)
    seconds = float(getattr(stamp, "sec", 0) or 0) + float(getattr(stamp, "nanosec", 0) or 0) / 1e9
    if not reason or reason == "none" or seconds <= 0:
        return ()
    return (reason, int(getattr(msg, "exit_px4_nav_state", 0) or 0), round(seconds, 3))


def mode_names_of(msg: Any) -> tuple[tuple[int, str], ...]:
    """``((mode_id, display name), ...)`` of a ``MissionModeStatus``'s registered modes."""
    names = []
    for entry in getattr(msg, "modes", None) or ():
        if getattr(entry, "mode_id_valid", False) and getattr(entry, "display_name", ""):
            names.append((int(entry.mode_id), str(entry.display_name)))
    return tuple(sorted(names))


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
        self._px4: tuple[int, bool, float] | None = None
        self._mission_exit: tuple[Any, ...] = ()
        self._mode_names: tuple[tuple[int, str], ...] = ()
        self._start_cancelled: tuple[Any, ...] = ()

    def mission(self, active: bool, mission_id: str = "", content: dict[str, Any] | None = None,
                exit: tuple[Any, ...] = (), mode_names: tuple[tuple[int, str], ...] = (),
                start_cancelled: tuple[Any, ...] = ()) -> None:
        with self._lock:
            if start_cancelled:
                self._start_cancelled = tuple(start_cancelled)
            self._mission = (bool(active), str(mission_id or "") if active else "", self._clock())
            self._mission_content = tuple(sorted((key, value) for key, value in (content or {}).items() if value)) if active else ()
            self._mission_exit = tuple(exit or ())
            if mode_names:
                self._mode_names = tuple(mode_names)

    def px4_status(self, nav_state: int, failsafe: bool) -> None:
        with self._lock:
            self._px4 = (int(nav_state), bool(failsafe), self._clock())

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
            px4, mission_exit, mode_names = self._px4, self._mission_exit, self._mode_names
            start_cancelled = self._start_cancelled
        mission_fresh = mission is not None and self._fresh(mission[2])
        operation_fresh = operation is not None and self._fresh(operation[2])
        gripper_fresh = gripper is not None and self._fresh(gripper[1])
        px4_fresh = px4 is not None and self._fresh(px4[2])
        return RosInputSnapshot(
            mission_active=mission[0] if mission_fresh else None,
            mission_id=mission[1] if mission_fresh else "",
            custom_operation_active=operation[0] if operation_fresh else None,
            custom_operation_id=operation[1] if operation_fresh else "",
            gripper_closed=gripper[0] if gripper_fresh else None,
            mission_content=content if mission_fresh else (),
            px4_nav_state=px4[0] if px4_fresh else None,
            px4_failsafe=px4[1] if px4_fresh else None,
            mission_exit=mission_exit,
            mode_names=mode_names,
            start_cancelled=start_cancelled,
        )

    def ages(self) -> dict[str, float | None]:
        now = self._clock()
        with self._lock:
            return {
                "mission": None if self._mission is None else round(now - self._mission[2], 1),
                "custom_operation": None if self._custom_operation is None else round(now - self._custom_operation[2], 1),
                "gripper": None if self._gripper is None else round(now - self._gripper[1], 1),
                "px4_status": None if self._px4 is None else round(now - self._px4[2], 1),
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
        vehicle_status_topic: str = VEHICLE_STATUS_TOPIC,
        on_active_set: Callable[[dict], None] | None = None,
        on_parameter_update: Callable[[dict], None] | None = None,
        on_gps: Callable[..., None] | None = None,
        gps_topic: str = GPS_TOPIC,
    ):
        self._on_gps = on_gps
        self._gps_topic = gps_topic
        self._split_client: Any = None
        self._on_active_set = on_active_set
        self._on_parameter_update = on_parameter_update
        self._spin_lock = threading.Lock()
        self._watched: dict[str, float | None] = {}
        self._watch_errors: dict[str, str] = {}
        self.state = InputState(stale_after_s, clock)
        self._topics = (mission_topic, custom_operation_topic, gripper_topic)
        self._vehicle_status_topic = vehicle_status_topic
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
            lambda msg: state.mission(bool(msg.mission_active), msg.active_catalog_id, mission_content_of(msg),
                                      mission_exit_of(msg), mode_names_of(msg), start_cancelled_of(msg)),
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
        try:
            from px4_msgs.msg import VehicleStatus

            node.create_subscription(
                VehicleStatus,
                self._vehicle_status_topic,
                lambda msg: state.px4_status(int(msg.nav_state), bool(msg.failsafe)),
                _qos(reliable=False, transient_local=False),
            )
        except Exception as exc:  # no px4_msgs: the timeline has no px4_mode events
            self._error = f"flight data: PX4's vehicle status not followed: {exc}"
        if self._on_gps is not None:
            try:
                from px4_msgs.msg import SensorGps

                node.create_subscription(
                    SensorGps,
                    self._gps_topic,
                    self._gps_sample,
                    _qos(reliable=False, transient_local=False),
                )
            except Exception as exc:  # no px4_msgs: no GPS time for chrony
                self._error = f"flight data: PX4's GPS not followed: {exc}"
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

    def _gps_sample(self, msg: Any, info: Any = None) -> None:
        """A PX4 GPS sample with its reception time (the middleware's, else now)."""
        received = None
        try:
            received = int(info["received_timestamp"]) if info else None
        except (KeyError, TypeError, ValueError):
            received = None
        if not received:
            received = time.time_ns()
        try:
            self._on_gps(int(msg.fix_type), int(msg.time_utc_usec), int(msg.timestamp),
                         int(msg.timestamp_sample), received)
        except Exception as exc:  # the clock feed never stops the inputs
            self._error = f"flight data: handling a GPS sample failed: {exc}"

    def call_split(self, timeout_s: float = 5.0) -> tuple[bool, str]:
        """Split the boot's recording (``/rosbag2_recorder/split_bagfile``): (ok, error)."""
        node = self._node
        if node is None:
            return False, self._error or "the flight data ROS node is not running"
        try:
            from rosbag2_interfaces.srv import SplitBagfile
        except Exception as exc:  # no rosbag2_interfaces
            return False, f"rosbag2_interfaces unavailable: {exc}"
        deadline = time.monotonic() + timeout_s
        with self._spin_lock:
            client = self._split_client
            if client is None:
                client = node.create_client(SplitBagfile, SPLIT_SERVICE)
                self._split_client = client
        if not client.wait_for_service(timeout_sec=max(0.1, timeout_s)):
            return False, f"{SPLIT_SERVICE} is not available"
        with self._spin_lock:
            future = client.call_async(SplitBagfile.Request())
        while not future.done():
            if time.monotonic() >= deadline or self._stop.is_set():
                try:
                    client.remove_pending_request(future)
                except Exception:  # silent: the request is dropped either way
                    pass
                return False, f"{SPLIT_SERVICE} did not answer within {timeout_s:g} s"
            executor = self._executor
            if executor is None:
                return False, "the flight data ROS node stopped"
            with self._spin_lock:
                executor.spin_once(timeout_sec=0.02)
        if future.exception() is not None:
            return False, f"{SPLIT_SERVICE} failed: {future.exception()}"
        return True, ""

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
        self._split_client = None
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
