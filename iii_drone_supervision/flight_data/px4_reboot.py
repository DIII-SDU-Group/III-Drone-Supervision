"""Reboot the flight controller through the PX4 link (``iii px4 reboot``).

The system daemon owns the shared PX4 link (``iii-px4-link.service``, one
``mavsdk_server``), so the reboot goes through it: one MAVSDK
``Action.reboot`` (``MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`` param1 = 1) on the
link's loop, holding the lock the clock keeper and the PX4 log downloader
hold, so it never interleaves with their MAVLink traffic. No second MAVLink
connection is opened.

A reboot is refused (``refusals``) unless all of these hold, read on the Pi
right before it is sent:

- PX4's link has a heartbeat (otherwise nothing can carry the reboot);
- the aircraft is disarmed and landed by PX4's own telemetry. A state that
  cannot be read (PX4 has not reported it) is overridden by ``force``; an
  armed or flying aircraft never is;
- no mission and no custom operation is active;
- the aircraft may not hang on the cable (``cable_hold``: the gripper reports
  CLOSED, Core reports it on the cable or a cable mission mode runs); never
  overridden by ``force``;
- no PX4 log downloads (the arming lock holds the aircraft on the ground);
- no lifecycle command (boot, start, stop, ...) runs on the daemon;
- III's flight stack is not running: the reboot drops PX4's uXRCE-DDS link
  and unregisters III's PX4 modes, so III is stopped first (``iii system
  stop``, or ``iii px4 reboot --restart-iii``, which stops it, reboots and
  starts it again);
- no other reboot runs.

Once sent, ``Px4Rebooter`` follows it on its own thread: the link drops
(PX4 stops sending heartbeats), PX4's heartbeat returns, PX4's parameters
are readable through the link again. Then ``after_return`` runs (PX4's
logs are listed unless the listing when the link returned succeeded, and the
clock keeper checks PX4's clock at once). ``status()`` follows the stages; the
open flight's timeline gets ``px4_reboot`` (sent), then
``px4_reboot_completed`` (``seconds``) or ``px4_reboot_failed`` (``error``),
so the gap in the flight's PX4 data is explained. The cut policy reads a
lost link as an unknown armed and in-air state and fires nothing, so the
reboot never cuts or opens a flight.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import threading
import time
from typing import Any, Callable, Mapping, Sequence

from ..cable_hold import CABLE_HOLD_CODE, RESOLVE as CABLE_HOLD_RESOLVE

PX4_REBOOT_REFUSED = "PX4_REBOOT_REFUSED"
PX4_REBOOT_IN_PROGRESS = "PX4_REBOOT_IN_PROGRESS"
# Daemon commands refused while the flight controller reboots: they would
# start III against a PX4 that is not there.
GATED_COMMANDS = ("boot", "start", "restart")

# Refusal codes.
LINK_DOWN = "PX4_LINK_DOWN"
VEHICLE_ARMED = "VEHICLE_ARMED"
VEHICLE_NOT_LANDED = "VEHICLE_NOT_LANDED"
VEHICLE_STATE_UNKNOWN = "VEHICLE_STATE_UNKNOWN"
MISSION_ACTIVE = "MISSION_ACTIVE"
CUSTOM_OPERATION_ACTIVE = "CUSTOM_OPERATION_ACTIVE"
PX4_LOG_DOWNLOADING = "PX4_LOG_DOWNLOADING"
LIFECYCLE_BUSY = "LIFECYCLE_BUSY"
III_RUNNING = "III_RUNNING"
REBOOT_RUNNING = "PX4_REBOOT_RUNNING"
CABLE_HOLD = CABLE_HOLD_CODE

# The parameter read to prove PX4's parameter server answers again.
PROBE_PARAMETER = "SYS_AUTOSTART"
ACK_TIMEOUT_SECONDS = 10.0
LOCK_TIMEOUT_SECONDS = 30.0
# MAVSDK marks PX4 lost after about 3 s without a heartbeat.
DROP_TIMEOUT_SECONDS = 20.0
# Without PX4's acknowledgement, how long a drop still counts as the reboot.
REFUSED_DROP_WINDOW_SECONDS = 5.0
RETURN_TIMEOUT_SECONDS = 120.0
PARAMETER_TIMEOUT_SECONDS = 30.0
POLL_SECONDS = 0.2

STATES_ACTIVE = ("sending", "rebooting", "returning", "parameters")
_LANDED_STATES = ("ON_GROUND", "UNKNOWN")


@dataclass(frozen=True)
class Refusal:
    code: str
    reason: str
    resolve: str | None = None
    # --force overrides it: only a vehicle state that cannot be read.
    overridable: bool = False

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def vehicle_refusals(telemetry: Any) -> list[Refusal]:
    """PX4's own armed and landed state, read from the link's telemetry."""
    if not getattr(telemetry, "connected", False):
        return []  # LINK_DOWN covers it
    armed = getattr(telemetry, "armed", None)
    in_air = getattr(telemetry, "in_air", None)
    landed = str(getattr(telemetry, "landed_state", "") or "UNKNOWN").upper()
    if armed is True:
        return [Refusal(VEHICLE_ARMED, "PX4 reports the aircraft armed",
                        "disarm and land first; --force never overrides an armed aircraft")]
    if in_air is True or landed not in _LANDED_STATES:
        return [Refusal(VEHICLE_NOT_LANDED,
                        f"PX4 reports the aircraft not landed ({landed.lower().replace('_', ' ')})",
                        "land and disarm first; --force never overrides a flying aircraft")]
    if armed is None or in_air is None:
        missing = " and ".join(name for name, value in (("armed", armed), ("landed", in_air)) if value is None)
        return [Refusal(VEHICLE_STATE_UNKNOWN, f"PX4 has not reported its {missing} state yet",
                        "wait a few seconds and try again, or pass --force when you know the aircraft "
                        "is disarmed on the ground", overridable=True)]
    return []


def refusals(
    *,
    telemetry: Any,
    link_error: str | None = None,
    inputs: Any = None,
    cable_hold: str | None = None,
    px4_log: Mapping[str, Any] | None = None,
    px4_log_message: Callable[[Mapping[str, Any]], str] | None = None,
    lifecycle: Sequence[str] = (),
    running: Sequence[str] = (),
    reboot: Mapping[str, Any] | None = None,
) -> list[Refusal]:
    """Every reason not to reboot the flight controller now (empty: go)."""
    found: list[Refusal] = []
    if reboot and reboot.get("active"):
        found.append(Refusal(REBOOT_RUNNING, f"a flight controller reboot is already running ({reboot.get('state')})",
                             "wait for it ('iii px4 reboot' reports it)"))
    if not getattr(telemetry, "connected", False):
        detail = f" ({link_error})" if link_error else ""
        found.append(Refusal(LINK_DOWN, f"the Pi's PX4 link has no heartbeat from PX4{detail}, so nothing can "
                             "carry the reboot",
                             "check the flight controller's power and link ('iii px4 inspect'), or power-cycle it"))
    found += vehicle_refusals(telemetry)
    if cable_hold:
        found.append(Refusal(CABLE_HOLD, cable_hold, CABLE_HOLD_RESOLVE))
    if inputs is not None:
        if getattr(inputs, "mission_active", None) is True:
            mission = getattr(inputs, "mission_id", "") or ""
            found.append(Refusal(MISSION_ACTIVE, f"mission {mission or '(unnamed)'} is active",
                                 "end the mission first (GUI or RC), then try again"))
        if getattr(inputs, "custom_operation_active", None) is True:
            operation = getattr(inputs, "custom_operation_id", "") or ""
            found.append(Refusal(CUSTOM_OPERATION_ACTIVE,
                                 f"a custom operation{' (' + operation + ')' if operation else ''} is active",
                                 "end the custom operation first (GUI), then try again"))
    if px4_log and px4_log.get("blocking"):
        message = px4_log_message(px4_log) if px4_log_message is not None else "a PX4 log is downloading"
        found.append(Refusal(PX4_LOG_DOWNLOADING, message,
                             "wait for the download to finish ('iii flight-data status')"))
    if lifecycle:
        found.append(Refusal(LIFECYCLE_BUSY,
                             f"the system daemon is running {', '.join(f'`{c}`' for c in lifecycle)}",
                             "wait for it to finish ('iii system status'), then try again"))
    if running:
        shown = ", ".join(sorted(running)[:6]) + (", ..." if len(running) > 6 else "")
        found.append(Refusal(III_RUNNING,
                             f"III's flight stack is running ({len(running)}: {shown}); a PX4 reboot drops its "
                             "uXRCE-DDS link and III's PX4 modes",
                             "stop III first ('iii system stop'), or pass --restart-iii to stop it, reboot and "
                             "start it again"))
    return found


def blocking(found: Sequence[Refusal], *, force: bool) -> list[Refusal]:
    """The refusals ``force`` does not override."""
    return [refusal for refusal in found if not (force and refusal.overridable)]


def describe(found: Sequence[Refusal]) -> str:
    return "; ".join(refusal.reason for refusal in found)


class Px4Rebooter:
    """Sends the reboot through the link and follows PX4 back."""

    def __init__(
        self,
        link: Any,
        *,
        on_event: Callable[[str, dict], None] | None = None,
        after_return: Callable[[], dict | None] | None = None,
        monotonic: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        now: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
        spawn: Callable[..., None] | None = None,
        ack_timeout_s: float = ACK_TIMEOUT_SECONDS,
        lock_timeout_s: float = LOCK_TIMEOUT_SECONDS,
        drop_timeout_s: float = DROP_TIMEOUT_SECONDS,
        return_timeout_s: float = RETURN_TIMEOUT_SECONDS,
        parameter_timeout_s: float = PARAMETER_TIMEOUT_SECONDS,
        refused_drop_window_s: float = REFUSED_DROP_WINDOW_SECONDS,
        poll_s: float = POLL_SECONDS,
    ):
        self._link = link
        self._on_event = on_event
        self._after_return = after_return
        self._monotonic = monotonic
        self._sleep = sleep
        self._now = now
        self._spawn = spawn or (
            lambda target, *args: threading.Thread(target=target, args=args, name="px4-reboot", daemon=True).start()
        )
        self._ack_timeout = ack_timeout_s
        self._lock_timeout = lock_timeout_s
        self._drop_timeout = drop_timeout_s
        self._return_timeout = return_timeout_s
        self._parameter_timeout = parameter_timeout_s
        self._refused_drop_window = refused_drop_window_s
        self._poll = poll_s
        self._lock = threading.Lock()
        self._count = 0
        self._status: dict[str, Any] = {"active": False, "state": "idle", "id": None}
        self._sent_at: float | None = None

    # -- state -------------------------------------------------------------------

    @property
    def active(self) -> bool:
        with self._lock:
            return bool(self._status.get("active"))

    def status(self) -> dict[str, Any]:
        with self._lock:
            status = dict(self._status)
            sent = self._sent_at
        if status.get("active") and sent is not None:
            status["elapsed_seconds"] = round(self._monotonic() - sent, 1)
        return status

    def _update(self, **changes: Any) -> None:
        with self._lock:
            self._status.update(changes)

    def _event(self, name: str, **fields: Any) -> None:
        if self._on_event is None:
            return
        try:
            self._on_event(name, fields)
        except Exception:
            pass

    def _seconds(self) -> float:
        sent = self._sent_at
        return round(self._monotonic() - sent, 1) if sent is not None else 0.0

    # -- the reboot --------------------------------------------------------------

    def start(self, *, forced: bool = False, overridden: Sequence[str] = ()) -> dict[str, Any]:
        """Begin a reboot (the caller has checked ``refusals``); answers at once."""
        with self._lock:
            if self._status.get("active"):
                raise RuntimeError("a flight controller reboot is already running")
            self._count += 1
            self._sent_at = self._monotonic()
            requested = self._now().astimezone(timezone.utc).isoformat().replace("+00:00", "Z")
            self._status = {
                "active": True,
                "state": "sending",
                "id": self._count,
                "requested_at": requested,
                "forced": bool(forced),
                "overridden": list(overridden),
                "seconds": None,
                "link_dropped_after_seconds": None,
                "heartbeat_after_seconds": None,
                "parameters_after_seconds": None,
                "clock": None,
                "error": None,
                "detail": "sending the reboot to PX4",
            }
        fields: dict[str, Any] = {"forced": bool(forced)}
        if overridden:
            fields["overridden"] = list(overridden)
        self._event("px4_reboot", **fields)
        self._spawn(self._run)
        return self.status()

    def _connected_since(self) -> float | None:
        try:
            return self._link.connected_since()
        except Exception:
            return None

    def _connected(self) -> bool:
        try:
            return bool(self._link.telemetry().connected)
        except Exception:
            return False

    def _wait(self, condition: Callable[[], bool], deadline: float) -> bool:
        while True:
            if condition():
                return True
            if self._monotonic() >= deadline:
                return False
            self._sleep(self._poll)

    def _run(self) -> None:
        try:
            self._sequence()
        except Exception as exc:
            self._fail(str(exc) or type(exc).__name__)

    def _fail(self, error: str) -> None:
        seconds = self._seconds()
        self._update(active=False, state="failed", error=error, seconds=seconds, detail=error)
        self._event("px4_reboot_failed", error=error, seconds=seconds)
        print(f"[px4_reboot] failed after {seconds:.1f} s: {error}", flush=True)

    def _sequence(self) -> None:
        before = self._connected_since()
        print("[px4_reboot] sending the reboot to PX4", flush=True)
        ack_error: str | None = None
        try:
            self._link.run(lambda system: system.action.reboot(), self._ack_timeout,
                           lock_timeout_s=self._lock_timeout)
        except Exception as exc:
            # PX4 may reboot before its acknowledgement gets through.
            ack_error = str(exc) or type(exc).__name__
        sent = self._sent_at or self._monotonic()

        def dropped() -> bool:
            return self._connected_since() != before or not self._connected()

        self._update(state="rebooting", detail="waiting for PX4's link to drop")
        window = self._refused_drop_window if ack_error is not None else self._drop_timeout
        if not self._wait(dropped, self._monotonic() + window):
            if ack_error is not None:
                raise RuntimeError(f"PX4 did not take the reboot: {ack_error}")
            raise RuntimeError(
                f"PX4 acknowledged the reboot but its link did not drop within {self._drop_timeout:.0f} s"
            )
        self._update(link_dropped_after_seconds=round(self._monotonic() - sent, 1),
                     state="returning", detail="waiting for PX4's heartbeat")

        def back() -> bool:
            since = self._connected_since()
            return since is not None and since != before and self._connected()

        if not self._wait(back, sent + self._return_timeout):
            raise RuntimeError(
                f"PX4's heartbeat did not return within {self._return_timeout:.0f} s of the reboot; "
                "check the flight controller (power, link), or power-cycle it"
            )
        self._update(heartbeat_after_seconds=round(self._monotonic() - sent, 1),
                     state="parameters", detail="waiting for PX4's parameters")
        deadline = self._monotonic() + self._parameter_timeout
        last = "no answer"
        while True:
            try:
                self._link.run(lambda system: system.param.get_param_int(PROBE_PARAMETER), 5.0,
                               lock_timeout_s=self._lock_timeout)
                break
            except Exception as exc:
                last = str(exc) or type(exc).__name__
            if self._monotonic() >= deadline:
                raise RuntimeError(
                    f"PX4 is back but its parameters did not answer within {self._parameter_timeout:.0f} s: {last}"
                )
            self._sleep(1.0)
        seconds = self._seconds()
        self._update(parameters_after_seconds=seconds)
        clock = None
        if self._after_return is not None:
            try:
                clock = self._after_return()
            except Exception as exc:
                clock = {"error": str(exc)}
        self._update(active=False, state="done", seconds=seconds, clock=clock,
                     detail=f"PX4 is back with its parameters after {seconds:.1f} s")
        fields: dict[str, Any] = {"seconds": seconds}
        with self._lock:
            heartbeat = self._status.get("heartbeat_after_seconds")
        if heartbeat is not None:
            fields["heartbeat_after_seconds"] = heartbeat
        self._event("px4_reboot_completed", **fields)
        print(f"[px4_reboot] PX4 is back with its parameters after {seconds:.1f} s", flush=True)
