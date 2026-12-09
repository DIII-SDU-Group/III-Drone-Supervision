"""The system daemon's holds at III's arming authority.

III has one arming authority (``arming_authority`` in III-Drone-Mission, a
boot service of the system daemon; docs/runtime-launch-and-node-graph.md,
"Arming authority"). It registers one PX4 external arming check and has PX4
deny arming while any hold is active. Owners place a hold with
``/arming_authority/hold`` (``iii_drone_interfaces/srv/SetArmingHold``) and
keep it by holding again before its ttl ends; the authority lists the active
holds and its PX4 registration on ``/arming_authority/status``
(``ArmingAuthorityStatus``, reliable, transient local, about once a second).

``ArmingHolds`` is the daemon's client. Two kinds of hold, neither waits:

- a *condition* hold, ``hold(name, reason)`` and ``release(name)`` (owner
  ``system_daemon/<name>``): held while a condition lasts (the PX4 log
  download, the flight controller reboot, an unhealthy recording); one per
  name;
- an *operation* hold, ``acquire(name, reason, timeout_s)`` and
  ``release_owner(owner)``, or ``holding(...)`` around a block: every call
  gets its own owner (``system_daemon/<name>/<n>``), so two overlapping
  operations never release each other's hold, and the hold ends at the
  operation's timeout even when the operation hangs (it is released and
  logged then; arming audit D7).

Its own thread sends them at once and refreshes every ``REFRESH_S`` (ttl
``DEFAULT_TTL_S``), and sends a hold again at once when the authority's status
lacks it (an authority restart). ``authority()`` is the authority's last status
as received (``AuthorityStatus``, with its monotonic receipt time);
``status()`` is the ``arming`` object of the daemon's status reply (``iii
system status``). ``unreachable()`` says why holds cannot reach the authority
now (no client, no or a stale status, its service not ready), and the thread
logs a WARN when wanted holds cannot be sent and again when they can: a hold
that cannot be placed is never silent.

The node is never added to the daemon's executor: the thread spins a private
executor, as ``flight_data.ros_inputs`` does. Without ``rclpy`` or the
interfaces nothing is held and ``status()`` says why; it never raises into
the daemon.

``HoldBook`` is the pure part (wanted holds, what to send when), tested
without ROS.
"""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass, field
import itertools
import logging
import threading
import time
from typing import Any, Callable, Iterator

from .log_setup import get_logger

LOGGER = get_logger("iii.arming_holds")

HOLD_SERVICE = "/arming_authority/hold"
STATUS_TOPIC = "/arming_authority/status"
OWNER_PREFIX = "system_daemon"
# A dead daemon blocks arming for at most this long.
DEFAULT_TTL_S = 10.0
REFRESH_S = 3.0
# The authority publishes its status about once a second.
STATUS_STALE_S = 3.5
POLL_S = 0.1
# A request the authority never answered is forgotten after this long.
REQUEST_TIMEOUT_S = 5.0

OP_HOLD = 0
OP_RELEASE = 1


@dataclass(frozen=True)
class HeldEntry:
    owner: str
    reason: str
    age_s: float
    ttl_s: float
    expires_in_s: float
    reported_to_px4: bool

    def as_dict(self) -> dict:
        return {
            "owner": self.owner,
            "reason": self.reason,
            "age_s": round(self.age_s, 1),
            "ttl_s": round(self.ttl_s, 1),
            "expires_in_s": round(self.expires_in_s, 1),
            "reported_to_px4": self.reported_to_px4,
        }


@dataclass(frozen=True)
class AuthorityStatus:
    """The authority's status message and when (monotonic) it arrived."""

    received_at: float
    px4_registered: bool = False
    px4_detail: str = ""
    last_px4_request_age_s: float = -1.0
    px4_requests: int = 0
    arming_denied: bool = False
    max_ttl_s: float = 0.0
    holds: tuple[HeldEntry, ...] = field(default_factory=tuple)

    @classmethod
    def from_message(cls, message: Any, received_at: float) -> "AuthorityStatus":
        return cls(
            received_at=received_at,
            px4_registered=bool(message.px4_registered),
            px4_detail=str(message.px4_detail),
            last_px4_request_age_s=float(message.last_px4_request_age_s),
            px4_requests=int(message.px4_requests),
            arming_denied=bool(message.arming_denied),
            max_ttl_s=float(message.max_ttl_s),
            holds=tuple(
                HeldEntry(
                    owner=str(hold.owner),
                    reason=str(hold.reason),
                    age_s=float(hold.age_s),
                    ttl_s=float(hold.ttl_s),
                    expires_in_s=float(hold.expires_in_s),
                    reported_to_px4=bool(hold.reported_to_px4),
                )
                for hold in message.holds
            ),
        )

    def hold(self, owner: str) -> HeldEntry | None:
        return next((entry for entry in self.holds if entry.owner == owner), None)

    def as_dict(self, now: float) -> dict:
        return {
            "status_age_s": round(now - self.received_at, 1),
            "px4_registered": self.px4_registered,
            "px4_detail": self.px4_detail,
            "last_px4_request_age_s": (
                None if self.last_px4_request_age_s < 0 else round(self.last_px4_request_age_s, 1)
            ),
            "px4_requests": self.px4_requests,
            "arming_denied": self.arming_denied,
            "max_ttl_s": self.max_ttl_s,
            "holds": [entry.as_dict() for entry in self.holds],
        }


@dataclass
class _Wanted:
    reason: str
    ttl_s: float
    # Monotonic time it was last sent (None: send now).
    sent_at: float | None = None
    # Monotonic time an operation hold ends even if never released (D7).
    deadline: float | None = None


class HoldBook:
    """The wanted holds and what to send when; no ROS. Thread safe."""

    def __init__(
        self,
        *,
        prefix: str = OWNER_PREFIX,
        refresh_s: float = REFRESH_S,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._prefix = prefix
        self._refresh = refresh_s
        self._clock = clock
        self._lock = threading.Lock()
        self._wanted: dict[str, _Wanted] = {}
        self._releases: list[str] = []
        self._authority: AuthorityStatus | None = None
        self._sequence = itertools.count(1)
        # Operation holds released at their timeout, for the log: (owner, reason).
        self._expired: list[tuple[str, str]] = []

    def owner(self, name: str) -> str:
        return f"{self._prefix}/{name}"

    def acquire(self, name: str, reason: str, *, timeout_s: float, ttl_s: float = DEFAULT_TTL_S) -> str:
        """An operation hold with its own owner; it ends at ``timeout_s`` unless released first."""
        with self._lock:
            owner = f"{self.owner(name)}/{next(self._sequence)}"
            self._wanted[owner] = _Wanted(reason=reason, ttl_s=ttl_s, deadline=self._clock() + max(0.0, timeout_s))
        return owner

    def release_owner(self, owner: str) -> bool:
        """End an operation hold (its owner from ``acquire``)."""
        with self._lock:
            held = self._wanted.pop(owner, None) is not None
            if held and owner not in self._releases:
                self._releases.append(owner)
            return held

    def take_expired(self) -> list[tuple[str, str]]:
        """Operation holds released at their timeout since the last call."""
        with self._lock:
            expired, self._expired = self._expired, []
        return expired

    def hold(self, name: str, reason: str, ttl_s: float = DEFAULT_TTL_S) -> None:
        owner = self.owner(name)
        with self._lock:
            wanted = self._wanted.get(owner)
            if wanted is None or wanted.reason != reason or wanted.ttl_s != ttl_s:
                self._wanted[owner] = _Wanted(reason=reason, ttl_s=ttl_s)
            if owner in self._releases:
                self._releases.remove(owner)

    def release(self, name: str) -> bool:
        owner = self.owner(name)
        with self._lock:
            held = self._wanted.pop(owner, None) is not None
            if held and owner not in self._releases:
                self._releases.append(owner)
            return held

    def wanted(self) -> dict[str, str]:
        with self._lock:
            return {owner: wanted.reason for owner, wanted in self._wanted.items()}

    def note_status(self, status: AuthorityStatus) -> None:
        """A status of the authority: a wanted hold it lacks is sent again at once."""
        with self._lock:
            self._authority = status
            for owner, wanted in self._wanted.items():
                # Sent before this status was published (about 1 s ago at most)
                # and still missing: the authority lost it (it restarted).
                if (wanted.sent_at is not None and status.received_at - wanted.sent_at > 1.5
                        and status.hold(owner) is None):
                    wanted.sent_at = None

    def authority(self) -> AuthorityStatus | None:
        with self._lock:
            return self._authority

    def due(self, now: float | None = None) -> list[tuple[int, str, str, float]]:
        """The requests to send now: (op, owner, reason, ttl_s); marked as sent."""
        now = self._clock() if now is None else now
        requests: list[tuple[int, str, str, float]] = []
        with self._lock:
            for owner, wanted in list(self._wanted.items()):
                if wanted.deadline is not None and now >= wanted.deadline:
                    # The operation outlived its timeout: its hold ends (D7).
                    del self._wanted[owner]
                    self._expired.append((owner, wanted.reason))
                    if owner not in self._releases:
                        self._releases.append(owner)
            for owner in self._releases:
                requests.append((OP_RELEASE, owner, "", 0.0))
            self._releases = []
            for owner, wanted in self._wanted.items():
                if wanted.sent_at is None or now - wanted.sent_at >= self._refresh:
                    wanted.sent_at = now
                    requests.append((OP_HOLD, owner, wanted.reason, wanted.ttl_s))
        return requests

    def unsent(self, requests: list[tuple[int, str, str, float]]) -> None:
        """These could not be sent (no authority): send them again at the next chance."""
        with self._lock:
            for op, owner, _reason, _ttl in requests:
                if op == OP_RELEASE:
                    if owner not in self._releases and owner not in self._wanted:
                        self._releases.append(owner)
                elif owner in self._wanted:
                    self._wanted[owner].sent_at = None


class ArmingHolds:
    """The daemon's holds at the arming authority, over ROS on its own thread."""

    def __init__(
        self,
        *,
        prefix: str = OWNER_PREFIX,
        node_name: str = "arming_holds",
        refresh_s: float = REFRESH_S,
        poll_s: float = POLL_S,
        clock: Callable[[], float] = time.monotonic,
        hold_service: str = HOLD_SERVICE,
        status_topic: str = STATUS_TOPIC,
    ):
        self.book = HoldBook(prefix=prefix, refresh_s=refresh_s, clock=clock)
        self._clock = clock
        self._poll = poll_s
        self._node_name = node_name
        self._hold_service = hold_service
        self._status_topic = status_topic
        self._node: Any = None
        self._executor: Any = None
        self._client: Any = None
        self._request_type: Any = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._pending: list[tuple[Any, float, tuple[int, str, str, float]]] = []
        self._error: str | None = None
        self._last_refusal: str | None = None
        # Since when wanted holds could not be sent (None: they could), for the WARN.
        self._unsent_since: float | None = None
        # Per owner the last refusal or call failure logged (each once, and
        # the acceptance after one once).
        self._reported_refusal: dict[str, str] = {}

    # -- the wanted holds ----------------------------------------------------------

    def owner(self, name: str) -> str:
        return self.book.owner(name)

    def hold(self, name: str, reason: str, ttl_s: float = DEFAULT_TTL_S) -> None:
        """Hold arming for ``name`` with ``reason`` (sent at once, refreshed until released)."""
        self.book.hold(name, reason, ttl_s)
        self._wake.set()

    def release(self, name: str) -> None:
        if self.book.release(name):
            self._wake.set()

    def acquire(self, name: str, reason: str, timeout_s: float) -> str:
        """An operation hold (own owner, ends at ``timeout_s``); returns its owner."""
        owner = self.book.acquire(name, reason, timeout_s=timeout_s)
        self._wake.set()
        return owner

    def release_owner(self, owner: str) -> None:
        if self.book.release_owner(owner):
            self._wake.set()

    @contextmanager
    def holding(self, name: str, reason: str, timeout_s: float) -> Iterator[str]:
        """Hold arming while the block runs (an operation hold; never waits)."""
        owner = self.acquire(name, reason, timeout_s)
        try:
            yield owner
        finally:
            self.release_owner(owner)

    def unreachable(self) -> str | None:
        """None while holds reach the authority, else why not (for the operation's reply)."""
        if not self.running():
            return f"the daemon's arming hold client is not running ({self._error or 'not started'})"
        authority = self.authority()
        if authority is None:
            return "III's arming authority has not reported since the system daemon started"
        age = self._clock() - authority.received_at
        if age > STATUS_STALE_S:
            return f"III's arming authority has not reported for {age:.0f} s"
        client = self._client
        if client is not None and not client.service_is_ready():
            return "III's arming authority's hold service is not available"
        return None

    def authority(self) -> AuthorityStatus | None:
        """The authority's last status (None: none received while this daemon runs)."""
        return self.book.authority()

    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def status(self) -> dict:
        """The daemon status reply's ``arming`` object."""
        now = self._clock()
        authority = self.authority()
        unreachable = self.unreachable()
        result: dict[str, Any] = {
            "client_running": self.running(),
            "client_error": self._error,
            "daemon_holds": self.book.wanted(),
            "last_refusal": self._last_refusal,
            "reachable": unreachable is None,
            "unreachable": unreachable,
        }
        if authority is None:
            result["authority"] = None
            result["detail"] = "no status from III's arming authority (it runs while III is booted)"
        else:
            result["authority"] = authority.as_dict(now)
            age = now - authority.received_at
            if age > STATUS_STALE_S:
                result["detail"] = f"III's arming authority has not reported for {age:.0f} s"
            elif authority.px4_registered:
                result["detail"] = "registered with PX4"
            else:
                result["detail"] = f"not registered with PX4: {authority.px4_detail}"
        return result

    # -- lifecycle ---------------------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        try:
            self._create_node()
        except Exception as exc:  # no rclpy, no interfaces, no context
            self._error = f"arming holds unavailable: {exc}"
            LOGGER.warning("%s; the daemon holds no arming", self._error)
            self._destroy_node()
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="arming-holds", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout)
        self._thread = None
        self._destroy_node()

    def _create_node(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from iii_drone_interfaces.msg import ArmingAuthorityStatus
        from iii_drone_interfaces.srv import SetArmingHold

        if not rclpy.ok():
            rclpy.init(args=["--ros-args", "--disable-external-lib-logs"])
        node = rclpy.create_node(self._node_name, namespace="/supervision")
        self._node = node
        self._request_type = SetArmingHold.Request
        self._client = node.create_client(SetArmingHold, self._hold_service)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            ArmingAuthorityStatus,
            self._status_topic,
            lambda msg: self.book.note_status(AuthorityStatus.from_message(msg, self._clock())),
            qos,
        )
        executor = SingleThreadedExecutor(context=node.context)
        executor.add_node(node)
        self._executor = executor

    def _destroy_node(self) -> None:
        executor, node = self._executor, self._node
        self._executor = None
        self._node = None
        self._client = None
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=0.5)
            except Exception:  # silent: teardown, the context may be gone
                pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # silent: teardown, the context may be gone
                pass

    # -- the thread ---------------------------------------------------------------------

    def _send(self) -> None:
        client = self._client
        if client is None:
            return
        requests = self.book.due()
        for owner, reason in self.book.take_expired():
            LOGGER.warning("the hold %s (%s) ended at its operation's timeout while the operation still ran; "
                           "arming is no longer held for it", owner, reason)
        if not requests:
            return
        if not client.service_is_ready():
            self.book.unsent(requests)
            held = sorted({request[1] for request in requests if request[0] == OP_HOLD})
            if held and self._unsent_since is None:
                self._unsent_since = self._clock()
                self._report_unreachable(held)
            return
        if self._unsent_since is not None:
            LOGGER.info("III's arming authority is reachable again after %.0f s: sending %d request(s)",
                        self._clock() - self._unsent_since, len(requests))
            self._unsent_since = None
        for request_tuple in requests:
            op, owner, reason, ttl_s = request_tuple
            request = self._request_type()
            request.op = op
            request.owner = owner
            request.reason = reason
            request.ttl_s = float(ttl_s)
            self._pending.append((client.call_async(request), self._clock(), request_tuple))

    def _report_unreachable(self, held: list[str]) -> None:
        """Once while wanted holds cannot be sent: PX4 does not deny arming for them.

        A lifecycle command's own hold is expected to wait (the authority is a
        boot entity: it is not up yet during a boot, gone during a shutdown):
        INFO. Any other unsent hold: WARNING.
        """
        lifecycle = self.book.owner("lifecycle")
        expected = all(owner == lifecycle or owner.startswith(lifecycle + "/") for owner in held)
        LOGGER.log(
            logging.INFO if expected else logging.WARNING,
            "III's arming authority is unreachable (its hold service %s is not available): %d wanted hold(s) "
            "not sent, arming is NOT held for %s; PX4 does not deny arming for them; sent once it is back",
            self._hold_service,
            len(held),
            ", ".join(held),
        )

    def _report_outcome(self, owner: str, failure: str | None) -> None:
        """A refusal or failed call once per (owner, text); the acceptance after one once."""
        previous = self._reported_refusal.get(owner)
        if failure is None:
            if previous is not None:
                del self._reported_refusal[owner]
                LOGGER.info("the arming authority accepted %s again", owner)
            return
        if previous == failure:
            return
        self._reported_refusal[owner] = failure
        LOGGER.warning("arming hold %s %s", owner, failure)

    def _collect(self) -> None:
        now = self._clock()
        still: list[tuple[Any, float, tuple[int, str, str, float]]] = []
        for future, sent_at, request_tuple in self._pending:
            if future.done():
                try:
                    response = future.result()
                except Exception as exc:
                    response = None
                    self._last_refusal = f"{request_tuple[1]}: {exc}"
                    self._report_outcome(request_tuple[1], f"call failed: {exc}")
                if response is not None and not response.accepted:
                    self._last_refusal = f"{request_tuple[1]}: {response.message}"
                    self._report_outcome(request_tuple[1], f"refused: {response.message}")
                elif response is not None:
                    self._report_outcome(request_tuple[1], None)
            elif now - sent_at > REQUEST_TIMEOUT_S:
                # Lost (the authority went away): sent again at the next chance.
                self.book.unsent([request_tuple])
            else:
                still.append((future, sent_at, request_tuple))
        self._pending = still

    def _run(self) -> None:
        while not self._stop.is_set():
            executor = self._executor
            if executor is None:
                return
            try:
                self._send()
                executor.spin_once(timeout_sec=0.0)
                for _ in range(4):
                    executor.spin_once(timeout_sec=0.0)
                self._collect()
            except Exception as exc:  # the context shut down under us
                self._error = f"arming holds stopped: {exc}"
                if not self._stop.is_set():
                    LOGGER.warning("%s; the daemon holds no arming until it restarts", self._error)
                return
            self._wake.wait(self._poll)
            self._wake.clear()
