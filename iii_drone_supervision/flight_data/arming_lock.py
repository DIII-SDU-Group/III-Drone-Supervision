"""Keep PX4 from arming while a PX4 log downloads (docs/flight-data.md).

MAVSDK cannot stop a PX4 log download once started (``px4_logs``), so a
download must never overlap a flight. The daemon holds arming at III's
arming authority (``arming_holds``; the authority runs from ``iii system
boot`` on, so a download needs a booted III, not a started stack) with the
hold ``system_daemon/px4_log_download`` ("PX4 log download running"):

- ``ready()``: the authority reports (its status arrived within
  ``held_timeout_s``) and is registered with PX4. Otherwise a download
  request is refused at once with the reason;
- ``engage()`` places the hold and waits until the authority's status shows
  it reported to PX4 (PX4 asked the authority's arming check after the hold
  was placed and was told to deny arming) while registered: only then has
  PX4 been told to deny arming. Without that confirmation within
  ``ack_timeout_s`` the hold is released and nothing is downloaded;
- ``held()`` says whether that still holds; the downloader checks it before
  every log, and the daemon keeps refreshing the hold meanwhile (a dead
  daemon's hold expires after its ttl, so it never keeps the aircraft on the
  ground);
- ``release()`` withdraws the hold and, unless ``wait=False``, waits until
  PX4 asked the authority again after the release (PX4 keeps the last answer
  until it asks again, every 3 s), so arming is not refused right after a
  download because of it. Other owners' holds may still deny arming.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable

HOLD_NAME = "px4_log_download"
HOLD_REASON = "PX4 log download running"
# PX4 asks its external arming checks every 3 s.
ACK_TIMEOUT_SECONDS = 10.0
# The authority publishes its status about once a second.
HELD_TIMEOUT_SECONDS = 5.0
RELEASE_TIMEOUT_SECONDS = 5.0

NOT_CONFIRMED = (
    "III's arming authority did not confirm within {timeout:.0f} s that PX4 denies arming for the download "
    "({detail}); without that nothing keeps the aircraft from arming during a download, which MAVSDK cannot "
    "stop, so no PX4 log was downloaded"
)
AUTHORITY_SILENT = (
    "III's arming authority has not reported {since}: it runs while III is booted ('iii system boot'). PX4 "
    "logs are downloaded only while it has PX4 deny arming (MAVSDK cannot stop a download once started), so "
    "nothing was downloaded; boot III ('iii system boot') and pull again"
)
NOT_REGISTERED = (
    "III's arming authority is not registered with PX4 ({detail}), so PX4 would not deny arming during a "
    "download, which MAVSDK cannot stop; nothing was downloaded. Check that PX4 is up and micro_ros_agent is "
    "ready ('iii system status') and pull again"
)
CLIENT_NOT_RUNNING = (
    "the system daemon's arming hold client is not running ({detail}), so III's arming authority cannot be "
    "asked to deny arming; no PX4 log was downloaded"
)


class DownloadArmingLock:
    """The PX4 log download's hold at the arming authority.

    ``holds()`` returns the daemon's ``ArmingHolds`` (``hold``, ``release``,
    ``owner``, ``authority``, ``running``) or None.
    """

    def __init__(
        self,
        holds: Callable[[], Any],
        *,
        monotonic: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        ack_timeout_s: float = ACK_TIMEOUT_SECONDS,
        held_timeout_s: float = HELD_TIMEOUT_SECONDS,
        release_timeout_s: float = RELEASE_TIMEOUT_SECONDS,
        poll_s: float = 0.1,
    ):
        self._holds = holds
        self._monotonic = monotonic
        self._sleep = sleep
        self._ack_timeout = ack_timeout_s
        self._held_timeout = held_timeout_s
        self._release_timeout = release_timeout_s
        self._poll = poll_s
        self._lock = threading.Lock()
        self._engaged = False
        self._detail = "released"

    def _client(self) -> tuple[Any, str | None]:
        holds = self._holds()
        if holds is None:
            return None, CLIENT_NOT_RUNNING.format(detail="flight data has no arming hold client")
        running = getattr(holds, "running", lambda: True)()
        if not running:
            return None, CLIENT_NOT_RUNNING.format(detail=getattr(holds, "_error", None) or "not started")
        return holds, None

    def _fresh_authority(self, holds: Any) -> tuple[Any, str | None]:
        authority = holds.authority()
        if authority is None:
            return None, AUTHORITY_SILENT.format(since="since the system daemon started")
        age = self._monotonic() - authority.received_at
        if age > self._held_timeout:
            return None, AUTHORITY_SILENT.format(since=f"for {age:.0f} s")
        return authority, None

    def ready(self) -> str | None:
        """None while the authority reports and is registered with PX4, else why no download may start."""
        holds, refusal = self._client()
        if refusal:
            return refusal
        authority, refusal = self._fresh_authority(holds)
        if refusal:
            return refusal
        if not authority.px4_registered:
            return NOT_REGISTERED.format(detail=authority.px4_detail or "no detail")
        return None

    def _confirmed(self, holds: Any, since: float | None = None) -> str | None:
        """None while the authority's status shows the hold reported to PX4 while registered."""
        authority, refusal = self._fresh_authority(holds)
        if refusal:
            return refusal
        if since is not None and authority.received_at < since:
            return "no status of the arming authority since the hold was placed"
        if not authority.px4_registered:
            return f"the arming authority is not registered with PX4 ({authority.px4_detail})"
        entry = authority.hold(holds.owner(HOLD_NAME))
        if entry is None:
            return "the arming authority does not list the hold"
        if not entry.reported_to_px4:
            return "PX4 has not asked the arming authority since the hold was placed"
        return None

    def engage(self) -> str | None:
        """Hold PX4 from arming; None once confirmed, else why not (the hold is released)."""
        holds, refusal = self._client()
        if refusal:
            self._detail = "the arming hold client is not running"
            return refusal
        refusal = self.ready()
        if refusal:
            self._detail = "the arming authority is not ready"
            return refusal
        since = self._monotonic()
        with self._lock:
            self._engaged = True
        holds.hold(HOLD_NAME, HOLD_REASON)
        deadline = since + self._ack_timeout
        why = "no confirmation"
        while self._monotonic() < deadline:
            why = self._confirmed(holds, since)
            if why is None:
                self._detail = "III's arming authority has PX4 deny arming"
                return None
            self._sleep(self._poll)
        self.release(wait=False)
        self._detail = "not confirmed by III's arming authority"
        return NOT_CONFIRMED.format(timeout=self._ack_timeout, detail=why)

    def held(self) -> str | None:
        """None while the authority keeps confirming the hold, else why not."""
        with self._lock:
            engaged = self._engaged
        if not engaged:
            return "the hold is not placed"
        holds, refusal = self._client()
        if refusal:
            return "the daemon's arming hold client stopped"
        return self._confirmed(holds)

    def release(self, *, wait: bool = True) -> None:
        """Withdraw the hold; with ``wait``, until PX4 asked the authority again.

        Waits only while PX4 was told to deny arming for this hold, and at
        most ``release_timeout_s``.
        """
        with self._lock:
            engaged = self._engaged
            self._engaged = False
        self._detail = "released"
        holds = self._holds()
        if holds is None:
            return
        reported = engaged and self._confirmed(holds) is None
        authority = holds.authority()
        holds.release(HOLD_NAME)
        if not wait or not reported or authority is None:
            return
        since = self._monotonic()
        requests = authority.px4_requests
        deadline = since + self._release_timeout
        owner = holds.owner(HOLD_NAME)
        while self._monotonic() < deadline:
            current = holds.authority()
            if (current is not None and current.received_at >= since and current.hold(owner) is None
                    and current.px4_requests > requests):
                return
            self._sleep(self._poll)
        self._detail = (
            f"released; III's arming authority did not confirm within {self._release_timeout:.0f} s that PX4 "
            "asked again (PX4 may deny arming until it does)"
        )

    def status(self) -> dict:
        holds = self._holds()
        with self._lock:
            engaged = self._engaged
        authority = holds.authority() if holds is not None else None
        acknowledged = bool(engaged and holds is not None and self._confirmed(holds) is None)
        return {
            "engaged": engaged,
            "acknowledged": acknowledged,
            "ack_age_seconds": (
                round(self._monotonic() - authority.received_at, 1) if authority is not None else None
            ),
            "detail": self._detail,
        }
