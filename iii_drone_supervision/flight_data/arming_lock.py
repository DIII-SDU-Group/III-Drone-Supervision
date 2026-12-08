"""Keep PX4 from arming while a PX4 log downloads (docs/flight-data.md).

MAVSDK cannot stop a PX4 log download once started (``px4_logs``), so a
download must never overlap a flight. The mission executor registers a
generic PX4 arming check (``Px4LogDownloadArmingCheck`` in III-Drone-Mission)
that refuses arming in every mode while the system daemon holds the lock:

- the daemon publishes the lock token on
  ``/supervision/flight_data/px4_log_download`` (``std_msgs/UInt32``,
  reliable, volatile, about every 0.5 s; 0: no download). The arming check
  treats a lock not refreshed for 3 s as released, so a dead daemon never
  keeps the aircraft on the ground;
- each time PX4 asks for its arming checks (every 3 s) the arming check
  replies and publishes on ``/mission/px4_log_download_arming_check`` the
  token it refused arming for (0: it did not refuse).

``engage()`` publishes a new token and waits until the arming check confirms
it: only then has PX4 been told to refuse arming. ``release()`` likewise waits
until the arming check has answered PX4 without refusing (PX4 keeps the last
answer until it asks again), so arming works as soon as a download ends. Without that confirmation
(III's nodes not running, the arming check not registered with PX4) no
download starts and the refusal says why. ``held()`` says whether the
confirmations keep coming; the downloader checks it before every log.

``ready()`` says whether the arming check answers PX4 at all: it answers
every time PX4 asks (every 3 s, 0 while it does not refuse), so no answer for
``held_timeout_s`` means III's mission executor is not running (III not
booted and started: the system daemon runs without III, but nothing would
keep PX4 from arming). A download request is then refused at once with that
reason instead of waiting ``ack_timeout_s`` for a confirmation that cannot
come.
"""

from __future__ import annotations

import random
import threading
import time
from typing import Any, Callable

LOCK_TOPIC = "/supervision/flight_data/px4_log_download"
ACK_TOPIC = "/mission/px4_log_download_arming_check"
# PX4 asks its external arming checks every 3 s.
ACK_TIMEOUT_SECONDS = 10.0
HELD_TIMEOUT_SECONDS = 10.0
# The lock token is republished about every 0.5 s and PX4 asks every 3 s.
RELEASE_TIMEOUT_SECONDS = 5.0
REFUSAL_TEXT = "PX4 log download in progress"

NOT_CONFIRMED = (
    "III's PX4 arming check did not confirm within {timeout:.0f} s that it refuses arming "
    "(it runs in the mission executor: is III started? 'iii system start'); without it nothing "
    "keeps the aircraft from arming during a download, which MAVSDK cannot stop, so no PX4 log "
    "was downloaded"
)

ARMING_CHECK_SILENT = (
    "III's PX4 arming check has not answered PX4 {since}: it runs in III's mission executor, which runs "
    "only while III is booted and started. PX4 logs are downloaded only while that check refuses arming "
    "(MAVSDK cannot stop a download once started), so nothing was downloaded; boot and start III "
    "('iii system boot', then 'iii system start') and pull again"
)
ROS_NODE_NOT_RUNNING = (
    "the system daemon's ROS node is not running, so III's PX4 arming check cannot be told to refuse "
    "arming; no PX4 log was downloaded"
)


class DownloadArmingLock:
    """The daemon's end of the arming lock, over ``RosInputs``.

    ``inputs()`` returns the running ``RosInputs`` (``set_download_lock(token)``,
    ``arming_check_ack() -> (token, monotonic time) | None``) or None.
    """

    def __init__(
        self,
        inputs: Callable[[], Any],
        *,
        monotonic: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        ack_timeout_s: float = ACK_TIMEOUT_SECONDS,
        held_timeout_s: float = HELD_TIMEOUT_SECONDS,
        release_timeout_s: float = RELEASE_TIMEOUT_SECONDS,
        poll_s: float = 0.1,
    ):
        self._inputs = inputs
        self._monotonic = monotonic
        self._sleep = sleep
        self._ack_timeout = ack_timeout_s
        self._held_timeout = held_timeout_s
        self._release_timeout = release_timeout_s
        self._poll = poll_s
        self._lock = threading.Lock()
        # A random start: a restarted daemon's tokens differ from its predecessor's.
        self._next = random.randint(1, 1 << 30)
        self._token = 0
        self._detail = "released"

    def _ros(self) -> Any:
        inputs = self._inputs()
        if inputs is None or not hasattr(inputs, "set_download_lock"):
            return None
        return inputs

    def engage(self) -> str | None:
        """Hold PX4 from arming; None once confirmed, else why not (the lock is released)."""
        inputs = self._ros()
        if inputs is None:
            self._detail = "the daemon's ROS node is not running"
            return ROS_NODE_NOT_RUNNING
        with self._lock:
            self._next = self._next % 0xFFFFFFFE + 1
            token = self._next
            self._token = token
        since = self._monotonic()
        inputs.set_download_lock(token)
        deadline = since + self._ack_timeout
        while self._monotonic() < deadline:
            ack = inputs.arming_check_ack()
            if ack and ack[0] == token and ack[1] >= since:
                self._detail = "III's PX4 arming check refuses arming"
                return None
            self._sleep(self._poll)
        self.release(wait=False)
        self._detail = "not confirmed by III's PX4 arming check"
        return NOT_CONFIRMED.format(timeout=self._ack_timeout)

    def ready(self) -> str | None:
        """None while III's PX4 arming check answers PX4, else why no download can be locked."""
        inputs = self._ros()
        if inputs is None:
            return ROS_NODE_NOT_RUNNING
        ack = inputs.arming_check_ack()
        if not ack:
            return ARMING_CHECK_SILENT.format(since="since the system daemon started")
        age = self._monotonic() - ack[1]
        if age > self._held_timeout:
            return ARMING_CHECK_SILENT.format(since=f"for {age:.0f} s")
        return None

    def held(self) -> str | None:
        """None while the arming check keeps confirming the lock, else why not."""
        inputs = self._ros()
        with self._lock:
            token = self._token
        if not token:
            return "the lock is not engaged"
        if inputs is None:
            return "the daemon's ROS node stopped"
        ack = inputs.arming_check_ack()
        if not ack or ack[0] != token:
            return "III's PX4 arming check no longer refuses arming"
        age = self._monotonic() - ack[1]
        if age > self._held_timeout:
            return f"no confirmation from III's PX4 arming check for {age:.0f} s"
        return None

    def release(self, *, wait: bool = True) -> None:
        """Let PX4 arm again; with ``wait``, until the arming check has told PX4 so.

        PX4 keeps the arming check's last answer until it asks again (every
        3 s): without waiting, an arming right after the release would still
        be refused. Waits only while the arming check refused for this lock,
        and at most ``release_timeout_s``.
        """
        with self._lock:
            token = self._token
            self._token = 0
        self._detail = "released"
        inputs = self._ros()
        if inputs is None:
            return
        since = self._monotonic()
        inputs.set_download_lock(0)
        if not wait or not token:
            return
        ack = inputs.arming_check_ack()
        if not ack or ack[0] != token:
            return  # the arming check was not refusing for this lock
        deadline = since + self._release_timeout
        while self._monotonic() < deadline:
            ack = inputs.arming_check_ack()
            if ack and ack[0] == 0 and ack[1] >= since:
                return
            self._sleep(self._poll)
        self._detail = (
            f"released; III's PX4 arming check did not confirm it within {self._release_timeout:.0f} s "
            "(PX4 may refuse arming until it asks again)"
        )

    def status(self) -> dict:
        inputs = self._ros()
        with self._lock:
            token = self._token
        ack = inputs.arming_check_ack() if inputs is not None else None
        acknowledged = bool(token and ack and ack[0] == token)
        return {
            "engaged": bool(token),
            "acknowledged": acknowledged,
            "ack_age_seconds": round(self._monotonic() - ack[1], 1) if ack else None,
            "detail": self._detail,
        }
