"""How a MAVSDK client follows the PX4 link's streams (docs/flight-data.md "The PX4 link").

``mavsdk_server`` (``iii-px4-link.service``) delivers every stream sample
through one user callback queue shared by all its clients. Two rules keep
that queue short, and this module holds the checks that tell from a flight
record which client and which stream fell behind.

**No ``core.connection_state()``.** mavsdk_server (MAVSDK 3.17) never drops a
connection-state subscription: its handler never unsubscribes, not even after
the client is gone, and keeps one gRPC thread blocked for the server's
lifetime. At every PX4 discovery and every heartbeat timeout, and at every new
connection-state subscription, it queues one callback per subscription it
ever had. Each client start (and, before 2026-12-12, every Runtime API
connection attempt while PX4 was away) added one for good: a long-lived link
queued hundreds to thousands at once, the queue overflowed (100) and dropped
whatever else was queued, telemetry samples and command results alike. The
clients take PX4's liveness from the autopilot heartbeat instead:
``telemetry.armed()`` streams once per HEARTBEAT of component 1, and the
server drops that subscription at its first write after the client is gone.
``HEARTBEAT_TIMEOUT_S`` is mavsdk_server's own heartbeat timeout.

**What the record says** (``StreamMonitor``, one per client):

- a stream that was silent for ``HELD_BACK_GAP_S`` (but less than the
  heartbeat timeout: a longer silence is a link loss, reported below) and
  then delivered ``HELD_BACK_BURST`` samples within ``HELD_BACK_WINDOW_S``: the samples were
  held back between PX4 and this client (mavsdk_server's callback queue, or
  the host's CPU), one WARN line naming the client, the stream, the gap and
  the burst;
- the client's own asyncio loop blocked for ``LOOP_BLOCKED_S`` or longer
  (``probe_loop``): the client did not read its streams meanwhile (a blocking
  call on the loop), one WARN line naming the client and the time;
- the heartbeat stopping and returning (``heartbeat_lost`` /
  ``heartbeat_back``): WARN and INFO;
- ``snapshot()``: per stream the samples, the longest gap and the held-back
  bursts, and the loop's longest block, for a status report.

WARN lines repeat for the same subject at most every ``WARN_INTERVAL_S`` (the
suppressed count is carried on the next one). The cost per sample is a few
arithmetic operations; the loop probe wakes twice a second.
"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

HEARTBEAT_TIMEOUT_S = 3.0
HEARTBEAT_STREAM = "armed"
HELD_BACK_GAP_S = 2.0
HELD_BACK_BURST = 3
HELD_BACK_WINDOW_S = 0.25
LOOP_PROBE_PERIOD_S = 0.5
LOOP_BLOCKED_S = 1.0
WARN_INTERVAL_S = 30.0


@dataclass
class _Stream:
    samples: int = 0
    last: float | None = None
    max_gap_s: float = 0.0
    held_back: int = 0
    # The window after a long gap: its start, its sample count and the gap.
    window_start: float | None = None
    window_samples: int = 0
    window_gap_s: float = 0.0


class StreamMonitor:
    """Sample timing of one MAVSDK client's streams and its event loop."""

    def __init__(
        self,
        client: str,
        logger: logging.Logger,
        *,
        heartbeat_timeout_s: float = HEARTBEAT_TIMEOUT_S,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self.client = client
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self._logger = logger
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._streams: dict[str, _Stream] = {}
        self._loop_blocked_max_s = 0.0
        self._loop_blocked = 0
        self._warned: dict[str, tuple[float, int]] = {}
        self._heartbeat_lost_at: float | None = None

    # -- samples ---------------------------------------------------------------

    def sample(self, stream: str) -> None:
        """Note one sample of ``stream`` (call it first thing in the stream's loop)."""
        now = self._monotonic()
        report = None
        with self._lock:
            state = self._streams.setdefault(stream, _Stream())
            state.samples += 1
            if state.last is not None:
                gap = now - state.last
                state.max_gap_s = max(state.max_gap_s, gap)
                if HELD_BACK_GAP_S <= gap < self.heartbeat_timeout_s:
                    state.window_start, state.window_samples, state.window_gap_s = now, 1, gap
                elif gap >= self.heartbeat_timeout_s:
                    # A link loss (the loss and return lines report it): the
                    # server hands over a few samples at once when it
                    # rediscovers PX4, which is no held-back burst.
                    state.window_start = None
                elif state.window_start is not None and now - state.window_start <= HELD_BACK_WINDOW_S:
                    state.window_samples += 1
                    if state.window_samples == HELD_BACK_BURST:
                        state.held_back += 1
                        report = (state.window_gap_s, now - state.window_start)
                else:
                    state.window_start = None
            state.last = now
        if report is not None:
            gap_s, spread_s = report
            self._warn(
                f"held:{stream}",
                "PX4 link client %s: stream %s delivered %d samples within %.2f s after %.1f s "
                "without one: they were held back between PX4 and this client (mavsdk_server's "
                "callback queue, the host's CPU, or this client's own loop when its loop "
                "warning comes with it; see the PX4 link journal)",
                self.client, stream, HELD_BACK_BURST, spread_s, gap_s,
            )

    def last_sample(self, stream: str = HEARTBEAT_STREAM) -> float | None:
        with self._lock:
            state = self._streams.get(stream)
            return None if state is None else state.last

    def heartbeat_age(self) -> float | None:
        """Seconds since PX4's last heartbeat reached this client; None before the first."""
        last = self.last_sample(HEARTBEAT_STREAM)
        return None if last is None else self._monotonic() - last

    def heartbeat_fresh(self) -> bool:
        age = self.heartbeat_age()
        return age is not None and age <= self.heartbeat_timeout_s

    # -- liveness edges ----------------------------------------------------------

    def heartbeat_lost(self, consequence: str) -> None:
        """PX4's heartbeat stopped: one WARN line per loss."""
        age = self.heartbeat_age()
        last = self.last_sample(HEARTBEAT_STREAM)
        self._heartbeat_lost_at = last if last is not None else self._monotonic()
        self._logger.warning(
            "PX4 link client %s: no PX4 heartbeat for %.1f s (timeout %.1f s): %s",
            self.client, age if age is not None else float("nan"), self.heartbeat_timeout_s, consequence,
        )

    def heartbeat_back(self) -> None:
        """PX4's heartbeat returned: INFO, with the time it was missing."""
        last_before, self._heartbeat_lost_at = self._heartbeat_lost_at, None
        if last_before is None:
            return
        self._logger.info(
            "PX4 link client %s: PX4 heartbeat back after %.1f s without one",
            self.client, self._monotonic() - last_before,
        )

    # -- the client's event loop -------------------------------------------------------

    def loop_lag(self, lateness_s: float) -> None:
        """Note how late the loop probe woke; WARN from ``LOOP_BLOCKED_S``."""
        with self._lock:
            self._loop_blocked_max_s = max(self._loop_blocked_max_s, lateness_s)
            if lateness_s >= LOOP_BLOCKED_S:
                self._loop_blocked += 1
        if lateness_s >= LOOP_BLOCKED_S:
            self._warn(
                "loop",
                "PX4 link client %s: its event loop was blocked for %.1f s (limit %.1f s); its "
                "MAVSDK streams were not read meanwhile and mavsdk_server's callback queue backs up",
                self.client, lateness_s, LOOP_BLOCKED_S,
            )

    async def probe_loop(self, period_s: float = LOOP_PROBE_PERIOD_S) -> None:
        """Run on the client's loop until cancelled: wake every ``period_s``, note the lateness."""
        loop = asyncio.get_running_loop()
        while True:
            expected = loop.time() + period_s
            await asyncio.sleep(period_s)
            self.loop_lag(max(0.0, loop.time() - expected))

    # -- reporting -------------------------------------------------------------------

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            streams = {
                name: {
                    "samples": state.samples,
                    "max_gap_s": round(state.max_gap_s, 2),
                    "held_back": state.held_back,
                }
                for name, state in sorted(self._streams.items())
            }
            return {
                "client": self.client,
                "streams": streams,
                "loop_blocked": self._loop_blocked,
                "loop_blocked_max_s": round(self._loop_blocked_max_s, 2),
            }

    def _warn(self, subject: str, message: str, *args: Any) -> None:
        now = self._monotonic()
        with self._lock:
            last, suppressed = self._warned.get(subject, (None, 0))
            if last is not None and now - last < WARN_INTERVAL_S:
                self._warned[subject] = (last, suppressed + 1)
                return
            self._warned[subject] = (now, 0)
        if suppressed:
            message += " (%d more since the last such line)"
            args = (*args, suppressed)
        self._logger.warning(message, *args)
