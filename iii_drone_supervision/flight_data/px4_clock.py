"""Keep PX4's real-time clock on UTC when PX4 has no GPS time.

Ported from the Runtime API (``iii_drone_runtime.api.px4_clock``) into the
system daemon, which now owns it on the PX4 link (docs/flight-data.md).

PX4 sets its clock from GPS once it has a fix, and only when it is off by
5 s or more (``SET_CLOCK_DRIFT_TIME_S`` in PX4's GPS driver: setting the time
on NuttX briefly pauses interrupts). Without GPS (the OptiTrack lab, a bench)
nothing corrects it: PX4's ``time_persistor`` restores the time saved at the
last power-off, so the clock falls behind by every power-off, and MAVLink
``SYSTEM_TIME`` from a ground station or companion is ignored once that
restored time counts as valid. Log names and dates are then wrong.

The keeper sets PX4's clock from the onboard computer through the PX4 shell
(``date -u -s``), and only when all of these hold:

- PX4 reports no GPS fix: with a fix, GPS owns the clock;
- the onboard computer's clock is synchronized (chrony settled), so it is a
  trustworthy UTC source;
- the aircraft is disarmed;
- PX4 is off by at least PX4's own GPS threshold (5 s), so the two sources
  never trade small corrections.

Both sources are UTC. PX4 has no time zone: its clock, log names
(``SDLOG_UTC_OFFSET`` 0) and ULog timestamps are UTC, like the onboard
computer's clock and the flight data.

It checks 5 s after the link connects and then every 30 s, on the
``real`` and ``opti_track`` profiles only. A check that cannot read PX4's
time (right after a reboot PX4's shell may not answer yet) is tried again
after ``CHECK_RETRY_SECONDS`` (4 tries over about 15 s) while disarmed, then
the 30 s rhythm resumes; one log line per failed try and one when a retry
succeeds. After a flight controller reboot
(the link connects again) it checks at once (``iii px4 reboot`` calls
``check_now``) and a setting from before the reboot does not hold back a new
one. Each check runs through
``Px4Link.run``, which holds the lock the PX4 log downloader holds for each
listing and download, so their MAVLink traffic never interleaves. PX4's time
is read with ``date -u`` in the same shell (PX4 does not stream
``SYSTEM_TIME`` on the Pi's Normal-mode link); the GPS fix comes from the
link's ``GPS_RAW_INT`` follower. It never touches PX4's monotonic timestamps
or the uXRCE-DDS time synchronization.
"""

from __future__ import annotations

import asyncio
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import re
import subprocess
import threading
import time
from typing import Any, Callable

from ..log_setup import get_logger

LOGGER = get_logger("iii.flight_data.px4_clock")

# PX4's GPS driver threshold (SET_CLOCK_DRIFT_TIME_S).
DRIFT_THRESHOLD_SECONDS = 5.0
CHECK_INTERVAL_SECONDS = 30.0
# The first check after connecting, so a clock restored at boot is fixed soon.
FIRST_CHECK_SECONDS = 5.0
# A PX4 time reading older than this is not used.
SAMPLE_MAX_AGE_SECONDS = 2 * CHECK_INTERVAL_SECONDS
SHELL_REPLY_TIMEOUT_SECONDS = 3.0
# Give the shell output subscription time to reach mavsdk_server before
# sending, so the reply is not missed.
SHELL_SUBSCRIBE_SECONDS = 0.3
# One check (read, maybe set and read back) once it holds the link.
CHECK_TIMEOUT_SECONDS = 15.0
# After setting the clock, wait this long before setting it again, so a
# setting PX4 ignored cannot repeat every check.
RETRY_AFTER_SET_SECONDS = 60.0
# A check that could not read PX4's time is tried again after these delays
# (while disarmed) before the regular interval resumes.
CHECK_RETRY_SECONDS = (2.0, 5.0, 8.0)
# GPS_RAW_INT fix types that carry UTC time.
GPS_TIME_FIX_TYPES = {"FIX_2D", "FIX_3D", "FIX_DGPS", "RTK_FLOAT", "RTK_FIXED"}
DEFAULT_ENABLED_PROFILES = ("real", "opti_track")

_MONTHS = ("Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec")
# NuttX date output, e.g. "Tue, Dec 01 10:59:30 2026".
_DATE_LINE = re.compile(
    r"\b(Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec) +(\d{1,2}) +"
    r"(\d{2}):(\d{2}):(\d{2}) +(\d{4})\b"
)


# -- the onboard computer's clock (chrony) ---------------------------------------

# chrony slews up to 83 ms/s, so a residual offset below this is removed within
# about a second without a step.
CHRONY_MAX_OFFSET_SECONDS = 0.1
CHRONY_CACHE_SECONDS = 5.0
CHRONYC_TIMEOUT_SECONDS = 2.0


@dataclass(frozen=True)
class ClockSyncState:
    applicable: bool
    settled: bool
    detail: str
    leap_status: str | None = None
    system_offset_seconds: float | None = None
    reference: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def run_chronyc_tracking() -> str:
    return subprocess.run(
        ["chronyc", "-c", "tracking"],
        check=True,
        capture_output=True,
        text=True,
        timeout=CHRONYC_TIMEOUT_SECONDS,
    ).stdout


def parse_chronyc_tracking(
    output: str, *, max_offset_seconds: float = CHRONY_MAX_OFFSET_SECONDS
) -> ClockSyncState:
    """Judge ``chronyc -c tracking`` CSV output."""
    fields = output.strip().split(",")
    if len(fields) < 14:
        return ClockSyncState(True, False, "unrecognized chronyc tracking output")
    reference = fields[1] or fields[0]
    leap_status = fields[13]
    try:
        offset = float(fields[4])
    except ValueError:  # silent: not a valid value; the fallback stands in
        return ClockSyncState(
            True, False, "unrecognized chronyc system time offset",
            leap_status=leap_status, reference=reference,
        )
    if leap_status != "Normal":
        detail = f"chrony is not synchronized ({leap_status})"
        settled = False
    elif abs(offset) > max_offset_seconds:
        detail = f"clock is {offset:+.3f} s from {reference}; waiting for chrony to settle"
        settled = False
    else:
        detail = f"synchronized to {reference}, offset {offset:+.6f} s"
        settled = True
    return ClockSyncState(True, settled, detail, leap_status, offset, reference)


class ChronyClockMonitor:
    """Cached chrony settledness of the onboard computer."""

    def __init__(
        self,
        *,
        tracking: Callable[[], str] = run_chronyc_tracking,
        cache_seconds: float = CHRONY_CACHE_SECONDS,
        monotonic: Callable[[], float] = time.monotonic,
        missing_chrony_settled: bool = False,
    ):
        self._tracking = tracking
        # Without chrony (a devcontainer) the clock is the host's: trusted.
        self._missing_chrony_settled = missing_chrony_settled
        self._cache_seconds = cache_seconds
        self._monotonic = monotonic
        self._cached: tuple[float, ClockSyncState] | None = None

    def __call__(self) -> ClockSyncState:
        now = self._monotonic()
        if self._cached is not None and now - self._cached[0] < self._cache_seconds:
            return self._cached[1]
        try:
            state = parse_chronyc_tracking(self._tracking())
        except FileNotFoundError as exc:
            if self._missing_chrony_settled:
                state = ClockSyncState(False, True, "chrony is not installed; the system clock is trusted")
            else:
                state = ClockSyncState(True, False, f"chrony tracking unavailable: {exc}")
        except (OSError, subprocess.SubprocessError) as exc:
            state = ClockSyncState(True, False, f"chrony tracking unavailable: {exc}")
        self._cached = (now, state)
        return state


# -- the decision ------------------------------------------------------------------


def parse_date_output(text: str) -> datetime | None:
    """The last UTC time printed by NuttX ``date -u`` in ``text``."""
    matches = list(_DATE_LINE.finditer(text))
    if not matches:
        return None
    month, day, hour, minute, second, year = matches[-1].groups()
    try:
        return datetime(int(year), _MONTHS.index(month) + 1, int(day), int(hour),
                        int(minute), int(second), tzinfo=timezone.utc)
    except ValueError:  # silent: not a valid value; the fallback stands in
        return None


@dataclass(frozen=True)
class ClockDecision:
    set_clock: bool
    reason: str
    offset_seconds: float | None = None


def decide(
    *,
    offset_seconds: float | None,
    gps_fix: str | None,
    host_clock: ClockSyncState,
    armed: bool | None,
    threshold_seconds: float = DRIFT_THRESHOLD_SECONDS,
) -> ClockDecision:
    """Whether to set PX4's clock now; ``offset_seconds`` is PX4 minus UTC."""
    if offset_seconds is None:
        return ClockDecision(False, "PX4's time has not been received")
    if gps_fix in GPS_TIME_FIX_TYPES:
        return ClockDecision(False, f"PX4 follows GPS time ({gps_fix})", offset_seconds)
    if not host_clock.applicable or not host_clock.settled:
        return ClockDecision(
            False, f"the onboard clock is not a UTC source yet: {host_clock.detail}", offset_seconds
        )
    if armed is not False:
        return ClockDecision(False, "the clock is only set while disarmed", offset_seconds)
    if abs(offset_seconds) < threshold_seconds:
        return ClockDecision(False, "PX4's clock is within the threshold", offset_seconds)
    return ClockDecision(True, "PX4's clock is off and has no GPS time", offset_seconds)


def date_command(utc: datetime) -> str:
    """A NuttX ``date`` command that sets ``utc`` (format MMM DD HH:MM:SS YYYY)."""
    utc = utc.astimezone(timezone.utc)
    return (
        f'date -u -s "{_MONTHS[utc.month - 1]} {utc.day:02d} '
        f'{utc:%H:%M:%S} {utc.year}"'
    )


def describe_offset(offset_seconds: float) -> str:
    magnitude = abs(offset_seconds)
    direction = "behind" if offset_seconds < 0 else "ahead"
    if magnitude < 60:
        return f"{magnitude:.1f} s {direction}"
    minutes = int(magnitude // 60)
    if minutes < 60:
        return f"{minutes} min {direction}"
    return f"{minutes // 60} h {minutes % 60} min {direction}"


@dataclass(frozen=True)
class Px4ClockState:
    enabled: bool
    offset_seconds: float | None
    source: str
    detail: str
    gps_fix: str | None = None
    last_set_at: str | None = None
    last_set_offset_seconds: float | None = None
    last_error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


# -- the keeper --------------------------------------------------------------------


class Px4ClockKeeper:
    """Checks and corrects PX4's clock over a ``Px4Link`` on its own thread.

    ``on_event(name, fields)`` reports ``px4_clock_set`` with ``at``,
    ``offset_seconds`` and ``detail``.
    """

    def __init__(
        self,
        link: Any,
        profile: str,
        *,
        enabled_profiles: tuple[str, ...] = DEFAULT_ENABLED_PROFILES,
        host_clock: Callable[[], ClockSyncState] | None = None,
        on_event: Callable[[str, dict], None] | None = None,
        check_interval_s: float = CHECK_INTERVAL_SECONDS,
        first_check_s: float = FIRST_CHECK_SECONDS,
        poll_s: float = 0.5,
        check_retry_s: tuple[float, ...] = CHECK_RETRY_SECONDS,
        shell_subscribe_s: float = SHELL_SUBSCRIBE_SECONDS,
        wall_clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self._link = link
        self.profile = profile
        self.enabled = profile in enabled_profiles
        self._host_clock = host_clock or ChronyClockMonitor()
        self._on_event = on_event
        self._interval = check_interval_s
        self._first = min(first_check_s, check_interval_s)
        self._poll = poll_s
        self._retry_delays = tuple(float(delay) for delay in check_retry_s)
        self._shell_subscribe = shell_subscribe_s
        self._wall = wall_clock
        self._monotonic = monotonic
        self._lock = threading.Lock()
        self._sample: tuple[float, float] | None = None  # (offset, received monotonic)
        self._last_set: tuple[float, str, float] | None = None  # (monotonic, iso, offset)
        self._last_error: str | None = None
        # Whether the last check read PX4's time.
        self._read_ok = False
        self._decision = ClockDecision(False, "PX4's time has not been received")
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # -- lifecycle -------------------------------------------------------------

    def start(self) -> None:
        if not self.enabled or self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="px4-clock", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout)
        self._thread = None

    # -- state -----------------------------------------------------------------

    def offset_seconds(self) -> float | None:
        with self._lock:
            sample = self._sample
        if sample is None:
            return None
        offset, received = sample
        if self._monotonic() - received > SAMPLE_MAX_AGE_SECONDS:
            return None
        return offset

    def state(self) -> Px4ClockState:
        if not self.enabled:
            return Px4ClockState(False, None, "not managed", "this profile's PX4 keeps its own clock")
        offset = self.offset_seconds()
        gps_fix = self._gps_fix()
        with self._lock:
            last = self._last_set
            error = self._last_error
            decision = self._decision
        if gps_fix in GPS_TIME_FIX_TYPES:
            source = "gps"
        elif offset is not None and abs(offset) < DRIFT_THRESHOLD_SECONDS:
            source = "onboard computer" if last else "in sync"
        else:
            source = "unsynchronized"
        detail = decision.reason
        if offset is not None:
            detail = f"PX4 is {describe_offset(offset)} of UTC; {detail}"
        return Px4ClockState(
            True, offset, source, detail, gps_fix,
            last[1] if last else None, last[2] if last else None, error,
        )

    def status(self) -> dict[str, Any]:
        return self.state().as_dict()

    # -- the loop --------------------------------------------------------------

    def _gps_fix(self) -> str | None:
        getter = getattr(self._link, "gps_fix", None)
        try:
            return getter() if callable(getter) else None
        except Exception:  # silent: a status read never fails; the fallback stands in
            return None

    def _armed(self) -> bool | None:
        try:
            return self._link.telemetry().armed
        except Exception:  # silent: a status read never fails; the fallback stands in
            return None

    def _loop(self) -> None:
        connected_since: float | None = None
        next_check: float | None = None
        failures = 0
        while not self._stop.wait(self._poll):
            try:
                since = self._link.connected_since()
            except Exception:
                since = None
            if since is None:
                connected_since = next_check = None
                failures = 0
                continue
            if since != connected_since:
                connected_since = since
                next_check = self._monotonic() + self._first
                failures = 0
            if next_check is not None and self._monotonic() >= next_check:
                next_check, failures = self._checked(failures)

    def _checked(self, failures: int) -> tuple[float, int]:
        """One scheduled check; the next check's time and the failed checks so far.

        Once the quick tries are used up (or a check failed while armed), the
        regular checks go on without quick tries or log lines until one
        reads PX4's time or the link connects again.
        """
        self.check_now()
        total = len(self._retry_delays) + 1
        if self._read_ok:
            if failures:
                when = f"on try {failures + 1}" if failures < total else "again"
                LOGGER.info(f"PX4's clock read {when}")
            return self._monotonic() + self._interval, 0
        if failures >= total:
            return self._monotonic() + self._interval, failures
        failures += 1
        with self._lock:
            error = self._last_error or "PX4's time was not read"
        if failures < total and self._armed() is False:
            delay = self._retry_delays[failures - 1]
            LOGGER.warning(f"PX4 clock check failed, try {failures}/{total}: {error}; "
                           f"trying again in {delay:g} s")
            return self._monotonic() + delay, failures
        LOGGER.warning(f"PX4 clock check failed (try {failures}): {error}; "
                       f"checked every {self._interval:g} s from now")
        return self._monotonic() + self._interval, total

    def check_now(self) -> ClockDecision | None:
        """One check through the link; failures are recorded, never raised."""
        self._read_ok = False
        try:
            return self._link.run(self._check, CHECK_TIMEOUT_SECONDS)
        except Exception as exc:  # the clock is secondary to everything else
            with self._lock:
                self._last_error = f"PX4 clock check failed: {exc}"
            return None

    def evaluate(self, armed: bool | None) -> ClockDecision:
        decision = decide(
            offset_seconds=self.offset_seconds(),
            gps_fix=self._gps_fix(),
            host_clock=self._host_clock(),
            armed=armed,
        )
        with self._lock:
            last = self._last_set
        try:
            since = self._link.connected_since()
        except Exception:
            since = None
        if (
            decision.set_clock
            and last is not None
            and self._monotonic() - last[0] < RETRY_AFTER_SET_SECONDS
            # A setting from before PX4 last connected (a reboot since) does
            # not hold back the new one.
            and not (since is not None and last[0] < since)
        ):
            decision = ClockDecision(
                False, "set recently; waiting for PX4 to report the new time", decision.offset_seconds
            )
        with self._lock:
            self._decision = decision
        return decision

    async def _check(self, system: Any) -> ClockDecision:
        shell = _ShellReader(system)
        await shell.start(self._shell_subscribe)
        try:
            self._read_ok = await self._read_px4_offset(system, shell) is not None
            decision = self.evaluate(self._armed())
            if decision.set_clock and decision.offset_seconds is not None:
                await self._set_clock(system, decision.offset_seconds)
                # Let the shell finish echoing the set command (it contains a
                # date) before reading the clock back.
                await asyncio.sleep(1.0)
                await self._read_px4_offset(system, shell)
            return decision
        finally:
            await shell.stop()

    async def _read_px4_offset(self, system: Any, shell: "_ShellReader") -> float | None:
        """Ask PX4's shell for its UTC time; record PX4 minus this computer's."""
        shell.text = ""
        sent = self._wall()
        await system.shell.send("date -u")
        deadline = self._monotonic() + SHELL_REPLY_TIMEOUT_SECONDS
        while self._monotonic() < deadline:
            px4_time = parse_date_output(shell.text)
            if px4_time is not None:
                # date prints whole seconds; compare with the middle of the round trip.
                midpoint = (sent + self._wall()) / 2
                offset = px4_time.timestamp() + 0.5 - midpoint
                with self._lock:
                    self._sample = (offset, self._monotonic())
                return offset
            if shell.error is not None:
                break
            await asyncio.sleep(0.05)
        with self._lock:
            self._last_error = shell.error or "PX4's shell did not answer date -u"
        return None

    async def _set_clock(self, system: Any, offset_seconds: float) -> None:
        # date takes whole seconds: send it on the next second boundary.
        now = self._wall()
        target = int(now) + 1
        await asyncio.sleep(max(0.0, target - now))
        stamp_time = datetime.fromtimestamp(target, timezone.utc)
        await system.shell.send(date_command(stamp_time))
        stamp = stamp_time.isoformat().replace("+00:00", "Z")
        with self._lock:
            self._last_set = (self._monotonic(), stamp, offset_seconds)
            self._last_error = None
        if self._on_event is not None:
            try:
                self._on_event(
                    "px4_clock_set",
                    {
                        "at": stamp,
                        "offset_seconds": round(offset_seconds, 3),
                        "detail": (
                            f"PX4 clock set from the onboard computer (it was "
                            f"{describe_offset(offset_seconds)} of UTC; no GPS time)"
                        ),
                    },
                )
            except Exception:  # silent: a status read never fails; the fallback stands in
                pass


class _ShellReader:
    """Collects PX4 shell output for the duration of one check."""

    def __init__(self, system: Any):
        self._system = system
        self.text = ""
        self.error: str | None = None
        self._task: asyncio.Task | None = None

    async def start(self, settle_s: float) -> None:
        self._task = asyncio.create_task(self._receive())
        await asyncio.sleep(settle_s)

    async def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)

    async def _receive(self) -> None:
        try:
            async for chunk in self._system.shell.receive():
                self.text = (self.text + str(chunk))[-2000:]
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.error = f"PX4 shell output failed: {exc}"
