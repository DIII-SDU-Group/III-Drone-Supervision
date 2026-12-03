"""Download PX4's logs into the flights' ``px4/`` folders (docs/flight-data.md).

Ported from the Runtime API's PX4 log stager into the system daemon, which
owns flight data. PX4 logs with ``SDLOG_MODE`` 1 (from boot until the first
disarm, then from each arm until disarm), so a log is closed at a disarm.

After a cut the daemon calls ``request_after_cut(flight_id)``. The downloader
lists PX4's logs until the newest one held still (name and size equal across
two listings ``STABLE_SECONDS`` apart), then downloads it FIRST into the flight
that just ended (``<flight>/px4/<UTC creation>Z.ulg``). While that runs
``status()['blocking']`` is True: the daemon refuses boot, start, restart,
shutdown and kill-session and the CLI refuses deploys, parameter baselines,
flight controller reboots and mission starts. Then the back-fill starts:
every closed log not staged anywhere under the profile's tree (by name and
size; ``<profile>/**/px4/`` including ``unknown/px4/``), newest first, one at a
time, into:

- the flight in which it ended: PX4 lists a log with its last-written time,
  which is the disarm that closed it. That disarm is also the cut, so the
  log closes a moment after the next flight opened; the flight that contains
  the listed time minus ``CLOSE_GRACE_SECONDS`` is the one it belongs to. A
  log PX4 started before III booted ends in the first flight like any other;
- else (it ended outside every flight, e.g. before this tree existed)
  ``<profile>/unknown/px4/<UTC creation>Z.ulg``; an undated log (PX4 had no
  clock, year < 2000) goes to ``unknown/px4/undated/log_id<id>_<size>.ulg``.

The back-fill never blocks: ``pause_backfill(reason)`` stops it (a refused
command pauses it and is then allowed) and ``resume_backfill()`` or the next
cut resumes it.

Rules (findings of the Runtime stager, kept):

- downloads run only while ``gate()`` is True (the daemon computes it:
  disarmed, and on ``real``/``opti_track`` also the link nodes stopped,
  ``III_PX4_LOG_DOWNLOAD_WHEN``, and the onboard clock trusted) and the PX4
  link is connected; a gate returning a string is closed for that reason
  (state ``waiting_for_clock``); the gate closing (arming) or ``cancel()``
  cancels the running download. Pending work resumes when the gate opens
  again;
- MAVSDK (v3.17.4) cannot stop a download once started: closing the stream
  only stops the progress reports, ``LOG_REQUEST_END`` is not sent, and
  ``mavsdk_server`` keeps requesting the rest of the log from PX4 (which
  serves it, armed or not) until it is complete. A cancelled download's
  ``.part`` is therefore moved aside to ``.part.cancelled``, watched until it
  stops growing, then deleted; no listing or download starts meanwhile, since
  a second transfer in the same ``mavsdk_server`` would cross the first one's
  retries. ``mavsdk_server`` now outlives the daemon (``iii-px4-link``), so
  partial files found at start are watched the same way before deletion;
- a log still being written grows between two listings and is not taken;
- a download goes to ``<name>.part`` and is renamed once its size equals the
  size PX4 lists; the data and then the rename are fsynced before the log
  counts as staged (the Pi is powered off at the battery: an unsynced rename
  survives a power loss with its data lost, leaving an empty ``.ulg``);
- each listing and each download holds the PX4 link's lock (``Px4Link.run``),
  so the clock keeper gets its turn between logs;
- every staged log is also noted in ``<profile>/.px4_staged.jsonl`` so a log
  whose flight retention or ``iii flight-data clear`` deleted is not
  downloaded again. A staged log whose file is there but not the noted size
  (torn by a power loss) is deleted and downloaded again
  (``px4_log_torn``);
- failures are recorded and reported and never end the PX4 link.

Events (``on_event(name, flight_id or None, fields)``; ``file`` is relative to
the flight's or ``unknown``'s ``px4/`` folder): ``px4_log_download_started``
(``file``, ``size``, ``first``), ``px4_log_staged`` (``file``, ``size``,
``seconds``), ``px4_log_download_failed`` (``file``, ``size``, ``error``,
``cancelled``), ``px4_log_torn`` (``file``, ``size``, ``found_size``),
``px4_log_renamed`` (``file``, ``size``, ``renamed_from``): at start, a log
staged under PX4's listed (last-written) name, before logs were named by their
creation, is renamed to its creation time.
"""

from __future__ import annotations

import contextlib
import asyncio
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import struct
import threading
import time
from typing import Any, Callable, Iterable

from .layout import PX4_DIRECTORY, UNKNOWN_DIRECTORY, fsync_directory, parse_iso8601
from .px4_link import Px4LinkUnavailable

# PX4 closes a log at the disarm that cuts the flight, a moment after the cut
# opened the next flight; a log is assigned by its listed (last-written) time
# minus this.
CLOSE_GRACE_SECONDS = 5.0
# Attempts at the newest log after a cut (a listing can time out while
# mavsdk_server still finishes a cancelled transfer) before the back-fill
# takes it.
AFTER_CUT_ATTEMPTS = 3
AFTER_CUT_RETRY_SECONDS = 5.0
# A log whose size and date held still across this long is closed.
STABLE_SECONDS = 3.0
# Listings of the newest log after a cut before giving up on it closing.
AFTER_CUT_STABLE_CHECKS = 10
BACKFILL_STABLE_CHECKS = 3
POLL_SECONDS = 0.5
LIST_TIMEOUT_SECONDS = 30.0
# A download slower than this (the Pi's link does about 850 kB/s) has stalled.
MIN_DOWNLOAD_RATE_BPS = 50_000.0
DOWNLOAD_TIMEOUT_MARGIN_SECONDS = 60.0
# A cancelled download has finished in the background once its file stopped
# growing this long at full size, or this long at any size.
DRAIN_QUIET_SECONDS = 5.0
DRAIN_STALL_SECONDS = 30.0
# How long to wait for an abandoned download's coroutine to let go.
ABANDON_TIMEOUT_SECONDS = 10.0
PART_SUFFIX = ".part"
CANCELLED_SUFFIX = ".cancelled"
UNDATED_DIRECTORY = "undated"
LEDGER_FILE = ".px4_staged.jsonl"
# Folders of a flight that never hold PX4 logs (skipped when indexing).
_SKIP_DIRECTORIES = {"rosbag", "logs"}

STATES = (
    "disabled",
    "idle",
    "waiting_for_disarm",
    "waiting_for_link_nodes_stop",
    "waiting_for_log_close",
    "downloading",
    "backfilling",
    "draining",
)


# -- PX4 log entries -------------------------------------------------------------


@dataclass(frozen=True)
class Px4LogEntry:
    """A PX4 log as MAVSDK lists it."""

    id: int
    date: str
    size: int

    @classmethod
    def from_mavsdk(cls, entry: Any) -> "Px4LogEntry":
        return cls(int(entry.id), str(entry.date), int(entry.size_bytes))

    @property
    def when(self) -> datetime | None:
        try:
            value = datetime.fromisoformat(self.date.replace("Z", "+00:00"))
        except ValueError:
            return None
        if value.year < 2000:
            return None
        if value.tzinfo is None:
            value = value.replace(tzinfo=timezone.utc)
        return value.astimezone(timezone.utc)

    @property
    def file_name(self) -> str:
        when = self.when
        if when is None:
            return f"log_id{self.id}_{self.size}.ulg"
        return when.strftime("%Y-%m-%d_%H-%M-%SZ") + ".ulg"

    @property
    def relative_path(self) -> Path:
        """Relative to a ``px4/`` folder: ``undated/`` without a date."""
        return Path(UNDATED_DIRECTORY, self.file_name) if self.when is None else Path(self.file_name)


def chronological(entry: Px4LogEntry) -> tuple[int, datetime, int]:
    """Undated logs first, then by date; PX4 reuses ids, so ids only break ties."""
    when = entry.when
    if when is None:
        return (0, datetime.min.replace(tzinfo=timezone.utc), entry.id)
    return (1, when, entry.id)


# -- flights ------------------------------------------------------------------------


@dataclass(frozen=True)
class _Span:
    id: str
    path: Path
    start: datetime
    end: datetime | None  # None: open


def _time(value: Any) -> datetime | None:
    return parse_iso8601(value)


def flight_spans(flights: Iterable[Any]) -> list[_Span]:
    """FlightSpan-like objects (id, path, started_at, ended_at) as spans.

    A flight without ``ended_at`` that is not the newest (cut off) ends at the
    next flight's start.
    """
    rows = []
    for flight in flights:
        start = _time(getattr(flight, "started_at", None))
        if start is None:
            continue
        rows.append((start, flight))
    rows.sort(key=lambda row: row[0])
    spans = []
    for index, (start, flight) in enumerate(rows):
        end = _time(getattr(flight, "ended_at", None))
        if end is None and index + 1 < len(rows):
            end = rows[index + 1][0]
        spans.append(_Span(str(flight.id), Path(flight.path), start, end))
    return spans


def assign_flight(entry: Px4LogEntry, spans: list[_Span]) -> _Span | None:
    """The flight a log ended in; None: ``unknown``.

    ``entry.when`` is PX4's listed time, when the log was last written: the
    disarm that closed it, which is also the cut that opened the next flight.
    """
    closed = entry.when
    if closed is None:
        return None
    at = closed - timedelta(seconds=CLOSE_GRACE_SECONDS)
    for span in spans:
        if span.start <= at and (span.end is None or at < span.end):
            return span
    return None


# -- the tree -------------------------------------------------------------------------


def staged_index(profile_root: Path) -> set[tuple[str, int]]:
    """(name, size) of every ``.ulg`` in a ``px4/`` folder of the profile."""
    staged: set[tuple[str, int]] = set()
    root = Path(profile_root)
    for directory, subdirectories, files in os.walk(root):
        subdirectories[:] = [name for name in subdirectories if name not in _SKIP_DIRECTORIES]
        parts = Path(directory).relative_to(root).parts
        if PX4_DIRECTORY not in parts:
            continue
        for name in files:
            if not name.endswith(".ulg"):
                continue
            with contextlib.suppress(OSError):
                staged.add((name, (Path(directory) / name).stat().st_size))
    return staged


def partial_files(profile_root: Path) -> list[Path]:
    """Every ``.ulg.part`` and ``.ulg.part.cancelled`` in the profile's ``px4/`` folders."""
    found = []
    root = Path(profile_root)
    for directory, subdirectories, files in os.walk(root):
        subdirectories[:] = [name for name in subdirectories if name not in _SKIP_DIRECTORIES]
        if PX4_DIRECTORY not in Path(directory).relative_to(root).parts:
            continue
        for name in files:
            if name.endswith(".ulg" + PART_SUFFIX) or name.endswith(".ulg" + PART_SUFFIX + CANCELLED_SUFFIX):
                found.append(Path(directory) / name)
    return found


def _ledger_rows(profile_root: Path) -> list[dict]:
    try:
        lines = (Path(profile_root) / LEDGER_FILE).read_text(encoding="utf-8").splitlines()
    except OSError:
        return []
    rows = []
    for line in lines:
        try:
            row = json.loads(line)
            rows.append({"file": str(row["file"]), "size": int(row["size"]),
                         "staged_as": str(row.get("staged_as") or row["file"])})
        except (ValueError, KeyError, TypeError, AttributeError):
            continue
    return rows


def read_ledger(profile_root: Path) -> set[tuple[str, int]]:
    return {(row["file"], row["size"]) for row in _ledger_rows(profile_root)}


def torn_logs(profile_root: Path) -> list[tuple[Path, tuple[str, int]]]:
    """Staged logs whose file is not the size the ledger noted: (file, ledger key).

    A power loss after an unsynced staging keeps the rename but not the data
    (an empty or short ``.ulg``); PX4 still has the log.
    """
    sizes: dict[str, dict[int, tuple[str, int]]] = {}
    for row in _ledger_rows(profile_root):
        sizes.setdefault(Path(row["staged_as"]).name, {})[row["size"]] = (row["file"], row["size"])
    torn = []
    root = Path(profile_root)
    for directory, subdirectories, files in os.walk(root):
        subdirectories[:] = [name for name in subdirectories if name not in _SKIP_DIRECTORIES]
        if PX4_DIRECTORY not in Path(directory).relative_to(root).parts:
            continue
        for name in files:
            noted = sizes.get(name)
            if not noted:
                continue
            path = Path(directory) / name
            try:
                size = path.stat().st_size
            except OSError:
                continue
            if size not in noted:
                torn.extend((path, key) for key in noted.values())
    return torn


def legacy_named_logs(profile_root: Path) -> list[tuple[Path, dict]]:
    """Staged logs still under PX4's listed name (ledger rows without ``staged_as``)."""
    rows = {(row["file"], row["size"]): row for row in _ledger_rows(profile_root) if row["staged_as"] == row["file"]}
    renamed = {(row["file"], row["size"]) for row in _ledger_rows(profile_root) if row["staged_as"] != row["file"]}
    found = []
    root = Path(profile_root)
    for directory, subdirectories, files in os.walk(root):
        subdirectories[:] = [name for name in subdirectories if name not in _SKIP_DIRECTORIES]
        if PX4_DIRECTORY not in Path(directory).relative_to(root).parts:
            continue
        for name in files:
            path = Path(directory) / name
            try:
                key = (name, path.stat().st_size)
            except OSError:
                continue
            if key in rows and key not in renamed:
                found.append((path, rows[key]))
    # Oldest name first: a log's creation name is earlier than its listed
    # name and may be another legacy log's listed name, freed first.
    return sorted(found, key=lambda item: str(item[0]))


def _fsync_file(path: Path) -> None:
    descriptor = os.open(str(path), os.O_RDONLY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


_ULOG_MAGIC = b"ULog\x01\x12\x35"
_ULOG_SYNC = b"\x08\x00S\x2f\x73\x13\x20\x25\x0c\xbb\x12"
_ULOG_TAIL_BYTES = 4 * 1024 * 1024
_ULOG_MAX_SPAN_US = 7 * 24 * 3600 * 1_000_000


def _last_ulog_timestamp(data: bytes, offset: int, start: int) -> int | None:
    """The newest message timestamp from ``offset`` on (data, logging and tagged logging)."""
    newest = None
    end = len(data)
    while offset + 3 <= end:
        size, kind = struct.unpack_from("<HB", data, offset)
        payload = offset + 3
        if payload + size > end:
            break
        stamp = None
        if kind == 0x44 and size >= 10:  # 'D': msg_id, then the topic's timestamp field
            stamp = struct.unpack_from("<Q", data, payload + 2)[0]
        elif kind == 0x4C and size >= 9:  # 'L': level, timestamp
            stamp = struct.unpack_from("<Q", data, payload + 1)[0]
        elif kind == 0x43 and size >= 11:  # 'C': level, tag, timestamp
            stamp = struct.unpack_from("<Q", data, payload + 3)[0]
        if stamp is not None and start <= stamp <= start + _ULOG_MAX_SPAN_US:
            newest = stamp if newest is None else max(newest, stamp)
        offset = payload + size
    return newest


def ulog_span_seconds(path: Path) -> float | None:
    """How long a ULog file runs: its newest message timestamp minus its start.

    PX4 lists a log with the time it was last written; minus this span, that
    is when the log was created. Reads the header and the tail after the last
    sync marker, so a long log costs little; scans the whole file only when
    the tail has no marker. None when the file is not a readable ULog.
    """
    try:
        with open(path, "rb") as stream:
            header = stream.read(16)
            if len(header) < 16 or header[:7] != _ULOG_MAGIC:
                return None
            start = struct.unpack_from("<Q", header, 8)[0]
            size = os.fstat(stream.fileno()).st_size
            tail_start = max(16, size - _ULOG_TAIL_BYTES)
            stream.seek(tail_start)
            tail = stream.read()
            sync = tail.rfind(_ULOG_SYNC)
            newest = _last_ulog_timestamp(tail, sync, start) if sync >= 0 else None
            if newest is None:
                stream.seek(16)
                newest = _last_ulog_timestamp(stream.read(), 0, start)
    except OSError:
        return None
    if newest is None:
        return None
    return (newest - start) / 1e6


def created_name(entry: "Px4LogEntry", span_seconds: float | None) -> str:
    """``<UTC creation>Z.ulg``: PX4's listed (last-written) time minus the log's span."""
    when = entry.when
    if when is None or span_seconds is None:
        return entry.file_name
    return (when - timedelta(seconds=span_seconds)).strftime("%Y-%m-%d_%H-%M-%SZ") + ".ulg"


def _append_ledger(profile_root: Path, row: dict) -> None:
    path = Path(profile_root) / LEDGER_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    created = not path.exists()
    with path.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(row, sort_keys=True) + "\n")
        handle.flush()
        os.fsync(handle.fileno())
    if created:
        fsync_directory(path.parent)


# -- the downloader -------------------------------------------------------------------


@dataclass
class _Drain:
    """A cancelled download PX4 is still sending (MAVSDK cannot stop it)."""

    path: Path
    expected_size: int
    size: int
    last_growth: float
    deadline: float


class _Interrupted(Exception):
    """Stop the current job: armed, gate closed, cancelled, paused, link lost or stopping."""

    def __init__(self, reason: str, *, keep_after_cut: bool = False):
        super().__init__(reason)
        self.reason = reason
        self.keep_after_cut = keep_after_cut


@dataclass(frozen=True)
class _Target:
    path: Path
    flight_id: str | None

    @property
    def file(self) -> str:
        # Relative to the px4/ folder.
        parent = self.path.parent
        return f"{UNDATED_DIRECTORY}/{self.path.name}" if parent.name == UNDATED_DIRECTORY else self.path.name


class Px4LogDownloader:
    """Stages PX4 logs into flights on its own worker thread over a ``Px4Link``.

    ``gate()``, ``flights()`` and ``profile_root()`` are called from the
    worker thread and must not wait on the link (``Px4Link.run``) themselves.
    """

    def __init__(
        self,
        link: Any,
        *,
        profile_root: Callable[[], Path],
        flights: Callable[[], list[Any]],
        on_event: Callable[[str, str | None, dict], None] | None = None,
        gate: Callable[[], bool | str],
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
        enabled: bool = True,
        poll_s: float = POLL_SECONDS,
        stable_s: float = STABLE_SECONDS,
        after_cut_stable_checks: int = AFTER_CUT_STABLE_CHECKS,
        backfill_stable_checks: int = BACKFILL_STABLE_CHECKS,
        list_timeout_s: float = LIST_TIMEOUT_SECONDS,
        drain_quiet_s: float = DRAIN_QUIET_SECONDS,
        drain_stall_s: float = DRAIN_STALL_SECONDS,
        min_download_rate_bps: float = MIN_DOWNLOAD_RATE_BPS,
        download_timeout_margin_s: float = DOWNLOAD_TIMEOUT_MARGIN_SECONDS,
        after_cut_attempts: int = AFTER_CUT_ATTEMPTS,
        after_cut_retry_s: float = AFTER_CUT_RETRY_SECONDS,
    ):
        self._link = link
        self._profile_root = profile_root
        self._flights = flights
        self._on_event = on_event
        self._gate = gate
        self._clock = clock
        self._monotonic = monotonic
        self.enabled = enabled
        self._poll = poll_s
        self._stable = stable_s
        self._after_cut_checks = max(1, after_cut_stable_checks)
        self._backfill_checks = max(1, backfill_stable_checks)
        self._list_timeout = list_timeout_s
        self._drain_quiet = drain_quiet_s
        self._drain_stall = drain_stall_s
        self._min_rate = min_download_rate_bps
        self._timeout_margin = download_timeout_margin_s
        self._after_cut_attempts = max(1, after_cut_attempts)
        self._after_cut_retry = after_cut_retry_s

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # Requests (set by the daemon's threads).
        self._after_cut: str | None = None
        self._cancel_reason: str | None = None
        self._pause_reason: str | None = None
        # Failed attempts at a cut's newest log, by flight (the worker's).
        self._after_cut_failures: dict[str, int] = {}
        # The worker's state.
        self._state = "idle" if enabled else "disabled"
        self._blocking = False
        self._detail = "waiting for the PX4 link" if enabled else "PX4 log downloads are disabled"
        self._file: str | None = None
        self._flight_id: str | None = None
        self._size: int | None = None
        self._progress: float | None = None
        self._started: float | None = None
        self._pending_count: int | None = None
        self._last_staged: dict | None = None
        self._last_error: str | None = None
        self._drains: list[_Drain] = []

    # -- lifecycle ---------------------------------------------------------------

    def start(self) -> None:
        if not self.enabled or self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="px4-logs", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout)
        self._thread = None

    # -- requests ------------------------------------------------------------------

    def request_after_cut(self, flight_id: str) -> None:
        """A cut closed ``flight_id``: download its newest PX4 log first, then back-fill.

        A cut also resumes a paused back-fill.
        """
        if not self.enabled:
            return
        with self._lock:
            self._after_cut = flight_id
            self._pause_reason = None
            # Refuse commands from now on; the worker clears it at once (it is
            # woken) when the gate is closed.
            self._blocking = True
        self._wake.set()

    def pause_backfill(self, reason: str) -> None:
        """Stop the back-fill (cancelling its download); the newest log is unaffected."""
        with self._lock:
            self._pause_reason = reason or "paused"
        self._wake.set()

    def resume_backfill(self) -> None:
        with self._lock:
            self._pause_reason = None
        self._wake.set()

    def cancel(self, reason: str = "armed") -> None:
        """Cancel the running download (arming, the gate closing); work resumes when the gate opens."""
        with self._lock:
            self._cancel_reason = reason or "cancelled"
            self._after_cut = None
            self._blocking = False
        self._wake.set()

    # -- status ----------------------------------------------------------------------

    def status(self) -> dict[str, Any]:
        with self._lock:
            progress = self._progress
            eta = None
            if (
                self._state in ("downloading", "backfilling")
                and progress is not None
                and progress > 0
                and self._started is not None
            ):
                elapsed = self._monotonic() - self._started
                eta = max(0.0, elapsed * (1.0 - progress) / progress)
            return {
                "state": self._state,
                "blocking": self._blocking,
                "file": self._file,
                "flight_id": self._flight_id,
                "size_bytes": self._size,
                "progress": progress,
                "eta_seconds": None if eta is None else round(eta, 1),
                "pending_count": self._pending_count,
                "last_staged": dict(self._last_staged) if self._last_staged else None,
                "last_error": self._last_error,
                "detail": self._detail,
            }

    # -- internals: state --------------------------------------------------------------

    def _set(
        self,
        state: str,
        detail: str,
        *,
        blocking: bool | None = None,
        target: _Target | None = None,
        size: int | None = None,
    ) -> None:
        with self._lock:
            self._state = state
            self._detail = detail
            if blocking is not None:
                self._blocking = blocking
            if state in ("downloading", "backfilling"):
                self._file = target.file if target else None
                self._flight_id = target.flight_id if target else None
                self._size = size
                self._progress = 0.0
                self._started = self._monotonic()
            else:
                self._file = self._flight_id = self._size = None
                self._progress = self._started = None

    def _emit(self, name: str, flight_id: str | None, fields: dict) -> None:
        if self._on_event is None:
            return
        try:
            self._on_event(name, flight_id, fields)
        except Exception:
            pass

    def _fail(self, message: str) -> None:
        with self._lock:
            self._last_error = message

    def _now_iso(self) -> str:
        return datetime.fromtimestamp(self._clock(), timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    def _root(self) -> Path:
        return Path(self._profile_root())

    # -- internals: conditions -----------------------------------------------------------

    def _closed_state(self) -> tuple[str, str] | None:
        """Why nothing may be downloaded now, as (state, detail); None when allowed."""
        try:
            connected = bool(self._link.connected)
        except Exception:
            connected = False
        if not connected:
            return ("idle", "waiting for the PX4 link")
        try:
            verdict = self._gate()
        except Exception as exc:
            verdict = False
            self._fail(f"the PX4 log download gate failed: {exc}")
        if isinstance(verdict, str):
            # The gate's own reason (the onboard clock is not trusted yet).
            return ("waiting_for_clock", verdict)
        if verdict:
            return None
        try:
            armed = self._link.telemetry().armed
        except Exception:
            armed = None
        if armed is not False:
            return ("waiting_for_disarm", "PX4 logs are downloaded once the aircraft is disarmed")
        return (
            "waiting_for_link_nodes_stop",
            "disarmed; PX4 logs are downloaded once the nodes that use the PX4 link are stopped",
        )

    def _check(self, *, backfill: bool) -> None:
        """Raise ``_Interrupted`` when the current job must stop."""
        if self._stop.is_set():
            raise _Interrupted("the system daemon is stopping", keep_after_cut=True)
        with self._lock:
            cancel = self._cancel_reason
            self._cancel_reason = None
            pause = self._pause_reason
        if cancel is not None:
            raise _Interrupted(cancel)
        closed = self._closed_state()
        if closed is not None:
            raise _Interrupted(closed[1], keep_after_cut=closed[0] in ("idle", "waiting_for_clock"))
        if backfill and pause is not None:
            raise _Interrupted(f"back-fill paused: {pause}", keep_after_cut=True)

    def _sleep(self, seconds: float, *, backfill: bool) -> None:
        deadline = self._monotonic() + seconds
        while True:
            self._check(backfill=backfill)
            remaining = deadline - self._monotonic()
            if remaining <= 0:
                return
            self._stop.wait(min(self._poll, remaining))

    # -- internals: the worker -------------------------------------------------------------

    def _run(self) -> None:
        try:
            self._startup_cleanup()
        except Exception as exc:
            self._fail(f"removing partial PX4 log downloads failed: {exc}")
        try:
            self._rename_legacy_logs()
        except Exception as exc:
            self._fail(f"renaming PX4 logs to their creation time failed: {exc}")
        owed = True  # a back-fill pass is owed at start and whenever the gate closed
        while not self._stop.is_set():
            try:
                owed = self._step(owed)
            except Exception as exc:  # never let the worker die
                self._fail(f"PX4 log downloads failed: {exc}")
                self._set("idle", "PX4 log downloads failed; retried shortly", blocking=False)
                owed = True
                self._stop.wait(max(self._poll, 1.0))
                continue
            self._wake.wait(self._poll)
            self._wake.clear()
        self._set("idle", "stopped", blocking=False)

    def _step(self, owed: bool) -> bool:
        self._drain_tick()
        with self._lock:
            # A cancel with nothing running only clears pending work.
            cancelled = self._cancel_reason is not None
            self._cancel_reason = None
            after_cut = self._after_cut
            paused = self._pause_reason
        if cancelled:
            owed = True
        closed = self._closed_state()
        if closed is not None:
            if closed[0] == "waiting_for_disarm" and after_cut is not None:
                # Armed again before the newest log came: it is downloaded
                # after the next cut (the back-fill takes it).
                with self._lock:
                    if self._after_cut == after_cut:
                        self._after_cut = None
            self._set(closed[0], closed[1], blocking=False)
            return True
        if self._drains:
            names = ", ".join(drain.path.name for drain in self._drains)
            sending = (
                f"PX4 is still sending the cancelled log ({names}); MAVSDK cannot stop a "
                "download, waiting for it to finish"
            )
            if after_cut is not None:
                sending = f"flight {after_cut} ended: its PX4 log downloads once {sending[0].lower()}{sending[1:]}"
            self._set("draining", sending, blocking=after_cut is not None)
            return owed
        if after_cut is not None:
            try:
                self._after_cut_job(after_cut)
            except _Interrupted as interrupted:
                self._interrupted(interrupted, after_cut=True)
            except Exception as exc:
                message = f"downloading the newest PX4 log of flight {after_cut} failed: {exc}"
                self._fail(message)
                attempts = self._after_cut_failures.get(after_cut, 0) + 1
                self._after_cut_failures[after_cut] = attempts
                if attempts < self._after_cut_attempts:
                    # Still refusing commands: a listing can time out while
                    # mavsdk_server finishes a cancelled transfer.
                    self._set(
                        "waiting_for_log_close",
                        f"{message}; retrying ({attempts + 1}/{self._after_cut_attempts})",
                        blocking=True,
                    )
                    self._stop.wait(self._after_cut_retry)
                    return True
                # Never keep refusing commands over a failing download: the
                # back-fill takes the log into the flight it ended in.
                self._after_cut_failures.pop(after_cut, None)
                self._emit("error", after_cut, {"detail": f"{message}; left to the back-fill"})
                with self._lock:
                    if self._after_cut == after_cut:
                        self._after_cut = None
                    self._blocking = False
                self._set("idle", "the newest PX4 log failed; left to the back-fill", blocking=False)
            else:
                self._after_cut_failures.pop(after_cut, None)
            return True
        if owed and paused is None:
            try:
                return not self._backfill_job()
            except _Interrupted as interrupted:
                self._interrupted(interrupted, after_cut=False)
                return True
            except Exception as exc:
                # Retried when the gate next opens or at the next cut.
                self._fail(f"the PX4 log back-fill failed: {exc}")
                self._set("idle", "the back-fill failed; retried after the next cut", blocking=False)
                return False
        if paused is not None and owed:
            self._set("idle", f"back-fill paused: {paused}", blocking=False)
        elif self._state != "idle":
            self._set("idle", "every closed PX4 log is downloaded", blocking=False)
        return owed

    def _interrupted(self, interrupted: _Interrupted, *, after_cut: bool) -> None:
        with self._lock:
            if after_cut and not interrupted.keep_after_cut:
                self._after_cut = None
            self._blocking = False
        closed = self._closed_state()
        if closed is not None:
            self._set(closed[0], closed[1], blocking=False)
        else:
            self._set("idle", interrupted.reason, blocking=False)

    def _startup_cleanup(self) -> None:
        """Watch partial files from before (``mavsdk_server`` may still send one), then delete them."""
        now = self._monotonic()
        wall = self._clock()
        for path in partial_files(self._root()):
            try:
                stat = path.stat()
            except OSError:
                continue
            age = wall - stat.st_mtime
            if age >= self._drain_stall:
                with contextlib.suppress(OSError):
                    path.unlink()
                continue
            watched = path
            if path.name.endswith(PART_SUFFIX):
                watched = path.with_name(path.name + CANCELLED_SUFFIX)
                try:
                    os.replace(path, watched)
                except OSError:
                    watched = path
            last = now - max(0.0, age)
            self._drains.append(_Drain(watched, 0, stat.st_size, last, now + self._drain_stall * 4))

    def _rename_legacy_logs(self) -> None:
        """Logs staged under PX4's listed (last-written) name get their creation name."""
        root = self._root()
        for path, row in legacy_named_logs(root):
            # The listed name is PX4's last-written time: YYYY-MM-DD_HH-MM-SSZ.
            entry = Px4LogEntry(0, path.stem.replace("_", "T", 1).replace("-", ":").replace(":", "-", 2), row["size"])
            if entry.when is None:
                continue  # undated (log_id<id>_<size>.ulg): no time to name it by
            name = created_name(entry, ulog_span_seconds(path))
            target = path.with_name(name)
            if name == path.name or target.exists():
                continue
            os.replace(path, target)
            fsync_directory(path.parent)
            px4_dir = next((p for p in path.parents if p.name == PX4_DIRECTORY), path.parent)
            staged_as = str(target.relative_to(px4_dir))
            flight_dir = px4_dir.parent
            flight_id = None if flight_dir.name == UNKNOWN_DIRECTORY else flight_dir.name
            _append_ledger(root, {"file": row["file"], "size": row["size"], "flight_id": flight_id,
                                  "at": self._now_iso(), "staged_as": staged_as})
            self._emit("px4_log_renamed", flight_id,
                       {"file": staged_as, "size": row["size"], "renamed_from": str(path.relative_to(px4_dir))})

    def _drain_tick(self) -> None:
        now = self._monotonic()
        for drain in list(self._drains):
            try:
                size = drain.path.stat().st_size
            except OSError:
                size = 0
            if size != drain.size:
                drain.size = size
                drain.last_growth = now
            quiet = now - drain.last_growth
            if (
                (size >= drain.expected_size and quiet >= self._drain_quiet)
                or quiet >= self._drain_stall
                or now >= drain.deadline
            ):
                with contextlib.suppress(OSError):
                    drain.path.unlink()
                self._drains.remove(drain)

    def _wait_for_drains(self, *, backfill: bool, blocking: bool) -> None:
        while self._drains:
            self._check(backfill=backfill)
            self._drain_tick()
            if not self._drains:
                break
            self._set(
                "draining",
                "PX4 is still sending a cancelled log (MAVSDK cannot stop a download); "
                "waiting for it to finish",
                blocking=blocking,
            )
            self._stop.wait(self._poll)

    # -- listing --------------------------------------------------------------------------

    def _list(self, *, backfill: bool) -> dict[Px4LogEntry, Any]:
        self._check(backfill=backfill)

        async def get_entries(system: Any) -> list:
            return list(await system.log_files.get_entries())

        try:
            raw = self._link.run(get_entries, self._list_timeout)
        except Px4LinkUnavailable as exc:
            raise _Interrupted(str(exc), keep_after_cut=True) from exc
        return {Px4LogEntry.from_mavsdk(entry): entry for entry in raw}

    def _closed_entries(
        self, *, checks: int, backfill: bool
    ) -> tuple[dict[Px4LogEntry, Any], dict[Px4LogEntry, Any]]:
        """PX4's logs whose name and size held still across two listings, and all listed."""
        previous = self._list(backfill=backfill)
        current = previous
        for check in range(checks):
            self._sleep(self._stable, backfill=backfill)
            current = self._list(backfill=backfill)
            if not current or max(current, key=chronological) in previous:
                break
            if check + 1 < checks:
                # The newest log is still growing (or a new one appeared); look again.
                previous = current
        closed = {entry: raw for entry, raw in current.items() if entry in previous}
        return closed, current

    def _staged(self) -> set[tuple[str, int]]:
        root = self._root()
        return staged_index(root) | (read_ledger(root) - self._discard_torn(root))

    def _discard_torn(self, root: Path) -> set[tuple[str, int]]:
        """Delete torn staged logs; their ledger keys, which no longer count as staged."""
        keys: set[tuple[str, int]] = set()
        for path, key in torn_logs(root):
            keys.add(key)
            try:
                found_size = path.stat().st_size
                path.unlink()
            except FileNotFoundError:
                continue
            except OSError as exc:
                self._fail(f"cannot delete the torn PX4 log {path}: {exc}")
                continue
            fsync_directory(path.parent)
            px4_dir = next((p for p in path.parents if p.name == PX4_DIRECTORY), path.parent)
            flight_dir = px4_dir.parent
            flight_id = None if flight_dir.name == UNKNOWN_DIRECTORY else flight_dir.name
            self._emit("px4_log_torn", flight_id,
                       {"file": str(path.relative_to(px4_dir)), "size": key[1], "found_size": found_size})
        return keys

    def _target(self, entry: Px4LogEntry, span: _Span | None) -> _Target:
        root = self._root()
        if entry.when is None:
            return _Target(root / UNKNOWN_DIRECTORY / PX4_DIRECTORY / entry.relative_path, None)
        if span is None:
            return _Target(root / UNKNOWN_DIRECTORY / PX4_DIRECTORY / entry.file_name, None)
        return _Target(span.path / PX4_DIRECTORY / entry.file_name, span.id)

    # -- jobs -----------------------------------------------------------------------------

    def _after_cut_job(self, flight_id: str) -> None:
        self._wait_for_drains(backfill=False, blocking=True)
        self._set(
            "waiting_for_log_close",
            f"flight {flight_id} ended: waiting for PX4 to close its log",
            blocking=True,
        )
        closed, listed = self._closed_entries(checks=self._after_cut_checks, backfill=False)
        newest = max(listed, key=chronological) if listed else None
        done_detail = None
        if newest is None:
            done_detail = "PX4 lists no logs"
        elif newest not in closed:
            done_detail = f"PX4's newest log {newest.file_name} is still being written; left to the back-fill"
        elif (newest.file_name, newest.size) in self._staged():
            done_detail = f"PX4's newest log {newest.file_name} is already downloaded"
        if done_detail is None:
            assert newest is not None
            span = next((span for span in flight_spans(self._flights()) if span.id == flight_id), None)
            if span is None and newest.when is not None:
                spans = flight_spans(self._flights())
                span = assign_flight(newest, spans)
            target = self._target(newest, span)
            self._download(newest, closed[newest], target, first=True)
            done_detail = f"downloaded {target.file} first"
        with self._lock:
            if self._after_cut == flight_id:
                self._after_cut = None
            self._blocking = False
        self._set("idle", done_detail, blocking=False)

    def _backfill_job(self) -> bool:
        """Download every closed, unstaged log newest first; True when complete."""
        self._wait_for_drains(backfill=True, blocking=False)
        self._set("waiting_for_log_close", "back-fill: listing PX4's logs", blocking=False)
        closed, listed = self._closed_entries(checks=self._backfill_checks, backfill=True)
        staged = self._staged()
        missing = sorted(
            (entry for entry in closed if (entry.file_name, entry.size) not in staged),
            key=chronological,
            reverse=True,
        )
        with self._lock:
            self._pending_count = len(missing)
        for entry in missing:
            with self._lock:
                if self._after_cut is not None:
                    return False  # the newest log of a cut goes first
            self._wait_for_drains(backfill=True, blocking=False)
            self._check(backfill=True)
            span = assign_flight(entry, flight_spans(self._flights()))
            target = self._target(entry, span)
            try:
                self._download(entry, closed[entry], target, first=False)
            except _Interrupted:
                raise
            except Exception as exc:
                self._fail(f"downloading PX4 log {target.file} failed: {exc}")
            with self._lock:
                self._pending_count = max(0, (self._pending_count or 1) - 1)
        self._set(
            "idle",
            f"back-fill done; {len(missing)} log(s) handled" if missing else "every closed PX4 log is downloaded",
            blocking=False,
        )
        return True

    # -- one download ---------------------------------------------------------------------

    def _download(self, entry: Px4LogEntry, raw: Any, target: _Target, *, first: bool) -> None:
        backfill = not first
        self._check(backfill=backfill)
        path = target.path
        part = path.with_name(path.name + PART_SUFFIX)
        path.parent.mkdir(parents=True, exist_ok=True)
        with contextlib.suppress(FileNotFoundError):
            part.unlink()
        self._set(
            "downloading" if first else "backfilling",
            f"downloading PX4 log {target.file} into "
            f"{target.flight_id or 'unknown'}" + ("" if first else " (back-fill)"),
            blocking=first,
            target=target,
            size=entry.size,
        )
        self._emit(
            "px4_log_download_started",
            target.flight_id,
            {"file": target.file, "size": entry.size, "first": first},
        )
        started = self._monotonic()
        timeout = self._timeout_margin + entry.size / self._min_rate
        abort = threading.Event()
        try:
            future = self._link.submit(
                lambda system: self._receive(system, raw, part, abort), timeout
            )
        except Px4LinkUnavailable as exc:
            raise _Interrupted(str(exc), keep_after_cut=True) from exc
        interrupted: _Interrupted | None = None
        while not future.done():
            try:
                self._check(backfill=backfill)
            except _Interrupted as exc:
                interrupted = exc
                abort.set()
                break
            with contextlib.suppress(Exception):
                future.result(timeout=self._poll)
        if interrupted is not None:
            with contextlib.suppress(Exception):
                future.result(timeout=ABANDON_TIMEOUT_SECONDS)
            self._abandon(part, entry, timeout)
            self._emit(
                "px4_log_download_failed",
                target.flight_id,
                {
                    "file": target.file,
                    "size": entry.size,
                    "error": f"cancelled: {interrupted.reason}",
                    "cancelled": True,
                },
            )
            raise interrupted
        try:
            future.result()
        except (asyncio.TimeoutError, TimeoutError) as exc:
            self._abandon(part, entry, timeout)
            message = f"the download of {target.file} stalled"
            self._emit(
                "px4_log_download_failed",
                target.flight_id,
                {"file": target.file, "size": entry.size, "error": message, "cancelled": False},
            )
            raise TimeoutError(message) from exc
        except Px4LinkUnavailable as exc:
            with contextlib.suppress(OSError):
                part.unlink()
            raise _Interrupted(str(exc), keep_after_cut=True) from exc
        except Exception as exc:
            with contextlib.suppress(OSError):
                part.unlink()
            self._emit(
                "px4_log_download_failed",
                target.flight_id,
                {"file": target.file, "size": entry.size, "error": str(exc), "cancelled": False},
            )
            raise
        try:
            size = part.stat().st_size
        except OSError:
            size = -1
        if size != entry.size:
            with contextlib.suppress(OSError):
                part.unlink()
            message = f"downloaded {max(size, 0)} bytes of {target.file}, PX4 lists {entry.size}"
            self._emit(
                "px4_log_download_failed",
                target.flight_id,
                {"file": target.file, "size": entry.size, "error": message, "cancelled": False},
            )
            raise RuntimeError(message)
        # The Pi loses power at the battery: the data must be on the card
        # before the rename and the ledger say the log is staged.
        _fsync_file(part)
        # PX4 lists a log with its last-written time; it is named by when
        # it was created (that time minus the log's own span).
        final = path
        if entry.when is not None:
            name = created_name(entry, ulog_span_seconds(part))
            final = path.with_name(name)
            counter = 2
            while final != path and final.exists():
                final = path.with_name(f"{Path(name).stem}_{counter}.ulg")
                counter += 1
        os.replace(part, final)
        fsync_directory(final.parent)
        staged_file = (str(Path(target.file).with_name(final.name)) if final != path else target.file)
        elapsed = self._monotonic() - started
        at = self._now_iso()
        with contextlib.suppress(OSError):
            # Keyed by PX4's listing (name from the listed time) so the
            # back-fill recognises the log whatever it was renamed to.
            _append_ledger(
                self._root(),
                {"file": entry.file_name, "size": entry.size, "flight_id": target.flight_id, "at": at,
                 "staged_as": staged_file},
            )
        with self._lock:
            self._last_staged = {
                "file": staged_file,
                "flight_id": target.flight_id,
                "size_bytes": entry.size,
                "at": at,
            }
        fields = {"file": staged_file, "size": entry.size, "seconds": round(elapsed, 1)}
        if staged_file != target.file:
            fields["downloaded_as"] = target.file
        self._emit("px4_log_staged", target.flight_id, fields)

    async def _receive(self, system: Any, raw: Any, part: Path, abort: threading.Event) -> str:
        """Follow one download until done or ``abort``; runs on the link's loop."""

        async def consume() -> None:
            async for progress in system.log_files.download_log_file(raw, str(part)):
                value = getattr(progress, "progress", None)
                if isinstance(value, (int, float)):
                    with self._lock:
                        self._progress = max(0.0, min(1.0, float(value)))

        task = asyncio.create_task(consume())
        try:
            while not task.done():
                if abort.is_set():
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
                    return "abandoned"
                await asyncio.wait({task}, timeout=min(self._poll, 0.2))
            task.result()
            return "done"
        finally:
            if not task.done():
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)

    def _abandon(self, part: Path, entry: Px4LogEntry, timeout: float) -> None:
        """Stop following a download; MAVSDK keeps fetching it, so watch it end."""
        watched = part.with_name(part.name + CANCELLED_SUFFIX)
        try:
            os.replace(part, watched)
        except OSError:
            watched = part
        try:
            size = watched.stat().st_size
        except OSError:
            size = 0
        now = self._monotonic()
        self._drains.append(_Drain(watched, entry.size, size, now, now + timeout))
