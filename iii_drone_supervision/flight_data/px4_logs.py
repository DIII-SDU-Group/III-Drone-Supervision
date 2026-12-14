"""PX4's logs of each flight: listed at every cut, downloaded on demand (docs/flight-data.md).

PX4 logs with ``SDLOG_MODE`` 1 (from boot until the first disarm, then from
each arm until disarm), so a log is closed at a disarm. PX4's SD card is the
store: the daemon only lists PX4's logs after a cut and downloads a flight's
logs when ``iii flight-data pull`` asks for them.

Listing (``request_listing(reason)``: after each cut, at start and whenever
the PX4 link comes back; about a second of MAVLink traffic, no download): the
downloader lists PX4's logs until the newest one held still (name and size
equal across two listings ``STABLE_SECONDS`` apart) and notes every log that
no flight knows yet in the flight in which it ended (``px4_log_listed``; the
flight then lists it as ``on_px4``):

- PX4 lists a log with its last-written time, which is the disarm that closed
  it. That disarm is also the cut, so the log closes a moment after the next
  flight opened; the flight that contains the listed time minus
  ``CLOSE_GRACE_SECONDS`` is the one it belongs to. A log PX4 started before
  III booted ends in the first flight like any other;
- a log that ended outside every flight (flown while III was not booted, or
  before this tree existed) is only counted (``unattributed_count``) and
  downloaded only when asked for by name (below);
- a log a flight lists as ``on_px4`` that PX4 no longer lists (PX4 rotated it
  away, or the SD card was wiped) is ``missing`` (``px4_log_missing``).

A listing that fails (right after a reboot PX4's logger and SD card may not
answer yet; a MAVLink timeout) is tried again after ``LISTING_RETRY_SECONDS``
(5 tries over about 30 s) on the worker's own schedule: nothing waits for it
and the PX4 link's lock is not held between tries. No try runs while the gate
is closed (armed, link down, clock untrusted); the tries resume once it opens.
A new listing request (a cut, the link connecting again) starts afresh. The
outcome goes on the open flight's timeline (``px4_log_listing``); a listing
that never succeeded is one error (``status()['last_error']``) and waits for
the next request. ``list_unless_listed(reason)`` (after a planned reboot)
lists unless a listing succeeded since the link last connected or one is
under way. An SD card read that fails is tried again the same way
(``px4_sd_card``).

Each listing also reads PX4's log rotation (``SDLOG_DIRS_MAX`` and the SD
card's free space through ``STORAGE_INFORMATION``): PX4's logger deletes its
oldest log folders (one per UTC day) at boot while there are more than
``SDLOG_DIRS_MAX`` of them or less than 300 MB (at most 10 % of the card)
free. Logs still on PX4 in folders that the next boots may delete are
``at_risk`` and ``status()['warning']`` says so.

Download (``request_download(flight_ids)``): refused unless the PX4 link is
up, the onboard clock is trusted and ``vehicle_refusal()`` is None (disarmed
and landed). The worker lists PX4's logs (as above), then engages the arming
lock (``arming_lock.engage()``: the daemon's hold at III's arming authority,
which has PX4 deny arming while a download runs and confirms it; without that
confirmation nothing is downloaded, because MAVSDK cannot stop a download
once started) and downloads every ``on_px4`` log of the requested flights
into ``<flight>/px4/<UTC creation>Z.ulg``. While it runs ``status()
['blocking']`` is True: the daemon refuses boot, start, restart, shutdown and
kill-session and the CLI refuses deploys, parameter baselines, flight
controller reboots and mission starts. The lock is released when the request
ends and no cancelled transfer is still running.

PX4 logs by name (``request_download(flight_ids, px4_logs=[...])``, ``iii
flight-data pull --px4-log``): each selector names one of PX4's closed logs
in the request's own listing (``parse_selectors``, ``select_entry``):
``latest`` (the newest), ``id`` (PX4's log id), ``time`` (the log whose
listed time, PX4's last write = the disarm, is closest to a UTC time within
``tolerance_seconds``; an exact match within ``EXACT_SECONDS`` wins, otherwise
more than one log within the tolerance is ambiguous and refused) and
``latest_flown`` (walking back from the newest log, each candidate is
downloaded, or read where the host already has it, and the first that holds a
flight is the one: ``ulog_flown``; at most ``LATEST_FLOWN_MAX_CANDIDATES``). A
log that ends in a closed flight goes into that flight like the flights'
logs; one that ends in the open flight is refused until the flight closes;
one that ends in no flight goes into ``<profile>/px4-only/<listed time>Z.ulg``
(named by PX4's listed time, its close, not renamed by creation) with the
same ``.part``, fsync, ledger (``px4_only``) and rename rules. A log already
on the host at PX4's size is not downloaded again. A selector that names no
log, or is ambiguous, refuses the whole request before anything downloads.
Downloads also need ``arming_lock.ready()`` (III's arming authority reports
and is registered with PX4): without III booted the request is refused at
once, since no download may start without the arming lock.

``request_download([], list_logs=True)`` (``iii flight-data px4-logs``) only
lists: ``status()['request']['listed']`` holds every log PX4 lists, newest
first, with the flight it ends in (or none) and where the host has it. It
needs the gate but neither the vehicle check nor the arming lock, and does
not block lifecycle commands.

Rules (findings of the earlier downloaders, kept):

- the gate (``gate()``: connected, disarmed, the onboard clock trusted;
  a string is a reason to wait, state ``waiting_for_clock``) closing (arming)
  or ``cancel()`` cancels the running download and ends the request;
- MAVSDK (v3.17.4) cannot stop a download once started: closing the stream
  only stops the progress reports, ``LOG_REQUEST_END`` is not sent, and
  ``mavsdk_server`` keeps requesting the rest of the log from PX4 (which
  serves it, armed or not) until it is complete. A cancelled download's
  ``.part`` is therefore moved aside to ``.part.cancelled``, watched until it
  stops growing, then deleted; no listing or download starts meanwhile
  (state ``draining``), since a second transfer in the same
  ``mavsdk_server`` would cross the first one's retries, and the arming lock
  stays engaged. ``mavsdk_server`` outlives the daemon (``iii-px4-link``), so
  partial files found at start are watched the same way before deletion. The
  PX4 link is never restarted to stop a transfer;
- a download goes to ``<name>.part`` and is renamed once its size equals the
  size PX4 lists; the data and then the rename are fsynced before the log
  counts as pulled (the Pi is powered off at the battery: an unsynced rename
  survives a power loss with its data lost, leaving an empty ``.ulg``);
- each listing and each download holds the PX4 link's lock (``Px4Link.run``),
  so the clock keeper gets its turn between logs;
- every pulled log is noted in ``<profile>/.px4_staged.jsonl`` (a log of no
  flight with ``px4_only``). A pulled log
  whose file is there but not the noted size (torn by a power loss) is
  deleted, the ledger notes the removal and its flight lists it as
  ``on_px4`` again (``px4_log_torn``) so the next pull downloads it again;
- failures are recorded and reported and never end the PX4 link.

Events (``on_event(name, flight_id, fields)``; ``file`` is relative to the
flight's ``px4/`` folder; a ``flight_id`` of None is the open flight):
``px4_log_listing`` (``reason``, ``result`` ``listed`` or ``failed``,
``tries``, ``logs``, ``new``, ``sd_card_error`` or ``error``),
``px4_sd_card`` (``reason``, ``result`` ``read`` or ``failed``, ``tries``,
``error``; only after a failed SD card read), ``px4_log_listed`` (``file``, ``size``,
``listed``), ``px4_log_missing`` (``file``, ``size``),
``px4_log_download_started`` (``file``, ``size``), ``px4_log_pulled``
(``file``, ``size``, ``seconds``, ``downloaded_as``),
``px4_log_download_failed`` (``file``, ``size``, ``error``, ``cancelled``),
``px4_log_torn`` (``file``, ``size``, ``found_size``, ``listed_as``),
``px4_log_renamed`` (``file``, ``size``, ``renamed_from``): at start, a log
pulled under PX4's listed (last-written) name, before logs were named by
their creation, is renamed to its creation time.
"""

from __future__ import annotations

import contextlib
import asyncio
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import itertools
import json
import os
from pathlib import Path
import struct
import threading
import time
from typing import Any, Callable, Iterable, Sequence

from .layout import (
    PX4_DIRECTORY,
    PX4_ONLY_DIRECTORY,
    UNKNOWN_DIRECTORY,
    fsync_directory,
    parse_iso8601,
    px4_only_dir,
    read_flight_yaml,
)
from .px4_link import Px4LinkUnavailable
from ..log_setup import get_logger

LOGGER = get_logger("iii.flight_data.px4_logs")

# PX4 closes a log at the disarm that cuts the flight, a moment after the cut
# opened the next flight; a log is assigned by its listed (last-written) time
# minus this.
CLOSE_GRACE_SECONDS = 5.0
# A log whose size and date held still across this long is closed.
STABLE_SECONDS = 3.0
# Listings before giving up on the newest log closing.
STABLE_CHECKS = 10
POLL_SECONDS = 0.5
LIST_TIMEOUT_SECONDS = 30.0
# A failed listing (or SD card read) is tried again after these delays: five
# tries over about 30 s, then it waits for the next cut, link connect or pull.
LISTING_RETRY_SECONDS = (2.0, 5.0, 8.0, 15.0)
SD_CARD_TIMEOUT_SECONDS = 5.0
# A download slower than this (the Pi's link does about 850 kB/s) has stalled.
MIN_DOWNLOAD_RATE_BPS = 50_000.0
DOWNLOAD_TIMEOUT_MARGIN_SECONDS = 60.0
# A cancelled download has finished in the background once its file stopped
# growing this long at full size, or this long at any size.
DRAIN_QUIET_SECONDS = 5.0
DRAIN_STALL_SECONDS = 30.0
# How long to wait for an abandoned download's coroutine to let go.
ABANDON_TIMEOUT_SECONDS = 10.0
# PX4's logger keeps at least this much free on the SD card (at most 10 % of
# it) by deleting its oldest log folders at boot (src/modules/logger/util.cpp).
PX4_MIN_FREE_BYTES = 300 * 1024 * 1024
PART_SUFFIX = ".part"
CANCELLED_SUFFIX = ".cancelled"
UNDATED_DIRECTORY = "undated"
LEDGER_FILE = ".px4_staged.jsonl"
# Folders of a flight that never hold PX4 logs (skipped when indexing).
_SKIP_DIRECTORIES = {"rosbag", "logs"}

# flight.yaml px4_logs states; ``pending`` and ``staged`` are older daemons'.
ON_PX4 = "on_px4"
DOWNLOADING = "downloading"
PULLED = "pulled"
MISSING = "missing"
WAITING_STATES = (ON_PX4, DOWNLOADING, "pending")
PULLED_STATES = (PULLED, "staged")

STATES = (
    "disabled",
    "idle",
    "waiting_for_link",
    "waiting_for_clock",
    "waiting_for_disarm",
    "listing",
    "waiting_for_arming_check",
    "downloading",
    "draining",
)

PX4_LOG_DOWNLOAD_REFUSED = "PX4_LOG_DOWNLOAD_REFUSED"
PX4_LOG_DOWNLOAD_BUSY = "PX4_LOG_DOWNLOAD_BUSY"
# Refusal codes (the reply's ``code``, a request's ``code``).
PX4_LOG_ARMING_CHECK_NOT_RUNNING = "PX4_LOG_ARMING_CHECK_NOT_RUNNING"
PX4_LOG_ARMING_CHECK_NOT_CONFIRMED = "PX4_LOG_ARMING_CHECK_NOT_CONFIRMED"
PX4_LOG_SELECTION_FAILED = "PX4_LOG_SELECTION_FAILED"

# PX4 logs by name (``--px4-log``).
SELECTOR_KINDS = ("latest", "latest_flown", "id", "time")
TIME_TOLERANCE_SECONDS = 60.0
# PX4 lists a log's time to the second: a time this close names it exactly.
EXACT_SECONDS = 2.0
LATEST_FLOWN_MAX_CANDIDATES = 5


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
        except ValueError:  # silent: not a valid value; the fallback stands in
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

    @property
    def listed_iso(self) -> str | None:
        when = self.when
        return when.strftime("%Y-%m-%dT%H:%M:%SZ") if when is not None else None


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


def _in_log_folder(parts: Sequence[str]) -> bool:
    """A folder that holds pulled PX4 logs: a flight's ``px4/`` or ``px4-only/``."""
    return PX4_DIRECTORY in parts or (bool(parts) and parts[0] == PX4_ONLY_DIRECTORY)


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
        if not _in_log_folder(Path(directory).relative_to(root).parts):
            continue
        for name in files:
            if name.endswith(".ulg" + PART_SUFFIX) or name.endswith(".ulg" + PART_SUFFIX + CANCELLED_SUFFIX):
                found.append(Path(directory) / name)
    return found


def _ledger_rows(profile_root: Path) -> list[dict]:
    try:
        lines = (Path(profile_root) / LEDGER_FILE).read_text(encoding="utf-8").splitlines()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []
    rows: list[dict] = []
    for line in lines:
        try:
            row = json.loads(line)
            key = (str(row["file"]), int(row["size"]))
            if row.get("removed"):
                # A torn copy was deleted: the log is on PX4 only again.
                rows = [kept for kept in rows if (kept["file"], kept["size"]) != key]
                continue
            rows.append({"file": key[0], "size": key[1],
                         "staged_as": str(row.get("staged_as") or row["file"]),
                         "flight_id": row.get("flight_id"), "px4_only": bool(row.get("px4_only"))})
        except (ValueError, KeyError, TypeError, AttributeError):
            continue
    return rows


def read_ledger(profile_root: Path) -> set[tuple[str, int]]:
    """(PX4's listed name, size) of every log pulled into the profile's tree."""
    return {(row["file"], row["size"]) for row in _ledger_rows(profile_root)}


def flight_px4_logs(flight_dir: Path) -> list[dict]:
    """The ``px4_logs`` entries of a flight's ``flight.yaml``."""
    logs = read_flight_yaml(Path(flight_dir)).get("px4_logs") or []
    return [dict(entry) for entry in logs if isinstance(entry, dict) and entry.get("file")]


def _entry_key(entry: dict) -> tuple[str, int] | None:
    try:
        return (str(entry["file"]), int(entry.get("size") or 0))
    except (KeyError, TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return None


def waiting_logs(flight_dir: Path) -> list[dict]:
    """A flight's logs still on PX4 (``on_px4``; ``pending``/``downloading`` of older daemons)."""
    return [entry for entry in flight_px4_logs(flight_dir) if entry.get("state") in WAITING_STATES]


def torn_logs(profile_root: Path) -> list[tuple[Path, tuple[str, int]]]:
    """Staged logs whose file is not the size the ledger noted: (file, ledger key).

    A power loss after an unsynced staging keeps the rename but not the data
    (an empty or short ``.ulg``); PX4 still has the log.
    """
    # A flight's log and a log of no flight are matched only in their own folders.
    sizes: dict[bool, dict[str, dict[int, tuple[str, int]]]] = {False: {}, True: {}}
    for row in _ledger_rows(profile_root):
        sizes[row["px4_only"]].setdefault(Path(row["staged_as"]).name, {})[row["size"]] = (row["file"], row["size"])
    torn = []
    root = Path(profile_root)
    for directory, subdirectories, files in os.walk(root):
        subdirectories[:] = [name for name in subdirectories if name not in _SKIP_DIRECTORIES]
        parts = Path(directory).relative_to(root).parts
        if not _in_log_folder(parts):
            continue
        folder = sizes[parts[0] == PX4_ONLY_DIRECTORY]
        for name in files:
            noted = folder.get(name)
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
    except OSError:  # silent: absent or unreadable; the fallback stands in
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


_ULOG_TYPE_SIZES = {
    "int8_t": 1, "uint8_t": 1, "bool": 1, "char": 1, "int16_t": 2, "uint16_t": 2,
    "int32_t": 4, "uint32_t": 4, "float": 4, "int64_t": 8, "uint64_t": 8, "double": 8,
}
# A flight in a log: PX4's land detector reported not landed, or the commander
# noted a takeoff (set at the takeoff while armed, reset at the disarm).
_FLIGHT_FIELDS = {"vehicle_land_detected": ("landed", "bool"), "vehicle_status": ("takeoff_time", "uint64_t")}
_ULOG_CHUNK = 1 << 20


def _ulog_format(text: str) -> tuple[str, list[tuple[str, str, int]]]:
    """A ULog format message (``name:type field;type[n] field;...``) as (name, [(type, field, count)])."""
    name, _, body = text.partition(":")
    fields = []
    for item in body.split(";"):
        item = item.strip()
        if not item:
            continue
        kind, _, field = item.rpartition(" ")
        count = 1
        if kind.endswith("]") and "[" in kind:
            kind, _, size = kind[:-1].partition("[")
            try:
                count = int(size)
            except ValueError:
                count = 1
        fields.append((kind, field, count))
    return name, fields


def _ulog_field_offset(formats: dict, message: str, field: str, kind: str) -> int | None:
    """Where ``field`` of ``message`` starts in a data message's payload (after the msg id)."""

    def size_of(type_name: str, depth: int = 0) -> int | None:
        if type_name in _ULOG_TYPE_SIZES:
            return _ULOG_TYPE_SIZES[type_name]
        nested = formats.get(type_name)
        if nested is None or depth > 8:
            return None
        total = 0
        for nested_kind, _name, count in nested:
            size = size_of(nested_kind, depth + 1)
            if size is None:
                return None
            total += size * count
        return total

    offset = 0
    for field_kind, name, count in formats.get(message) or []:
        if name == field:
            return offset if field_kind == kind and count == 1 else None
        size = size_of(field_kind)
        if size is None:
            return None
        offset += size * count
    return None


def ulog_flown(path: Path) -> bool | None:
    """Whether a PX4 log (ULog) holds a flight.

    True once ``vehicle_land_detected.landed`` is 0 (PX4's land detector says
    not landed; it starts landed) or ``vehicle_status.takeoff_time`` is not 0
    (the commander noted a takeoff); False when neither happens in the whole
    log; None when the file is not a readable ULog or logs neither topic. Stops
    at the first sign of flight, so a flown log costs little. A log's size is
    no test: a log PX4 kept from boot while the aircraft sat on the bench is as
    large as a flight.
    """
    try:
        with open(path, "rb") as stream:
            header = stream.read(16)
            if len(header) < 16 or header[:7] != _ULOG_MAGIC:
                return None
            formats: dict[str, list[tuple[str, str, int]]] = {}
            watched: dict[int, tuple[int, str]] = {}
            subscribed = False
            buffer = b""
            position = 0
            exhausted = False
            while True:
                if len(buffer) - position < 3 + 0xFFFF and not exhausted:
                    more = stream.read(_ULOG_CHUNK)
                    buffer = buffer[position:] + more
                    position = 0
                    exhausted = not more
                if len(buffer) - position < 3:
                    break
                size, kind = struct.unpack_from("<HB", buffer, position)
                payload = position + 3
                end = payload + size
                if end > len(buffer):
                    if exhausted:
                        break  # a torn last message
                    continue
                if kind == 0x46:  # 'F': a format
                    name, fields = _ulog_format(buffer[payload:end].decode("ascii", "replace"))
                    formats[name] = fields
                elif kind == 0x41 and size >= 4:  # 'A': a subscription (multi id, msg id, name)
                    msg_id = struct.unpack_from("<H", buffer, payload + 1)[0]
                    name = buffer[payload + 3:end].decode("ascii", "replace")
                    if name in _FLIGHT_FIELDS:
                        subscribed = True
                        field, field_kind = _FLIGHT_FIELDS[name]
                        offset = _ulog_field_offset(formats, name, field, field_kind)
                        if offset is not None:
                            watched[msg_id] = (offset, field_kind)
                elif kind == 0x44 and watched and size >= 2:  # 'D': data
                    found = watched.get(struct.unpack_from("<H", buffer, payload)[0])
                    if found is not None:
                        offset, field_kind = found
                        at = payload + 2 + offset
                        width = _ULOG_TYPE_SIZES[field_kind]
                        if at + width <= end:
                            if field_kind == "bool":
                                if buffer[at] == 0:
                                    return True
                            elif struct.unpack_from("<Q", buffer, at)[0] != 0:
                                return True
                position = end
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None
    return False if subscribed and watched else None


# -- PX4 logs by name (--px4-log) ---------------------------------------------------------


class Px4LogSelectionError(ValueError):
    """A selector names no closed PX4 log, or more than one."""


def _iso_time(value: Any) -> str | None:
    text = str(value or "").strip()
    if text.endswith(".ulg"):
        text = text[:-4]
    for pattern in ("%Y-%m-%d_%H-%M-%SZ", "%Y-%m-%d_%H-%M-%S"):
        try:
            return datetime.strptime(text, pattern).replace(tzinfo=timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        except ValueError:  # silent: not a valid value; the fallback stands in
            pass
    when = parse_iso8601(text.replace(" ", "T", 1))
    return when.strftime("%Y-%m-%dT%H:%M:%SZ") if when is not None else None


def parse_selectors(raw: Any) -> list[dict]:
    """``--px4-log`` selectors as dicts: ``{"kind": "latest"}``, ``{"kind": "latest_flown"}``,
    ``{"kind": "id", "id": n}``, ``{"kind": "time", "time": ISO, "tolerance_seconds": s}``.

    Accepts those dicts or the strings ``latest``, ``latest-flown``, a log id and
    a UTC time (ISO 8601 or ``YYYY-MM-DD_HH-MM-SSZ[.ulg]``). Raises ValueError.
    """
    if raw is None:
        return []
    if not isinstance(raw, (list, tuple)):
        raise ValueError("px4_logs must be a list of PX4 log selectors")
    selectors = []
    for item in raw:
        if isinstance(item, str):
            text = item.strip()
            if text.replace("-", "_") in ("latest", "latest_flown"):
                item = {"kind": text.replace("-", "_")}
            elif text.isdigit():
                item = {"kind": "id", "id": int(text)}
            else:
                item = {"kind": "time", "time": text}
        if not isinstance(item, dict):
            raise ValueError(f"not a PX4 log selector: {item!r}")
        kind = str(item.get("kind") or "").replace("-", "_")
        if kind in ("latest", "latest_flown"):
            selector: dict = {"kind": kind}
        elif kind == "id":
            try:
                log_id = int(item.get("id"))
            except (TypeError, ValueError):
                raise ValueError(f"a PX4 log id must be a number, not {item.get('id')!r}") from None
            if log_id < 0:
                raise ValueError(f"a PX4 log id is not negative: {log_id}")
            selector = {"kind": "id", "id": log_id}
        elif kind == "time":
            when = _iso_time(item.get("time"))
            if when is None:
                raise ValueError(f"not a UTC time: {item.get('time')!r} (YYYY-MM-DDTHH:MM:SSZ)")
            try:
                tolerance = float(item.get("tolerance_seconds", TIME_TOLERANCE_SECONDS))
            except (TypeError, ValueError):
                raise ValueError(f"not a tolerance in seconds: {item.get('tolerance_seconds')!r}") from None
            if not 0 <= tolerance <= 7 * 24 * 3600:
                raise ValueError(f"the tolerance must be between 0 s and a week, not {tolerance:g} s")
            selector = {"kind": "time", "time": when, "tolerance_seconds": tolerance}
        else:
            raise ValueError(f"not a PX4 log selector: {item!r} (latest, latest-flown, <id> or <UTC time>)")
        if selector not in selectors:
            selectors.append(selector)
    return selectors


def selector_label(selector: dict) -> str:
    kind = selector.get("kind")
    if kind == "id":
        return f"id {selector.get('id')}"
    if kind == "time":
        return f"time {selector.get('time')}"
    return str(kind or "?").replace("_", "-")


def _describe_entry(entry: Px4LogEntry) -> str:
    return f"id {entry.id} ({entry.listed_iso or 'undated'}, {entry.size / 1e6:.1f} MB)"


def select_entry(selector: dict, closed: Iterable[Px4LogEntry], listed: Iterable[Px4LogEntry]) -> Px4LogEntry:
    """The closed log a ``latest``, ``id`` or ``time`` selector names; Px4LogSelectionError otherwise."""
    closed = sorted(closed, key=chronological)
    listed = list(listed)
    label = selector_label(selector)
    kind = selector.get("kind")
    if kind == "latest":
        if not closed:
            raise Px4LogSelectionError("--px4-log latest: PX4 lists no closed log")
        return closed[-1]
    if kind == "id":
        matches = [entry for entry in listed if entry.id == selector.get("id")]
        if not matches:
            ids = sorted(entry.id for entry in listed)
            raise Px4LogSelectionError(
                f"--px4-log {label}: PX4 lists no log with that id"
                + (f" (ids {ids[0]} to {ids[-1]}; 'iii flight-data px4-logs' lists them)" if ids else " (PX4 lists no log)"))
        entry = matches[0]
        if entry not in closed:
            raise Px4LogSelectionError(f"--px4-log {label}: PX4 is still writing that log (it closes at the next disarm)")
        return entry
    if kind == "time":
        target = parse_iso8601(selector.get("time"))
        tolerance = float(selector.get("tolerance_seconds", TIME_TOLERANCE_SECONDS))
        dated = [(abs((entry.when - target).total_seconds()), entry) for entry in closed if entry.when is not None]
        dated.sort(key=lambda item: (item[0], -item[1].id))
        within = [(distance, entry) for distance, entry in dated if distance <= tolerance]
        if not within:
            nearest = f"; the nearest closed at {dated[0][1].listed_iso} ({dated[0][0]:.0f} s off)" if dated else ""
            raise Px4LogSelectionError(
                f"--px4-log {label}: no PX4 log closed within {tolerance:g} s of it{nearest}")
        if len(within) == 1 or (within[0][0] <= EXACT_SECONDS < within[1][0]):
            return within[0][1]
        raise Px4LogSelectionError(
            f"--px4-log {label} is ambiguous: {len(within)} PX4 logs closed within {tolerance:g} s of it ("
            + ", ".join(f"{_describe_entry(entry)}, {distance:.0f} s off" for distance, entry in within)
            + "); name one by id ('iii flight-data px4-logs' lists them)")
    raise Px4LogSelectionError(f"--px4-log {label}: not a selector this daemon knows")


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




# -- PX4's log rotation -----------------------------------------------------------------


def _listed_date(entry: dict) -> Any:
    when = parse_iso8601(entry.get("listed"))
    if when is None:
        name = Path(str(entry.get("file") or "")).name
        try:
            when = datetime.strptime(name[:20], "%Y-%m-%d_%H-%M-%SZ").replace(tzinfo=timezone.utc)
        except ValueError:  # silent: not a valid value; the fallback stands in
            return None
    return when.date()


def rotation_risk(
    listed: Iterable[Px4LogEntry],
    waiting: Iterable[tuple[str, dict]],
    *,
    dirs_max: int | None,
    free_bytes: int | None,
    total_bytes: int | None,
) -> tuple[list[dict], str | None]:
    """The logs still on PX4 that PX4's next boots may delete, and why.

    PX4's logger deletes its oldest log folders (one per UTC day) at boot
    while there are more than ``SDLOG_DIRS_MAX`` (0: no limit) or less than
    ``PX4_MIN_FREE_BYTES`` (at most 10 % of the card) free. A new day adds a
    folder, and the next flight writes about as much as the largest log so
    far, so both count against the limits.
    """
    listed = list(listed)
    by_date: dict[Any, int] = {}
    for entry in listed:
        if entry.when is not None:
            by_date[entry.when.date()] = by_date.get(entry.when.date(), 0) + entry.size
    dates = sorted(by_date)
    doomed: set[Any] = set()
    reasons = []
    if dirs_max and dirs_max > 0:
        excess = len(dates) + 1 - dirs_max
        if excess > 0:
            doomed.update(dates[:excess])
            reasons.append(f"SDLOG_DIRS_MAX is {dirs_max} and PX4 holds {len(dates)} day folder(s)")
    if free_bytes is not None:
        threshold = PX4_MIN_FREE_BYTES
        if total_bytes:
            threshold = min(threshold, total_bytes // 10)
        margin = max((entry.size for entry in listed), default=0)
        deficit = threshold + margin - free_bytes
        if deficit > 0:
            freed = 0
            for day in dates:
                if freed >= deficit:
                    break
                doomed.add(day)
                freed += by_date[day]
            reasons.append(f"PX4's SD card has {free_bytes / 1e6:.0f} MB free")
    at_risk = []
    for flight_id, entry in waiting:
        day = _listed_date(entry)
        if day is not None and day in doomed:
            at_risk.append({"flight_id": flight_id, "file": entry.get("file"), "size": entry.get("size")})
    if not at_risk:
        return [], None
    flights = sorted({item["flight_id"] for item in at_risk})
    detail = (
        f"{len(at_risk)} PX4 log(s) still on PX4 may be deleted at PX4's next boot "
        f"({'; '.join(reasons)}): flight(s) {', '.join(flights)}; pull them with "
        "'iii flight-data pull --all'"
    )
    return at_risk, detail


async def _storage_information(system: Any) -> dict | None:
    """PX4's ``STORAGE_INFORMATION`` (SD card size and free space, MiB)."""
    from mavsdk.mavlink_direct import MavlinkMessage

    direct = system.mavlink_direct

    async def first() -> dict:
        async for message in direct.message("STORAGE_INFORMATION"):
            fields = json.loads(message.fields_json)
            if int(fields.get("storage_id", 1) or 1) == 1:
                return fields
        return {}

    waiter = asyncio.ensure_future(first())
    try:
        await asyncio.sleep(0.2)  # the subscription reaches mavsdk_server first
        command = {
            "target_system": 1, "target_component": 1, "command": 512, "confirmation": 0,
            # MAV_CMD_REQUEST_MESSAGE(STORAGE_INFORMATION, every storage)
            "param1": 261.0, "param2": 0.0, "param3": 0.0, "param4": 0.0,
            "param5": 0.0, "param6": 0.0, "param7": 0.0,
        }
        await direct.send_message(MavlinkMessage("COMMAND_LONG", 0, 0, 1, 1, json.dumps(command)))
        return await waiter
    finally:
        if not waiter.done():
            waiter.cancel()
            await asyncio.gather(waiter, return_exceptions=True)


async def read_sd_card(system: Any, timeout_s: float = SD_CARD_TIMEOUT_SECONDS) -> dict:
    """``SDLOG_DIRS_MAX`` and the SD card's size and free space; None where unreadable."""
    info: dict[str, Any] = {"dirs_max": None, "free_bytes": None, "total_bytes": None, "error": None}
    errors = []
    try:
        info["dirs_max"] = int(await asyncio.wait_for(system.param.get_param_int("SDLOG_DIRS_MAX"), timeout_s))
    except Exception as exc:
        errors.append(f"SDLOG_DIRS_MAX: {type(exc).__name__}: {exc}")
    try:
        fields = await asyncio.wait_for(_storage_information(system), timeout_s)
        if fields and float(fields.get("total_capacity") or 0) > 0:
            info["total_bytes"] = int(float(fields["total_capacity"]) * 1024 * 1024)
            info["free_bytes"] = int(float(fields.get("available_capacity") or 0) * 1024 * 1024)
        else:
            errors.append("PX4 reports no SD card")
    except Exception as exc:
        errors.append(f"free space: {type(exc).__name__ if not str(exc) else exc}")
    info["error"] = "; ".join(errors) or None
    return info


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
    """Stop the current job: armed, gate closed, cancelled, link lost or stopping."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


class _Stop(Exception):
    """The download request has ended (its state says why)."""

    def __init__(self, reason: str, *, interrupted: bool = False):
        super().__init__(reason)
        self.reason = reason
        self.interrupted = interrupted


@dataclass(frozen=True)
class _Target:
    path: Path
    flight_id: str | None
    # The flight's px4_logs entry (its listed name) while on PX4.
    listed_as: str | None = None
    # A log of no flight: ``<profile>/px4-only/<listed time>Z.ulg``, kept under its listed name.
    px4_only: bool = False

    @property
    def file(self) -> str:
        # Relative to the px4/ folder.
        parent = self.path.parent
        return f"{UNDATED_DIRECTORY}/{self.path.name}" if parent.name == UNDATED_DIRECTORY else self.path.name


@dataclass
class _Retry:
    """A listing (``kind`` "listing") or SD card read ("sd_card") tried again after a failure."""

    kind: str
    reason: str
    tries: int = 0
    due: float = 0.0  # monotonic time of the next try
    error: str | None = None

    @property
    def what(self) -> str:
        return "listing PX4's logs" if self.kind == "listing" else "reading PX4's SD card"


def _describe(exc: BaseException) -> str:
    text = str(exc)
    return f"{type(exc).__name__}: {text}" if text else type(exc).__name__


class NoArmingLock:
    """No arming authority to hold PX4 from arming: every download is refused."""

    def ready(self) -> str | None:
        return "no arming lock is wired into the system daemon"

    def engage(self) -> str | None:
        return "no arming lock is wired into the system daemon"

    def held(self) -> str | None:
        return "no arming lock"

    def release(self, *, wait: bool = True) -> None:
        return None

    def status(self) -> dict:
        return {"engaged": False, "acknowledged": False, "detail": "not available"}


class Px4LogDownloader:
    """Lists PX4's logs into flights and downloads them on request, on its own thread.

    ``gate()``, ``flights()``, ``profile_root()`` and ``vehicle_refusal()`` are
    called from the worker thread (and ``vehicle_refusal()`` and ``gate()``
    also from ``request_download``) and must not wait on the link
    (``Px4Link.run``) themselves.
    """

    def __init__(
        self,
        link: Any,
        *,
        profile_root: Callable[[], Path],
        flights: Callable[[], list[Any]],
        on_event: Callable[[str, str | None, dict], None] | None = None,
        gate: Callable[[], bool | str],
        vehicle_refusal: Callable[[], str | None] = lambda: None,
        arming_lock: Any = None,
        sd_card: Callable[[Any], Any] | None = read_sd_card,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
        enabled: bool = True,
        poll_s: float = POLL_SECONDS,
        stable_s: float = STABLE_SECONDS,
        stable_checks: int = STABLE_CHECKS,
        list_timeout_s: float = LIST_TIMEOUT_SECONDS,
        listing_retry_s: Sequence[float] = LISTING_RETRY_SECONDS,
        drain_quiet_s: float = DRAIN_QUIET_SECONDS,
        drain_stall_s: float = DRAIN_STALL_SECONDS,
        min_download_rate_bps: float = MIN_DOWNLOAD_RATE_BPS,
        download_timeout_margin_s: float = DOWNLOAD_TIMEOUT_MARGIN_SECONDS,
        latest_flown_max_candidates: int = LATEST_FLOWN_MAX_CANDIDATES,
        flown: Callable[[Path], bool | None] | None = None,
    ):
        self._link = link
        self._profile_root = profile_root
        self._flights = flights
        self._on_event = on_event
        self._gate = gate
        self._vehicle_refusal = vehicle_refusal
        self._arming_lock = arming_lock if arming_lock is not None else NoArmingLock()
        self._sd_card_reader = sd_card
        self._clock = clock
        self._monotonic = monotonic
        self.enabled = enabled
        self._poll = poll_s
        self._stable = stable_s
        self._stable_checks = max(1, stable_checks)
        self._list_timeout = list_timeout_s
        self._retry_delays = tuple(float(delay) for delay in listing_retry_s)
        self._drain_quiet = drain_quiet_s
        self._drain_stall = drain_stall_s
        self._min_rate = min_download_rate_bps
        self._timeout_margin = download_timeout_margin_s
        self._latest_flown_max = max(1, int(latest_flown_max_candidates))
        self._flown = flown if flown is not None else ulog_flown

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._request_ids = itertools.count(1)
        # Requests (set by the daemon's threads).
        self._listing_owed: str | None = "start" if enabled else None
        self._cancel_reason: str | None = None
        self._request: dict | None = None  # the running or last download request
        # The worker's state.
        self._state = "idle" if enabled else "disabled"
        self._detail = "waiting for the PX4 link" if enabled else "PX4 log downloads are disabled"
        self._file: str | None = None
        self._flight_id: str | None = None
        self._size: int | None = None
        self._progress: float | None = None
        self._started: float | None = None
        self._summary: dict[str, Any] = {
            "pending_count": None, "pending_bytes": None, "missing_count": None, "unattributed_count": None,
        }
        self._sd_card: dict[str, Any] | None = None
        self._at_risk: list[dict] = []
        self._warning: str | None = None
        self._last_listed_at: str | None = None
        self._last_pulled: dict | None = None
        self._last_error: str | None = None
        self._lock_engaged = False
        self._was_connected = False
        # The link's connection (``connected_since``) seen by the worker, and
        # the one the last successful listing ran on.
        self._connection: float | None = None
        self._listed_connection: float | None = None
        self._retry: _Retry | None = None  # a failed listing or SD card read due again
        # The last listing (listed, still on PX4, newly noted): an SD card retry
        # judges PX4's rotation on it.
        self._last_listing: tuple[list, list, int] | None = None
        # The last listing's closed logs (name and size held still).
        self._last_closed: set[Px4LogEntry] = set()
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
        self._release_lock(wait=False)

    # -- requests ------------------------------------------------------------------

    def request_listing(self, reason: str = "cut") -> None:
        """List PX4's logs soon: note new ones in their flights, mark vanished ones missing."""
        if not self.enabled:
            return
        with self._lock:
            self._listing_owed = reason or "requested"
        self._wake.set()

    def list_unless_listed(self, reason: str) -> bool:
        """List PX4's logs unless a listing succeeded since the link last connected.

        Nothing is requested while a listing is owed, running or due again
        (its tries are under way). True when a listing was requested.
        """
        if not self.enabled:
            return False
        since = self._connected_since()
        with self._lock:
            if self._listing_owed is not None or self._state == "listing":
                return False
            if self._retry is not None and self._retry.kind == "listing":
                return False
            if since is not None and since == self._listed_connection:
                return False
            self._listing_owed = reason or "requested"
        self._wake.set()
        return True

    def request_download(
        self, flight_ids: Sequence[str], px4_logs: Sequence[Any] | None = None, *, list_logs: bool = False,
    ) -> dict:
        """Download the logs still on PX4 of ``flight_ids`` (in that order) and the logs ``px4_logs`` names.

        ``px4_logs``: selectors (``parse_selectors``) naming PX4 logs, also of
        no flight. ``list_logs``: only list PX4's logs into the request
        (``listed``); nothing is downloaded. Returns ``{"ok": True, "request":
        {...}}`` or ``{"ok": False, "code", "error"}`` at once; the worker
        reports progress in ``status()['request']``.
        """
        flight_ids = [str(flight_id) for flight_id in flight_ids if flight_id]
        kind = "list" if list_logs else "download"
        if not self.enabled:
            return {"ok": False, "code": PX4_LOG_DOWNLOAD_REFUSED, "error": "PX4 log downloads are disabled"}
        try:
            selectors = [] if list_logs else parse_selectors(px4_logs)
        except ValueError as exc:
            return {"ok": False, "code": PX4_LOG_SELECTION_FAILED, "error": str(exc)}
        if kind == "download" and not flight_ids and not selectors:
            return {"ok": False, "code": PX4_LOG_DOWNLOAD_REFUSED, "error": "no flight to download PX4 logs for"}
        with self._lock:
            running = self._request if self._request and self._request["state"] in ("queued", "running") else None
        if running is not None:
            if (running.get("kind", "download") == kind and running["flights"] == flight_ids
                    and (running.get("px4_logs") or []) == selectors):
                return {"ok": True, "request": dict(running), "already_running": True}
            what = ("a listing of PX4's logs" if running.get("kind") == "list" else
                    "flights " + ", ".join(running["flights"]) if running["flights"] else
                    "PX4 logs " + ", ".join(selector_label(item) for item in running.get("px4_logs") or []))
            return {
                "ok": False,
                "code": PX4_LOG_DOWNLOAD_BUSY,
                "error": f"another PX4 log download is running (request {running['id']}, {what}); "
                "wait for it ('iii flight-data status')",
                "request": dict(running),
            }
        if list_logs:
            closed = self._closed_state()
            refusal = None if closed is None else closed[1]
            code = PX4_LOG_DOWNLOAD_REFUSED
        else:
            refusal, code = self._refusal(), PX4_LOG_DOWNLOAD_REFUSED
            if refusal is None:
                # No download may start without the arming lock: refused at once
                # when III's arming authority does not run (III not booted) or is
                # not registered with PX4.
                try:
                    refusal = getattr(self._arming_lock, "ready", lambda: None)()
                except Exception as exc:
                    refusal = f"the arming lock could not be checked: {exc}"
                code = PX4_LOG_ARMING_CHECK_NOT_RUNNING
        if refusal is not None:
            return {"ok": False, "code": code, "error": refusal}
        request = {
            "id": f"{int(self._clock())}-{next(self._request_ids)}",
            "kind": kind,
            "flights": flight_ids,
            "px4_logs": selectors,
            "profile": self._root().name,
            "state": "queued",
            "detail": "queued",
            "files": [],
            "done": 0,
            "total": None,
            "error": None,
            "code": None,
            # True when it ended before pulling anything because the vehicle
            # or the arming lock forbade downloads (as an up-front refusal).
            "refused": False,
            "started_at": self._now_iso(),
            "finished_at": None,
        }
        if list_logs:
            request["listed"] = None
        with self._lock:
            self._request = request
        self._wake.set()
        return {"ok": True, "request": dict(request)}

    def cancel(self, reason: str = "armed") -> None:
        """Cancel the running download (arming); the request ends."""
        with self._lock:
            self._cancel_reason = reason or "cancelled"
        self._wake.set()

    def _refusal(self) -> str | None:
        """Why no download may start now; None when it may."""
        try:
            connected = bool(self._link.connected)
        except Exception:
            connected = False
        if not connected:
            return "the PX4 link is not connected"
        try:
            vehicle = self._vehicle_refusal()
        except Exception as exc:
            vehicle = f"the vehicle state could not be read: {exc}"
        if vehicle:
            return vehicle
        try:
            verdict = self._gate()
        except Exception as exc:
            return f"the PX4 log download gate failed: {exc}"
        if isinstance(verdict, str):
            return verdict
        if not verdict:
            return "the aircraft is not disarmed"
        return None

    # -- status ----------------------------------------------------------------------

    def status(self) -> dict[str, Any]:
        with self._lock:
            progress = self._progress
            eta = None
            if self._state == "downloading" and progress is not None and progress > 0 and self._started is not None:
                elapsed = self._monotonic() - self._started
                eta = max(0.0, elapsed * (1.0 - progress) / progress)
            request = dict(self._request) if self._request else None
            if request is not None:
                request["files"] = [dict(item) for item in request.get("files") or []]
                if request.get("listed") is not None:
                    request["listed"] = [dict(item) for item in request["listed"]]
            # A listing request downloads nothing: it blocks nothing either.
            blocking = self._lock_engaged or bool(self._drains) or bool(
                request and request["state"] in ("queued", "running") and request.get("kind") != "list"
            )
            status = {
                "state": self._state,
                "blocking": blocking,
                "file": self._file,
                "flight_id": self._flight_id,
                "size_bytes": self._size,
                "progress": progress,
                "eta_seconds": None if eta is None else round(eta, 1),
                **self._summary,
                "request": request,
                "sd_card": dict(self._sd_card) if self._sd_card else None,
                "at_risk": [dict(item) for item in self._at_risk],
                "warning": self._warning,
                "last_listed_at": self._last_listed_at,
                "last_pulled": dict(self._last_pulled) if self._last_pulled else None,
                "last_error": self._last_error,
                "detail": self._detail,
            }
        try:
            status["arming_lock"] = self._arming_lock.status()
        except Exception as exc:
            status["arming_lock"] = {"engaged": False, "acknowledged": False, "detail": str(exc)}
        return status

    # -- internals: state --------------------------------------------------------------

    def _set(self, state: str, detail: str, *, target: _Target | None = None, size: int | None = None) -> None:
        with self._lock:
            self._state = state
            self._detail = detail
            if state == "downloading":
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
        except Exception:  # silent: reporting never fails its caller
            pass

    def _fail(self, message: str) -> None:
        with self._lock:
            self._last_error = message

    def _now_iso(self) -> str:
        return datetime.fromtimestamp(self._clock(), timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    def _root(self) -> Path:
        return Path(self._profile_root())

    def _update_request(self, **changes: Any) -> None:
        with self._lock:
            if self._request is not None:
                self._request.update(changes)

    def _finish_request(self, state: str, detail: str, error: str | None = None, *, refused: bool = False,
                        code: str | None = None, counted: bool = False) -> None:
        if not counted:
            with self._lock:
                files = list((self._request or {}).get("files") or [])
            if any(item.get("state") == "pulled" and not item.get("already") for item in files):
                # Logs were pulled: the counts are fresh before the request
                # reports its end, for a client that reads them then.
                self._refresh_summary()
        with self._lock:
            request = self._request
            if request is None or request["state"] not in ("queued", "running"):
                return
            if refused and any(item.get("state") == "pulled" and not item.get("already")
                               for item in request.get("files") or []):
                refused = False  # stopped part-way: some logs were pulled
            request.update(state=state, detail=detail, error=error, refused=refused,
                           finished_at=self._now_iso())
            if code is not None:
                request["code"] = code

    def _release_lock(self, *, wait: bool = True) -> None:
        with self._lock:
            engaged = self._lock_engaged
            self._lock_engaged = False
        if engaged:
            try:
                self._arming_lock.release(wait=wait)
            except Exception as exc:
                self._fail(f"releasing the arming lock failed: {exc}")

    # -- internals: conditions -----------------------------------------------------------

    def _connected_since(self) -> float | None:
        getter = getattr(self._link, "connected_since", None)
        try:
            return getter() if callable(getter) else None
        except Exception:  # silent: a status read never fails; the fallback stands in
            return None

    def _closed_state(self) -> tuple[str, str] | None:
        """Why PX4 may not be listed or downloaded from now, as (state, detail); None when allowed."""
        try:
            connected = bool(self._link.connected)
        except Exception:
            connected = False
        if not connected:
            return ("waiting_for_link", "waiting for the PX4 link")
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
        return ("waiting_for_disarm", "PX4's logs are listed and downloaded only while the aircraft is disarmed")

    def _check(self) -> None:
        """Raise ``_Interrupted`` when the current job must stop."""
        if self._stop.is_set():
            raise _Interrupted("the system daemon is stopping")
        with self._lock:
            cancel = self._cancel_reason
            self._cancel_reason = None
        if cancel is not None:
            raise _Interrupted(cancel)
        closed = self._closed_state()
        if closed is not None:
            raise _Interrupted(closed[1])

    def _sleep(self, seconds: float) -> None:
        deadline = self._monotonic() + seconds
        while True:
            self._check()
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
        while not self._stop.is_set():
            try:
                self._step()
            except Exception as exc:  # never let the worker die
                self._fail(f"PX4 log work failed: {exc}")
                self._finish_request("failed", "failed", f"PX4 log work failed: {exc}")
                self._set("idle", "PX4 log work failed; retried shortly")
                self._stop.wait(max(self._poll, 1.0))
                continue
            self._wake.wait(self._poll)
            self._wake.clear()
        self._set("idle", "stopped")

    def _step(self) -> None:
        self._drain_tick()
        with self._lock:
            # A cancel with nothing running only ends a queued request.
            cancelled = self._cancel_reason
            self._cancel_reason = None
            request = self._request if self._request and self._request["state"] in ("queued", "running") else None
            listing = self._listing_owed
        if cancelled is not None and request is not None:
            self._finish_request("failed", f"cancelled: {cancelled}", f"cancelled: {cancelled}", refused=True)
            request = None
        try:
            connected = bool(self._link.connected)
        except Exception:
            connected = False
        since = self._connected_since() if connected else None
        if connected and (not self._was_connected or (since is not None and since != self._connection)):
            # PX4 may have rebooted and rotated its logs (a short drop counts too).
            listing = listing or "the PX4 link connected"
            with self._lock:
                self._listing_owed = listing
        self._was_connected = connected
        self._connection = since
        if self._drains:
            names = ", ".join(drain.path.name for drain in self._drains)
            self._set(
                "draining",
                f"PX4 is still sending the cancelled log ({names}); MAVSDK cannot stop a download, "
                "waiting for it to finish (arming stays refused)",
            )
            return
        closed = self._closed_state()
        if closed is not None:
            if request is not None:
                self._finish_request("failed", closed[1], f"not downloaded: {closed[1]}", refused=True)
            self._release_lock()
            self._set(closed[0], closed[1])
            return
        if request is not None:
            if request.get("kind") == "list":
                self._list_request(request)
            else:
                self._download_request(request)
            self._release_lock_when_idle()
            return
        self._release_lock_when_idle()
        with self._lock:
            retry = self._retry
            if listing is not None:
                if self._listing_owed == listing:
                    self._listing_owed = None
                # A new listing starts afresh (it reads the SD card too).
                retry = self._retry = None
            elif retry is not None and self._monotonic() >= retry.due:
                self._retry = None
            else:
                retry = None
        if listing is not None:
            self._attempt(_Retry("listing", listing))
        elif retry is not None:
            self._attempt(retry)
        elif self._state not in ("idle",):
            self._set("idle", self._idle_detail())

    def _attempt(self, retry: _Retry) -> None:
        """One try of a listing or SD card read; a failure is tried again later, never here."""
        retry.tries += 1
        try:
            if retry.kind == "listing":
                self._listing_job(retry.reason)
            else:
                self._sd_card_job()
        except _Interrupted as interrupted:
            # Not a failed try: the gate closed (armed, link lost, ...); tried
            # again as soon as it opens, unless a new request comes first.
            retry.tries -= 1
            retry.due = 0.0
            with self._lock:
                if self._listing_owed is None and self._retry is None:
                    self._retry = retry
            self._set("idle", f"{retry.what} interrupted: {interrupted.reason}")
            return
        except Exception as exc:
            self._failed_try(retry, _describe(exc))
            return
        self._succeeded(retry)

    def _failed_try(self, retry: _Retry, error: str) -> None:
        total = len(self._retry_delays) + 1
        retry.error = error
        if retry.tries < total:
            delay = self._retry_delays[retry.tries - 1]
            retry.due = self._monotonic() + delay
            with self._lock:
                if self._listing_owed is None and self._retry is None:
                    self._retry = retry
            LOGGER.warning(f"{retry.what} ({retry.reason}) failed, try {retry.tries}/{total}: {error}; "
                           f"trying again in {delay:g} s")
            self._set("idle", f"{retry.what} failed (try {retry.tries}/{total}): {error}; "
                              f"trying again in {delay:g} s")
            return
        LOGGER.warning(f"{retry.what} ({retry.reason}) failed after {retry.tries} tries: {error}; "
                       "tried again at the next cut, link connect or pull")
        fields = {"reason": retry.reason, "result": "failed", "tries": retry.tries, "error": error}
        if retry.kind == "listing":
            self._fail(f"listing PX4's logs failed after {retry.tries} tries: {error}")
            self._emit("px4_log_listing", None, fields)
            self._set("idle", f"listing PX4's logs failed after {retry.tries} tries: {error}")
        else:
            self._emit("px4_sd_card", None, fields)
            self._set("idle", self._idle_detail())

    def _succeeded(self, retry: _Retry) -> None:
        on_try = f" on try {retry.tries}" if retry.tries > 1 else ""
        if retry.kind == "sd_card":
            LOGGER.info(f"PX4's SD card read ({retry.reason}){on_try}")
            self._emit("px4_sd_card", None, {"reason": retry.reason, "result": "read", "tries": retry.tries})
            self._set("idle", self._idle_detail())
            return
        with self._lock:
            sd_error = (self._sd_card or {}).get("error") if self._sd_card_reader is not None else None
        listed, _still, new = self._last_listing or ([], [], 0)
        LOGGER.info(f"PX4's logs listed ({retry.reason}){on_try}: {len(listed)} on PX4, {new} new"
                    + (f"; SD card: {sd_error}" if sd_error else ""))
        fields: dict[str, Any] = {"reason": retry.reason, "result": "listed", "tries": retry.tries,
                                  "logs": len(listed), "new": new}
        if sd_error:
            fields["sd_card_error"] = sd_error
        self._emit("px4_log_listing", None, fields)
        self._set("idle", self._idle_detail())
        if sd_error:
            # The listing's own read was the first try.
            self._failed_try(_Retry("sd_card", retry.reason, tries=1), sd_error)

    def _release_lock_when_idle(self) -> None:
        with self._lock:
            running = bool(self._request and self._request["state"] in ("queued", "running"))
        if not running and not self._drains:
            self._release_lock()

    def _idle_detail(self) -> str:
        pending = self._summary.get("pending_count")
        if pending:
            return f"{pending} PX4 log(s) on PX4 not pulled yet; 'iii flight-data pull' downloads them"
        if pending == 0:
            return "every PX4 log of the flights is pulled"
        return "PX4's logs not listed yet"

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
        """Logs pulled under PX4's listed (last-written) name get their creation name."""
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

    # -- listing --------------------------------------------------------------------------

    def _list(self) -> dict[Px4LogEntry, Any]:
        self._check()

        async def get_entries(system: Any) -> list:
            return list(await system.log_files.get_entries())

        try:
            raw = self._link.run(get_entries, self._list_timeout)
        except Px4LinkUnavailable as exc:
            raise _Interrupted(str(exc)) from exc
        return {Px4LogEntry.from_mavsdk(entry): entry for entry in raw}

    def _closed_entries(self) -> tuple[dict[Px4LogEntry, Any], dict[Px4LogEntry, Any]]:
        """PX4's logs whose name and size held still across two listings, and all listed."""
        previous = self._list()
        current = previous
        for check in range(self._stable_checks):
            self._sleep(self._stable)
            current = self._list()
            if not current or max(current, key=chronological) in previous:
                break
            if check + 1 < self._stable_checks:
                # The newest log is still growing (or a new one appeared); look again.
                previous = current
        closed = {entry: raw for entry, raw in current.items() if entry in previous}
        return closed, current

    def _staged(self) -> set[tuple[str, int]]:
        root = self._root()
        self._discard_torn(root)
        return read_ledger(root)

    def _discard_torn(self, root: Path) -> None:
        """Delete torn pulled logs; the ledger notes it and their flight lists them on PX4 again."""
        for path, key in torn_logs(root):
            try:
                found_size = path.stat().st_size
                path.unlink()
            except FileNotFoundError:
                continue
            except OSError as exc:
                self._fail(f"cannot delete the torn PX4 log {path}: {exc}")
                continue
            fsync_directory(path.parent)
            _append_ledger(root, {"file": key[0], "size": key[1], "removed": True, "at": self._now_iso(),
                                  "reason": "torn"})
            if path.parent == px4_only_dir(root):
                # A log of no flight: PX4 still has it; a pull names it again.
                LOGGER.warning(f"{PX4_ONLY_DIRECTORY}/{path.name} was torn ({found_size} of {key[1]} bytes); "
                               "deleted")
                self._emit("px4_log_torn", None, {"file": path.name, "size": key[1], "found_size": found_size,
                                                  "listed_as": key[0], "px4_only": True})
                continue
            px4_dir = next((p for p in path.parents if p.name == PX4_DIRECTORY), path.parent)
            flight_dir = px4_dir.parent
            flight_id = None if flight_dir.name == UNKNOWN_DIRECTORY else flight_dir.name
            listed = _listed_time_of(key[0])
            self._emit("px4_log_torn", flight_id, {
                "file": str(path.relative_to(px4_dir)), "size": key[1], "found_size": found_size,
                "listed_as": key[0], **({"listed": listed} if listed else {}),
            })

    def _known(self, spans: Iterable[Any]) -> tuple[set[tuple[str, int]], list[tuple[str, dict]]]:
        """Every log a flight knows (by listed name and size) and the flights' logs still on PX4."""
        known = set(self._staged())
        waiting: list[tuple[str, dict]] = []
        for span in spans:
            for entry in flight_px4_logs(span.path):
                key = _entry_key(entry)
                if key is None:
                    continue
                known.add(key)
                if entry.get("state") in WAITING_STATES:
                    waiting.append((span.id, entry))
        return known, waiting

    def _listing_job(self, reason: str) -> dict[Px4LogEntry, Any]:
        """List PX4's logs; note new ones in their flights and vanished ones as missing."""
        self._set("listing", f"listing PX4's logs ({reason})")
        closed, listed = self._closed_entries()
        spans = flight_spans(self._flights())
        known, waiting = self._known(spans)
        listed_keys = {(entry.file_name, entry.size) for entry in listed}
        unattributed = new = 0
        for entry in sorted(closed, key=chronological):
            if (entry.file_name, entry.size) in known:
                continue
            span = assign_flight(entry, spans)
            if span is None:
                unattributed += 1
                continue
            fields = {"file": entry.file_name, "size": entry.size,
                      "listed": entry.when.strftime("%Y-%m-%dT%H:%M:%SZ") if entry.when else None}
            self._emit("px4_log_listed", span.id, fields)
            new += 1
            waiting.append((span.id, {**fields, "state": ON_PX4}))
        still = []
        for flight_id, entry in waiting:
            key = _entry_key(entry)
            if key is not None and key not in listed_keys:
                self._emit("px4_log_missing", flight_id, {"file": key[0], "size": key[1]})
                continue
            still.append((flight_id, entry))
        missing = sum(
            1 for span in spans for entry in flight_px4_logs(span.path) if entry.get("state") == MISSING
        )
        listed_list = list(listed)
        self._last_listing = (listed_list, still, new)
        self._last_closed = set(closed)
        with self._lock:
            self._summary = {
                "pending_count": len(still),
                "pending_bytes": sum(int(entry.get("size") or 0) for _, entry in still),
                "missing_count": missing,
                "unattributed_count": unattributed,
            }
            self._last_listed_at = self._now_iso()
            self._listed_connection = self._connection
        self._apply_sd_card(self._read_sd_card(), listed_list, still)
        return listed

    def _apply_sd_card(self, sd_card: dict | None, listed: list, still: list) -> None:
        """PX4's SD card and the logs its rotation may delete."""
        at_risk, warning = rotation_risk(
            listed,
            still,
            dirs_max=(sd_card or {}).get("dirs_max"),
            free_bytes=(sd_card or {}).get("free_bytes"),
            total_bytes=(sd_card or {}).get("total_bytes"),
        )
        with self._lock:
            if sd_card is not None:
                self._sd_card = {**sd_card, "log_count": len(listed),
                                 "listed_bytes": sum(entry.size for entry in listed)}
            self._at_risk = at_risk
            self._warning = warning

    def _sd_card_job(self) -> None:
        """Read PX4's SD card again (a failed read after a listing); raise while it fails."""
        self._check()
        if self._sd_card_reader is None or self._last_listing is None:
            return
        listed, still, _new = self._last_listing
        sd_card = self._read_sd_card()
        self._apply_sd_card(sd_card, listed, still)
        if sd_card is not None and sd_card.get("error"):
            raise RuntimeError(sd_card["error"])

    def _read_sd_card(self) -> dict | None:
        if self._sd_card_reader is None:
            return None
        reader = self._sd_card_reader
        try:
            return self._link.run(lambda system: reader(system), SD_CARD_TIMEOUT_SECONDS * 2 + 2)
        except Exception as exc:
            return {"dirs_max": None, "free_bytes": None, "total_bytes": None,
                    "error": f"{type(exc).__name__}: {exc}"}

    # -- the download request -------------------------------------------------------------

    def _download_request(self, request: dict) -> None:
        self._update_request(state="running", detail="listing PX4's logs")
        try:
            listed = self._listing_job("pull")
        except _Interrupted as interrupted:
            self._finish_request("failed", interrupted.reason, f"not downloaded: {interrupted.reason}",
                                 refused=True)
            self._set("idle", interrupted.reason)
            return
        except Exception as exc:
            self._fail(f"listing PX4's logs failed: {exc}")
            self._finish_request("failed", "listing PX4's logs failed", f"listing PX4's logs failed: {exc}")
            self._set("idle", f"listing PX4's logs failed: {exc}")
            return
        closed = {entry: listed.get(entry) for entry in self._last_closed if entry in listed}
        by_key = {(entry.file_name, entry.size): (entry, raw) for entry, raw in listed.items()}
        span_list = flight_spans(self._flights())
        spans = {span.id: span for span in span_list}
        # (entry, raw, target) by request file index; queued in this order.
        planned: list[tuple[int, Px4LogEntry, Any, _Target]] = []
        files: list[dict] = []
        seen: set[tuple[str, int]] = set()
        for flight_id in request["flights"]:
            span = spans.get(flight_id)
            if span is None:
                continue
            for entry in sorted(waiting_logs(span.path), key=lambda item: str(item.get("file"))):
                key = _entry_key(entry)
                if key is None or key not in by_key:
                    continue  # the listing marked it missing
                px4_entry, raw = by_key[key]
                target = _Target(span.path / PX4_DIRECTORY / px4_entry.relative_path, span.id, listed_as=key[0])
                planned.append((len(files), px4_entry, raw, target))
                files.append({"flight_id": span.id, "file": key[0], "size": key[1], "state": "queued"})
                seen.add(key)
        # The logs named by selector (latest-flown is walked after the others).
        walks = []
        try:
            for selector in request.get("px4_logs") or []:
                if selector["kind"] == "latest_flown":
                    walks.append(selector)
                    continue
                entry = select_entry(selector, closed, listed)
                key = (entry.file_name, entry.size)
                if key in seen:
                    for item in files:
                        if (item["file"], item["size"]) == key:
                            item.setdefault("selector", selector_label(selector))
                    continue
                seen.add(key)
                item, target = self._plan(entry, span_list, selector_label(selector))
                if target is not None:
                    planned.append((len(files), entry, listed[entry], target))
                files.append(item)
        except Px4LogSelectionError as exc:
            self._update_request(files=files, total=len(files), done=0)
            self._finish_request("failed", str(exc), str(exc), refused=True, code=PX4_LOG_SELECTION_FAILED)
            self._set("idle", self._idle_detail())
            return
        self._update_request(files=files, total=len(files), done=sum(
            1 for item in files if item["state"] in ("pulled", "failed")))
        if not planned and not walks:
            if files:
                self._finish_request("done", "nothing to download: the named PX4 log(s) are on the host already")
                self._finish_failed_items()
            else:
                self._finish_request("done", "nothing on PX4 to download for these flights")
            return
        try:
            for index, entry, raw, target in planned:
                self._fetch(index, entry, raw, target)
            for selector in walks:
                self._walk_latest_flown(selector, closed, span_list, listed)
        except _Stop as stop:
            if stop.interrupted:
                self._set("idle", stop.reason)
            return
        if not self._drains:
            # Arming is allowed again before the request reports its end: a
            # client that sees it finished (``iii flight-data pull`` ends) may
            # arm at once.
            self._release_lock()
        # Counted before the request reports its end: a client that sees it
        # finished reads the pending counts of after the download.
        self._refresh_summary()
        with self._lock:
            request_files = list((self._request or {}).get("files") or [])
        failed = [item for item in request_files if item.get("state") != "pulled"]
        if failed:
            self._finish_request("failed", f"{len(failed)} of {len(request_files)} PX4 log(s) failed",
                                 "; ".join(f"{item.get('file') or item.get('selector')}: {item.get('error')}"
                                           for item in failed), counted=True)
        else:
            fetched = sum(1 for item in request_files if not item.get("already"))
            detail = f"{fetched} PX4 log(s) pulled"
            if fetched < len(request_files):
                detail += f", {len(request_files) - fetched} on the host already"
            self._finish_request("done", detail, counted=True)
        self._set("idle", self._idle_detail())

    def _finish_failed_items(self) -> None:
        """A request that downloaded nothing still fails when one of its logs could not be named."""
        with self._lock:
            request = self._request
            failed = [item for item in (request or {}).get("files") or [] if item.get("state") == "failed"]
            if request is not None and failed:
                request.update(state="failed", error="; ".join(
                    f"{item.get('file') or item.get('selector')}: {item.get('error')}" for item in failed))

    def _plan(self, entry: Px4LogEntry, spans: list[_Span], selector: str) -> tuple[dict, _Target | None]:
        """The request item for a named PX4 log and where to download it (None: nothing to download)."""
        root = self._root()
        span = assign_flight(entry, spans)
        item: dict[str, Any] = {
            "flight_id": span.id if span is not None else None, "file": entry.file_name, "size": entry.size,
            "id": entry.id, "listed": entry.listed_iso, "selector": selector, "px4_only": span is None,
            "state": "queued",
        }
        if span is not None and span.end is None:
            item.update(state="failed", error=f"it ends in the open flight {span.id}; it is pulled once that "
                                              "flight has closed")
            return item, None
        here = self._on_host(entry, span)
        if here is not None:
            item.update(state="pulled", already=True, pulled_as=here[0])
            return item, None
        if span is not None:
            return item, _Target(span.path / PX4_DIRECTORY / entry.relative_path, span.id, listed_as=entry.file_name)
        return item, _Target(px4_only_dir(root) / entry.file_name, None, px4_only=True)

    def _on_host(self, entry: Px4LogEntry, span: _Span | None) -> tuple[str, Path] | None:
        """Where the host has a PX4 log at PX4's size: (name relative to its folder, path); None if not."""
        candidates: list[tuple[str, Path]] = []
        if span is not None:
            for row in _ledger_rows(self._root()):
                if (row["file"], row["size"]) == (entry.file_name, entry.size) and not row["px4_only"]:
                    candidates.append((row["staged_as"], span.path / PX4_DIRECTORY / row["staged_as"]))
        else:
            candidates.append((entry.file_name, px4_only_dir(self._root()) / entry.file_name))
        for name, path in candidates:
            try:
                if path.stat().st_size == entry.size:
                    return name, path
            except OSError:
                continue
        return None

    def _add_file(self, item: dict) -> int:
        with self._lock:
            request = self._request
            if request is None:
                return -1
            request["files"].append(item)
            request["total"] = len(request["files"])
            request["done"] = sum(1 for entry in request["files"] if entry["state"] in ("pulled", "failed"))
            return len(request["files"]) - 1

    def _fetch(self, index: int, entry: Px4LogEntry, raw: Any, target: _Target) -> str | None:
        """Download one planned log under the arming lock; its pulled name, None when it failed.

        Raises ``_Stop`` once the request has ended (refused, interrupted).
        """
        if not self._engage_lock():
            raise _Stop("the arming lock was not confirmed")
        refusal = None
        try:
            refusal = self._vehicle_refusal()
        except Exception as exc:
            refusal = f"the vehicle state could not be read: {exc}"
        if not refusal:
            refusal = self._arming_lock.held()
            if refusal:
                refusal = f"III's arming authority stopped confirming that PX4 denies arming ({refusal})"
        if refusal:
            self._mark_file(index, "on_px4", refusal)
            self._finish_request("failed", refusal, f"stopped: {refusal}; the rest stays on PX4", refused=True)
            raise _Stop(refusal)
        self._mark_file(index, "downloading")
        where = f"flight {target.flight_id}" if target.flight_id else PX4_ONLY_DIRECTORY
        self._update_request(detail=f"downloading {target.file} into {where}")
        try:
            final = self._download(entry, raw, target)
        except _Interrupted as interrupted:
            self._mark_file(index, "on_px4", f"cancelled: {interrupted.reason}")
            self._finish_request("failed", interrupted.reason, f"stopped: {interrupted.reason}", refused=True)
            raise _Stop(interrupted.reason, interrupted=True) from interrupted
        except Exception as exc:
            self._fail(f"downloading PX4 log {target.file} failed: {exc}")
            self._mark_file(index, "failed", str(exc))
            return None
        self._mark_file(index, "pulled", file=final)
        return final

    def _walk_latest_flown(self, selector: dict, closed: dict, spans: list[_Span], listed: dict) -> None:
        """Walk back from the newest closed log; the first that holds a flight is ``latest-flown``.

        Each candidate is downloaded (or read where the host has it) and
        checked (``ulog_flown``); at most ``latest_flown_max_candidates``.
        """
        label = selector_label(selector)
        candidates = []
        for entry in sorted(closed, key=chronological, reverse=True):
            span = assign_flight(entry, spans)
            if span is None or span.end is not None:  # the open flight's logs wait for it to close
                candidates.append(entry)
        for entry in candidates[:self._latest_flown_max]:
            item, target = self._plan(entry, spans, f"{label} candidate")
            with self._lock:
                existing = next((i for i, known in enumerate((self._request or {}).get("files") or [])
                                 if (known.get("file"), known.get("size")) == (entry.file_name, entry.size)), None)
            index = existing if existing is not None else self._add_file(item)
            if target is not None and (existing is None or self._file_state(index) != "pulled"):
                self._update_request(detail=f"{label}: is {entry.file_name} flown?")
                if self._fetch(index, entry, listed.get(entry), target) is None:
                    continue
            path = self._pulled_path(entry, spans)
            verdict = self._flown(path) if path is not None else None
            with self._lock:
                request = self._request
                if request is not None and 0 <= index < len(request["files"]):
                    request["files"][index]["flown"] = verdict
                    if verdict:
                        request["files"][index]["selector"] = label
            if verdict:
                return
        tried = min(len(candidates), self._latest_flown_max)
        error = (f"none of the newest {tried} closed PX4 log(s) holds a flight (PX4's land detector never "
                 "left landed); name the log by id or time ('iii flight-data px4-logs' lists them)"
                 if tried else "PX4 lists no closed log outside the open flight")
        self._add_file({"flight_id": None, "file": None, "size": None, "selector": label, "state": "failed",
                        "error": error})

    def _file_state(self, index: int) -> str | None:
        with self._lock:
            files = (self._request or {}).get("files") or []
            return files[index].get("state") if 0 <= index < len(files) else None

    def _pulled_path(self, entry: Px4LogEntry, spans: list[_Span]) -> Path | None:
        here = self._on_host(entry, assign_flight(entry, spans))
        return here[1] if here is not None else None

    def _list_request(self, request: dict) -> None:
        """List PX4's logs into the request (``iii flight-data px4-logs``); nothing is downloaded."""
        self._update_request(state="running", detail="listing PX4's logs")
        try:
            listed = self._listing_job("iii flight-data px4-logs")
        except _Interrupted as interrupted:
            self._finish_request("failed", interrupted.reason, f"not listed: {interrupted.reason}", refused=True)
            self._set("idle", interrupted.reason)
            return
        except Exception as exc:
            self._fail(f"listing PX4's logs failed: {exc}")
            self._finish_request("failed", "listing PX4's logs failed", f"listing PX4's logs failed: {exc}")
            self._set("idle", f"listing PX4's logs failed: {exc}")
            return
        rows = self._describe_listing(listed, self._last_closed, flight_spans(self._flights()))
        self._update_request(listed=rows, total=len(rows), done=len(rows))
        self._finish_request("done", f"{len(rows)} PX4 log(s) listed")
        self._set("idle", self._idle_detail())

    def _describe_listing(self, listed: Iterable[Px4LogEntry], closed: set, spans: list[_Span]) -> list[dict]:
        """Every listed log, newest first: id, time, size, its flight (or none), where the host has it."""
        root = self._root()
        states: dict[tuple[str, int], str] = {}
        for span in spans:
            for entry in flight_px4_logs(span.path):
                key = _entry_key(entry)
                if key is not None:
                    states[key] = str(entry.get("state") or "")
        rows = []
        for entry in sorted(listed, key=chronological, reverse=True):
            span = assign_flight(entry, spans)
            here = self._on_host(entry, span)
            host_path = None
            if here is not None:
                try:
                    host_path = str(here[1].relative_to(root))
                except ValueError:
                    host_path = None
            rows.append({
                "id": entry.id, "file": entry.file_name, "size": entry.size, "listed": entry.listed_iso,
                "closed": entry in closed, "flight_id": span.id if span is not None else None,
                "flight_open": bool(span is not None and span.end is None),
                "flight_state": states.get((entry.file_name, entry.size)), "on_host": host_path,
            })
        return rows

    def _refresh_summary(self) -> None:
        """The pending and missing counts from the flights, without listing PX4."""
        try:
            spans = flight_spans(self._flights())
            pending = [entry for span in spans for entry in waiting_logs(span.path)]
            missing = sum(1 for span in spans for entry in flight_px4_logs(span.path) if entry.get("state") == MISSING)
        except Exception as exc:
            self._fail(f"counting the PX4 logs on PX4 failed: {exc}")
            return
        with self._lock:
            self._summary.update(
                pending_count=len(pending),
                pending_bytes=sum(int(entry.get("size") or 0) for entry in pending),
                missing_count=missing,
            )
            still = {(entry.get("file"), entry.get("size")) for entry in pending}
            self._at_risk = [item for item in self._at_risk if (item.get("file"), item.get("size")) in still]
            if not self._at_risk:
                self._warning = None

    def _mark_file(self, index: int, state: str, error: str | None = None, *, file: str | None = None) -> None:
        with self._lock:
            request = self._request
            if request is None or index >= len(request.get("files") or []):
                return
            item = request["files"][index]
            item["state"] = state
            if error:
                item["error"] = error
            if file:
                item["pulled_as"] = file
            request["done"] = sum(1 for entry in request["files"] if entry["state"] in ("pulled", "failed"))

    def _engage_lock(self) -> bool:
        with self._lock:
            engaged = self._lock_engaged
        if engaged:
            return True
        self._set("waiting_for_arming_check", "waiting for III's arming authority to have PX4 deny arming")
        self._update_request(detail="waiting for III's arming authority to have PX4 deny arming")
        try:
            refusal = self._arming_lock.engage()
        except Exception as exc:
            refusal = f"the arming lock failed: {exc}"
        if refusal:
            with contextlib.suppress(Exception):
                self._arming_lock.release(wait=False)
            self._finish_request("failed", refusal, f"not downloaded: {refusal}", refused=True,
                                 code=PX4_LOG_ARMING_CHECK_NOT_CONFIRMED)
            self._set("idle", refusal)
            return False
        with self._lock:
            self._lock_engaged = True
        return True

    # -- one download ---------------------------------------------------------------------

    def _download(self, entry: Px4LogEntry, raw: Any, target: _Target) -> str:
        """Download one log into its flight; the file name it got (relative to px4/)."""
        self._check()
        path = target.path
        part = path.with_name(path.name + PART_SUFFIX)
        path.parent.mkdir(parents=True, exist_ok=True)
        with contextlib.suppress(FileNotFoundError):
            part.unlink()
        self._set(
            "downloading",
            f"downloading PX4 log {target.file} into "
            + (f"flight {target.flight_id}" if target.flight_id else PX4_ONLY_DIRECTORY),
            target=target,
            size=entry.size,
        )
        self._emit("px4_log_download_started", target.flight_id, {"file": target.listed_as or target.file,
                                                                   "size": entry.size})
        started = self._monotonic()
        timeout = self._timeout_margin + entry.size / self._min_rate
        abort = threading.Event()
        try:
            future = self._link.submit(lambda system: self._receive(system, raw, part, abort), timeout)
        except Px4LinkUnavailable as exc:
            self._download_failed(target, entry, f"cancelled: {exc}", cancelled=True)
            raise _Interrupted(str(exc)) from exc
        interrupted: _Interrupted | None = None
        while not future.done():
            try:
                self._check()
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
            self._download_failed(target, entry, f"cancelled: {interrupted.reason}", cancelled=True)
            raise interrupted
        try:
            future.result()
        except (asyncio.TimeoutError, TimeoutError) as exc:
            self._abandon(part, entry, timeout)
            message = f"the download of {target.file} stalled"
            self._download_failed(target, entry, message, cancelled=False)
            raise TimeoutError(message) from exc
        except Px4LinkUnavailable as exc:
            with contextlib.suppress(OSError):
                part.unlink()
            self._download_failed(target, entry, f"cancelled: {exc}", cancelled=True)
            raise _Interrupted(str(exc)) from exc
        except Exception as exc:
            with contextlib.suppress(OSError):
                part.unlink()
            self._download_failed(target, entry, str(exc), cancelled=False)
            raise
        try:
            size = part.stat().st_size
        except OSError:
            size = -1
        if size != entry.size:
            with contextlib.suppress(OSError):
                part.unlink()
            message = f"downloaded {max(size, 0)} bytes of {target.file}, PX4 lists {entry.size}"
            self._download_failed(target, entry, message, cancelled=False)
            raise RuntimeError(message)
        # The Pi loses power at the battery: the data must be on the card
        # before the rename and the ledger say the log is pulled.
        _fsync_file(part)
        # PX4 lists a log with its last-written time; it is named by when
        # it was created (that time minus the log's own span).
        final = path
        if entry.when is not None and not target.px4_only:
            name = created_name(entry, ulog_span_seconds(part))
            final = path.with_name(name)
            counter = 2
            while final != path and final.exists():
                final = path.with_name(f"{Path(name).stem}_{counter}.ulg")
                counter += 1
        os.replace(part, final)
        fsync_directory(final.parent)
        pulled_file = str(Path(target.file).with_name(final.name)) if final != path else target.file
        elapsed = self._monotonic() - started
        at = self._now_iso()
        with contextlib.suppress(OSError):
            # Keyed by PX4's listing (name from the listed time), whatever
            # the log was renamed to.
            row = {"file": entry.file_name, "size": entry.size, "flight_id": target.flight_id, "at": at,
                   "staged_as": pulled_file}
            if target.px4_only:
                row.update(staged_as=f"{PX4_ONLY_DIRECTORY}/{pulled_file}", px4_only=True)
            _append_ledger(self._root(), row)
        with self._lock:
            self._last_pulled = {"file": pulled_file, "flight_id": target.flight_id, "size_bytes": entry.size,
                                 "at": at, **({"px4_only": True} if target.px4_only else {})}
        LOGGER.info(f"PX4 log {entry.file_name} (id {entry.id}) pulled into "
                    + (f"flight {target.flight_id}" if target.flight_id else PX4_ONLY_DIRECTORY)
                    + f" as {pulled_file} in {elapsed:.0f} s")
        self._emit("px4_log_pulled", target.flight_id, {
            "file": pulled_file, "size": entry.size, "seconds": round(elapsed, 1),
            "downloaded_as": target.listed_as or target.file,
            **({"px4_only": True} if target.px4_only else {}),
        })
        return pulled_file

    def _download_failed(self, target: _Target, entry: Px4LogEntry, error: str, *, cancelled: bool) -> None:
        self._emit("px4_log_download_failed", target.flight_id, {
            "file": target.listed_as or target.file, "size": entry.size, "error": error, "cancelled": cancelled,
        })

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


def _listed_time_of(file_name: str) -> str | None:
    """The ISO time of a listed name (``YYYY-MM-DD_HH-MM-SSZ.ulg``)."""
    try:
        when = datetime.strptime(Path(file_name).name[:20], "%Y-%m-%d_%H-%M-%SZ")
    except ValueError:  # silent: not a valid value; the fallback stands in
        return None
    return when.strftime("%Y-%m-%dT%H:%M:%SZ")
