"""One flight's record: ``flight.yaml`` and ``timeline.jsonl`` (docs/flight-data.md).

Everything is written as it happens and survives a power loss:
``flight.yaml`` is replaced atomically (tmp file, fsync, rename, directory
fsync) on every change, and each timeline event is one appended, flushed and
fsynced JSON line. A torn last timeline line (power loss mid-write) is
skipped by ``read_timeline`` and never merges with the next event.

API:

- ``FlightRecord.open(profile_root, *, profile, reason, previous_id=None,
  source="", host=None, now=None) -> FlightRecord``: creates the flight folder
  (``layout.new_flight_dir``), writes ``flight.yaml`` and appends
  ``flight_opened`` (``reason``: ``iii_boot``, ``cut`` or ``daemon_start``).
- ``FlightRecord.attach(path)``: an existing flight, writable (set ``next``,
  stage a PX4 log into an older flight). ``FlightRecord.load(path)``: the same,
  read-only (mutators raise ``RuntimeError``).
- ``.id``, ``.path``, ``.data`` (a copy of flight.yaml), ``.started_at``,
  ``.ended_at``, ``.closed``, ``.flown``, ``.airborne``, ``.rosbag_dir``,
  ``.px4_dir``, ``.logs_dir``, ``.timeline_path``.
- ``.event(name, *, at=None, **fields)``: append one timeline event
  ``{"t": "<ISO UTC, ms>Z", "event": name, **fields}``.
- ``.observe(name, *, at=None, **fields)``: ``event`` plus the bookkeeping the
  event implies (``takeoff`` -> ``note_takeoff``, ``landed`` ->
  ``note_landing``, ``mission_started`` -> ``note_mission``,
  ``custom_operation_started`` -> ``note_custom_operation``). Use it for the
  ``CutPolicy`` decisions.
- ``.update(**fields)``: merge fields into flight.yaml (atomic rewrite).
- ``.note_takeoff(now)``, ``.note_landing(now)``: ``takeoffs``,
  ``airborne_seconds``, ``flown``; ``.note_mission(mission_id)``;
  ``.note_custom_operation()``. These do not write timeline events.
- ``.set_px4_log(file, size, state, *, replaces=None, **extra)``: add or
  update a ``px4_logs`` entry (``on_px4``, ``downloading``, ``pulled``,
  ``missing``; ``extra``: ``listed``, PX4's listed time). Older daemons wrote
  ``pending`` (on PX4) and ``staged`` (pulled).
- ``.set_rosbag(**info)``: merge into ``rosbag``.
- ``.set_next(next_id)``.
- ``.shift_times(shift)``: rewrite ``started_at``, ``ended_at`` and every
  timeline time through ``shift`` (the system clock stepped while the flight
  was open, docs/flight-data.md); ``.relocate(path)``: the folder was renamed
  to ``path`` (its name is the new id).
- ``.close(reason, now, **fields)``: ``ended_at``/``end_reason``, airborne time up to
  now, ``flown: false`` without a takeoff, ``flight_closed`` event. Once.
- ``close_stale_open_flights(profile_root, now, *, keep=None, at_last_event=False) -> list[str]``:
  flights a crash, power loss or daemon restart left open get ``cut_off:
  true`` (``ended_at`` stays absent) and a ``flight_closed``
  (``power_loss_or_crash``) event; their files stay. ``at_last_event``: the
  events are stamped with the flight's last recorded event time (the
  previous boot's), never ``now`` (a stale clock before chrony synchronizes),
  also noted as ``last_event_at``. A flight that never took off and was
  disarmed at its end (``cut_off_kind: ended_by_power_off``) gets an INFO
  ``flight_ended_by_power_off`` event: switching the aircraft off on the
  ground ends it; any other cut-off (``cut_off_kind: cut_off``) gets an
  ``error`` event.
- ``read_timeline(path) -> list[dict]``.
"""

from __future__ import annotations

from datetime import datetime
import json
import os
from pathlib import Path
import socket
from threading import RLock
from typing import Any, Callable

import yaml

from . import layout
from .layout import utc


START_REASONS = ("iii_boot", "cut", "daemon_start", "idle_split", "operator_cut")
END_REASONS = ("cut", "shutdown", "daemon_stop", "idle_split", "operator_cut")
CUT_OFF_REASON = "power_loss_or_crash"
# cut_off_kind: a not flown, disarmed flight ended by switching the aircraft
# off (INFO), or any other cut-off (an armed or flown flight: an error).
ENDED_BY_POWER_OFF = "ended_by_power_off"
CUT_OFF_KIND = "cut_off"
PX4_LOG_STATES = ("on_px4", "downloading", "pulled", "missing")

# flight.yaml key order (docs/flight-data.md).
_KEY_ORDER = layout.FLIGHT_HEAD_KEYS


def event_time(now: datetime) -> str:
    """``2026-12-02T14:02:10.123Z``: timeline times keep milliseconds."""
    moment = utc(now)
    return moment.strftime("%Y-%m-%dT%H:%M:%S.") + f"{moment.microsecond // 1000:03d}Z"


def _json_default(value: Any) -> Any:
    if isinstance(value, datetime):
        return event_time(value)
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, (set, tuple)):
        return list(value)
    return str(value)


def read_timeline(path: Path) -> list[dict]:
    """The events of a ``timeline.jsonl``; torn or broken lines are skipped."""
    events = []
    try:
        text = Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []
    for line in text.splitlines():
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if isinstance(event, dict):
            events.append(event)
    return events


class FlightRecord:
    """``flight.yaml`` and ``timeline.jsonl`` of one flight folder."""

    def __init__(self, path: Path, data: dict, *, writable: bool):
        self._path = Path(path)
        self._data = data
        self._writable = writable
        self._lock = RLock()
        self._airborne_since: datetime | None = None
        self._timeline_checked = False

    # -- construction -----------------------------------------------------

    @classmethod
    def open(
        cls,
        profile_root: Path,
        *,
        profile: str,
        reason: str,
        previous_id: str | None = None,
        source: str = "",
        host: str | None = None,
        now: datetime | None = None,
    ) -> "FlightRecord":
        started = utc(now)
        flight_id, path = layout.new_flight_dir(profile_root, started)
        data = {
            "id": flight_id,
            "profile": profile,
            "host": host if host is not None else socket.gethostname(),
            "source": source or "",
            "started_at": layout.iso8601(started),
            "start_reason": reason,
            "previous": previous_id or None,
            "next": None,
            "flown": None,
            "takeoffs": 0,
            "airborne_seconds": 0.0,
            "missions": [],
            "custom_operations": 0,
            "px4_logs": [],
            "rosbag": None,
        }
        record = cls(path, data, writable=True)
        record._write()
        record.event("flight_opened", at=started, reason=reason, previous=previous_id or None)
        return record

    @classmethod
    def attach(cls, path: Path) -> "FlightRecord":
        path = Path(path)
        data = layout.read_flight_yaml(path)
        data.setdefault("id", path.name)
        return cls(path, data, writable=True)

    @classmethod
    def load(cls, path: Path) -> "FlightRecord":
        path = Path(path)
        data = layout.read_flight_yaml(path)
        data.setdefault("id", path.name)
        return cls(path, data, writable=False)

    # -- reading ----------------------------------------------------------

    @property
    def id(self) -> str:
        return str(self._data.get("id") or self._path.name)

    @property
    def path(self) -> Path:
        return self._path

    @property
    def data(self) -> dict:
        with self._lock:
            return json.loads(json.dumps(self._data, default=_json_default))

    @property
    def started_at(self) -> datetime | None:
        return layout.parse_iso8601(self._data.get("started_at"))

    @property
    def ended_at(self) -> datetime | None:
        return layout.parse_iso8601(self._data.get("ended_at"))

    @property
    def closed(self) -> bool:
        return self._data.get("ended_at") is not None or bool(self._data.get("cut_off"))

    @property
    def flown(self) -> bool | None:
        return self._data.get("flown")

    @property
    def airborne(self) -> bool:
        return self._airborne_since is not None

    @property
    def timeline_path(self) -> Path:
        return self._path / layout.TIMELINE_FILE

    @property
    def rosbag_dir(self) -> Path:
        return self._path / layout.ROSBAG_DIRECTORY

    @property
    def px4_dir(self) -> Path:
        return self._path / layout.PX4_DIRECTORY

    @property
    def logs_dir(self) -> Path:
        return self._path / layout.LOGS_DIRECTORY

    def timeline(self) -> list[dict]:
        return read_timeline(self.timeline_path)

    # -- writing ----------------------------------------------------------

    def _require_writable(self) -> None:
        if not self._writable:
            raise RuntimeError(f"flight {self.id} is loaded read-only")

    def _ordered(self) -> dict:
        ordered = {key: self._data[key] for key in _KEY_ORDER if key in self._data}
        ordered.update({key: value for key, value in self._data.items() if key not in ordered})
        return ordered

    def _write(self) -> None:
        layout.write_atomically(
            self._path / layout.FLIGHT_FILE,
            layout.dump_yaml(self._ordered(), sort_keys=False, default_flow_style=None, width=1000),
        )

    def event(self, name: str, *, at: datetime | None = None, **fields: Any) -> dict:
        self._require_writable()
        entry = {"t": event_time(utc(at)), "event": name, **fields}
        line = json.dumps(entry, default=_json_default, separators=(", ", ": ")) + "\n"
        with self._lock:
            path = self.timeline_path
            created = not path.exists()
            with path.open("a+b") as stream:
                prefix = b""
                if not self._timeline_checked:
                    # A power loss may have torn the last line: start a new one.
                    size = stream.seek(0, os.SEEK_END)
                    if size > 0:
                        stream.seek(size - 1)
                        if stream.read(1) != b"\n":
                            prefix = b"\n"
                    self._timeline_checked = True
                stream.write(prefix + line.encode("utf-8"))
                stream.flush()
                os.fsync(stream.fileno())
            if created:
                layout.fsync_directory(self._path)
        return entry

    def observe(self, name: str, *, at: datetime | None = None, **fields: Any) -> dict:
        now = utc(at)
        with self._lock:
            entry = self.event(name, at=now, **fields)
            if name == "takeoff":
                self.note_takeoff(now)
            elif name == "landed":
                self.note_landing(now)
            elif name == "mission_started":
                self.note_mission(str(fields.get("mission_id", "") or ""))
            elif name == "custom_operation_started":
                self.note_custom_operation()
        return entry

    def update(self, **fields: Any) -> None:
        self._require_writable()
        with self._lock:
            self._data.update(fields)
            self._write()

    def note_takeoff(self, now: datetime | None = None) -> None:
        self._require_writable()
        with self._lock:
            if self._airborne_since is not None:
                return
            self._airborne_since = utc(now)
            self._data["takeoffs"] = int(self._data.get("takeoffs") or 0) + 1
            self._data["flown"] = True
            self._write()

    def _add_airborne_time(self, now: datetime) -> None:
        if self._airborne_since is None:
            return
        elapsed = max(0.0, (utc(now) - self._airborne_since).total_seconds())
        self._data["airborne_seconds"] = round(
            float(self._data.get("airborne_seconds") or 0.0) + elapsed, 1
        )
        self._airborne_since = None

    def note_landing(self, now: datetime | None = None) -> None:
        self._require_writable()
        with self._lock:
            if self._airborne_since is None:
                return
            self._add_airborne_time(utc(now))
            self._write()

    def note_mission(self, mission_id: str) -> None:
        self._require_writable()
        with self._lock:
            missions = list(self._data.get("missions") or [])
            missions.append(mission_id or "mission")
            self._data["missions"] = missions
            self._write()

    def note_custom_operation(self) -> None:
        self._require_writable()
        with self._lock:
            self._data["custom_operations"] = int(self._data.get("custom_operations") or 0) + 1
            self._write()

    def set_px4_log(self, file: str, size: int, state: str, *, replaces: str | None = None, **extra: Any) -> None:
        """Note a PX4 log; ``replaces`` is the name it had while on PX4 (its listed name)."""
        self._require_writable()
        with self._lock:
            previous: dict = {}
            logs = []
            for existing in self._data.get("px4_logs") or []:
                if replaces and replaces != file and existing.get("file") == replaces:
                    previous = dict(existing)
                    continue
                logs.append(dict(existing))
            for index, existing in enumerate(logs):
                if existing.get("file") == file:
                    logs[index] = {**existing, **extra, "file": file, "size": int(size), "state": state}
                    break
            else:
                kept = {key: value for key, value in previous.items() if key not in ("file", "size", "state")}
                logs.append({"file": file, "size": int(size), "state": state, **kept, **extra})
            self._data["px4_logs"] = sorted(logs, key=lambda item: str(item.get("file", "")))
            self._write()

    def set_rosbag(self, **info: Any) -> None:
        self._require_writable()
        with self._lock:
            rosbag = dict(self._data.get("rosbag") or {})
            if "directories" in info:
                rosbag.pop("directory", None)  # the single folder older daemons noted
            rosbag.update(info)
            self._data["rosbag"] = rosbag
            self._write()

    def set_next(self, next_id: str | None) -> None:
        self.update(next=next_id or None)

    def shift_times(self, shift: Callable[[datetime], datetime]) -> None:
        """Pass every recorded time through ``shift`` (flight.yaml and the timeline)."""
        self._require_writable()
        with self._lock:
            for key in ("started_at", "ended_at"):
                moment = layout.parse_iso8601(self._data.get(key))
                if moment is not None:
                    self._data[key] = layout.iso8601(shift(moment))
            if self._airborne_since is not None:
                self._airborne_since = shift(self._airborne_since)
            self._write()
            lines = []
            for entry in read_timeline(self.timeline_path):
                moment = layout.parse_iso8601(entry.get("t"))
                if moment is not None:
                    entry["t"] = event_time(shift(moment))
                lines.append(json.dumps(entry, default=_json_default, separators=(", ", ": ")) + "\n")
            layout.write_atomically(self.timeline_path, "".join(lines))
            self._timeline_checked = True

    def relocate(self, path: Path) -> None:
        """The flight folder was renamed to ``path``; its name is the flight id."""
        self._require_writable()
        with self._lock:
            self._path = Path(path)
            self._data["id"] = self._path.name
            self._write()

    def close(self, reason: str, now: datetime | None = None, **fields: Any) -> bool:
        """End the flight; False when it was already closed. ``fields`` go into
        ``flight_closed`` (the request that ended it: ``operation_id``, ``requested_by``)."""
        self._require_writable()
        ended = utc(now)
        with self._lock:
            if self.closed:
                return False
            self._add_airborne_time(ended)
            self._data["ended_at"] = layout.iso8601(ended)
            self._data["end_reason"] = reason
            self._data["flown"] = int(self._data.get("takeoffs") or 0) > 0
            self._write()
            self.event("flight_closed", at=ended, reason=reason,
                       **{key: value for key, value in fields.items() if value not in (None, "")})
        return True


def last_event_time(timeline_path: Path) -> datetime | None:
    """The time of a timeline's last event (its tail only)."""
    try:
        with Path(timeline_path).open("rb") as stream:
            size = stream.seek(0, os.SEEK_END)
            stream.seek(max(0, size - 8192))
            tail = stream.read()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None
    for line in reversed(tail.splitlines()):
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if isinstance(event, dict):
            moment = layout.parse_iso8601(event.get("t"))
            if moment is not None:
                return moment
    return None


def armed_at_end(timeline_path: Path) -> bool:
    """The flight's last ``armed``/``disarmed`` event was ``armed``."""
    state = False
    for entry in read_timeline(timeline_path):
        if entry.get("event") == "armed":
            state = True
        elif entry.get("event") == "disarmed":
            state = False
    return state


def close_stale_open_flights(
    profile_root: Path,
    now: datetime | None = None,
    *,
    keep: str | None = None,
    at_last_event: bool = False,
) -> list[str]:
    """Mark flights left open by a crash, power loss or restart as cut off."""
    closed = []
    for span in layout.list_flights(profile_root):
        if span.ended_at is not None or span.cut_off or span.id == keep:
            continue
        record = FlightRecord.attach(span.path)
        last = last_event_time(record.timeline_path) if at_last_event else None
        at = utc(last) if last is not None else utc(now)
        flown = int(record.data.get("takeoffs") or 0) > 0
        armed = armed_at_end(record.timeline_path)
        kind = ENDED_BY_POWER_OFF if not flown and not armed else CUT_OFF_KIND
        fields: dict[str, Any] = {"cut_off": True, "cut_off_kind": kind, "flown": flown}
        if last is not None:
            fields["last_event_at"] = layout.iso8601(at)
        record.update(**fields)
        if kind == ENDED_BY_POWER_OFF:
            record.event(
                "flight_ended_by_power_off",
                at=at,
                detail="not flown and disarmed when it ended: the aircraft was switched off on the "
                "ground (or the system daemon stopped without closing it); nothing is missing",
            )
        else:
            record.event(
                "error",
                at=at,
                detail="flight cut off: the system daemon stopped without closing it "
                "(power loss, crash or restart)" + (" while armed" if armed else ""),
            )
        record.event("flight_closed", at=at, reason=CUT_OFF_REASON, kind=kind)
        closed.append(span.id)
    return closed
