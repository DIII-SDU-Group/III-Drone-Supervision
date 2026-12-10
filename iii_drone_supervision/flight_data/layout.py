"""The flight data tree and crash-safe writes into it (docs/flight-data.md).

::

    <flight_data_root>/<profile>/<UTC date>/<flight id>/   one flight
        flight.yaml, timeline.jsonl, rosbag/, px4/, logs/<node>/output.log,
        logs/journal/<unit>.log
    <flight_data_root>/<profile>/unknown/px4/              PX4 logs no flight claims
    <flight_data_root>/<profile>/px4-only/                 PX4 logs of no flight pulled on request
                                                           (``iii flight-data pull --px4-log``)

API:

- ``flight_data_root() -> Path``: ``III_FLIGHT_DATA_ROOT``, else
  ``<workspace>/flight-data`` (``WORKSPACE_DIR`` or the checkout this module
  lives in), else ``/home/iii/ws/flight-data``.
- ``profile_root(profile, root=None) -> Path``: ``<root>/<profile>``; an empty
  profile is ``unknown``.
- ``flight_id_at(dt) -> str`` (``YYYY-MM-DD_HH-MM-SSZ``), ``iso8601(dt)``,
  ``parse_iso8601(text)``, ``utc(dt)``.
- ``new_flight_dir(profile_root, started_at) -> (flight_id, Path)``: creates
  ``<date>/<id>/`` (``_2``, ``_3`` on a clash) and claims it atomically.
- ``FlightSpan``: ``id, path, started_at, ended_at, flown`` (plus
  ``end_reason``, ``cut_off``) of one flight.
- ``list_flights(profile_root) -> list[FlightSpan]`` sorted by start; reads
  each ``flight.yaml`` only.
- ``find_flight(profile_root, flight_id) -> Path | None``.
- ``unknown_px4_dir(profile_root) -> Path``.
- ``px4_only_dir(profile_root) -> Path``: ``<profile>/px4-only``, the PX4 logs
  that end outside every flight (flown while III was not booted), named by
  PX4's listed (close) time and pulled only when asked for.
- ``write_atomically(path, text)``, ``fsync_directory(path)``: power-loss safe
  file replacement (tmp file, fsync, rename, directory fsync).
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import os
from pathlib import Path
import re

import yaml


DEFAULT_FLIGHT_DATA_ROOT = Path("/home/iii/ws/flight-data")
FLIGHT_DATA_ROOT_ENVIRONMENT = "III_FLIGHT_DATA_ROOT"
UNKNOWN_PROFILE = "unknown"
UNKNOWN_DIRECTORY = "unknown"
PX4_ONLY_DIRECTORY = "px4-only"

FLIGHT_FILE = "flight.yaml"
TIMELINE_FILE = "timeline.jsonl"
ROSBAG_DIRECTORY = "rosbag"
PX4_DIRECTORY = "px4"
LOGS_DIRECTORY = "logs"
JOURNAL_DIRECTORY = "journal"
# logs/<ROS2_BAG_LOG_ENTITY>/output.log is the recorder's own output.
ROS2_BAG_LOG_ENTITY = "ros2_bag"
OUTPUT_LOG = "output.log"

DATE_FOLDER = re.compile(r"^\d{4}-\d{2}-\d{2}$")
FLIGHT_FOLDER = re.compile(r"^(\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2})Z(?:_(\d+))?$")


def _workspace_root() -> Path | None:
    workspace_dir = os.environ.get("WORKSPACE_DIR")
    if workspace_dir:
        return Path(workspace_dir)
    # <workspace>/src/III-Drone-Supervision/iii_drone_supervision/flight_data/layout.py
    inferred = Path(__file__).resolve().parents[4]
    if (inferred / "src").exists() and (inferred / "setup").exists():
        return inferred
    return None


def flight_data_root() -> Path:
    configured = os.environ.get(FLIGHT_DATA_ROOT_ENVIRONMENT)
    if configured:
        return Path(configured).expanduser()
    workspace_root = _workspace_root()
    if workspace_root is not None:
        return workspace_root / "flight-data"
    return DEFAULT_FLIGHT_DATA_ROOT


def profile_directory_name(profile: str) -> str:
    """The profile as one directory level; ``unknown`` when not resolved."""
    name = "".join(c if c.isalnum() or c in "-_." else "_" for c in (profile or ""))
    return UNKNOWN_PROFILE if name in ("", ".", "..") else name


def profile_root(profile: str, root: Path | None = None) -> Path:
    return (root if root is not None else flight_data_root()) / profile_directory_name(profile)


def unknown_px4_dir(profile_root: Path) -> Path:
    return Path(profile_root) / UNKNOWN_DIRECTORY / PX4_DIRECTORY


def px4_only_dir(profile_root: Path) -> Path:
    return Path(profile_root) / PX4_ONLY_DIRECTORY


def utc(now: datetime | None = None) -> datetime:
    """``now`` as an aware UTC time; a naive time counts as UTC."""
    if now is None:
        return datetime.now(timezone.utc)
    return now.astimezone(timezone.utc) if now.tzinfo else now.replace(tzinfo=timezone.utc)


def flight_id_at(now: datetime) -> str:
    return utc(now).strftime("%Y-%m-%d_%H-%M-%SZ")


def iso8601(now: datetime) -> str:
    return utc(now).strftime("%Y-%m-%dT%H:%M:%SZ")


def parse_iso8601(text: object) -> datetime | None:
    """An ISO 8601 time as aware UTC, or None when absent or unreadable."""
    if isinstance(text, datetime):
        return utc(text)
    if not isinstance(text, str) or not text:
        return None
    try:
        return utc(datetime.fromisoformat(text.replace("Z", "+00:00")))
    except ValueError:  # silent: not a valid value; the fallback stands in
        return None


def flight_id_start(flight_id: str) -> datetime | None:
    """The UTC start encoded in a flight id (folder name)."""
    match = FLIGHT_FOLDER.match(flight_id)
    if not match:
        return None
    return datetime.strptime(match.group(1), "%Y-%m-%d_%H-%M-%S").replace(tzinfo=timezone.utc)


def _flight_order(flight_id: str) -> tuple[str, int]:
    """Start, then clash suffix: ``..Z`` < ``..Z_2`` < ``..Z_10``."""
    match = FLIGHT_FOLDER.match(flight_id)
    if not match:
        return (flight_id, 0)
    return (match.group(1), int(match.group(2)) if match.group(2) else 1)


def fsync_directory(path: Path) -> None:
    """Persist a directory's entries (a created or renamed file in it)."""
    try:
        descriptor = os.open(str(path), os.O_RDONLY | os.O_DIRECTORY)
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return
    try:
        os.fsync(descriptor)
    except OSError:  # silent: teardown or cleanup, best effort
        pass
    finally:
        os.close(descriptor)


def write_atomically(path: Path, text: str) -> None:
    """Replace ``path`` so a power loss leaves the old or the new file whole."""
    path = Path(path)
    temporary = path.with_name(f".{path.name}.tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
    fsync_directory(path.parent)


def new_flight_dir(profile_root: Path, started_at: datetime) -> tuple[str, Path]:
    """Create and claim ``<date>/<flight id>/``; ``_2``, ``_3`` on a clash."""
    started = utc(started_at)
    date_directory = Path(profile_root) / started.strftime("%Y-%m-%d")
    date_directory.mkdir(parents=True, exist_ok=True)
    base_id = flight_id_at(started)
    flight_id = base_id
    suffix = 2
    while True:
        directory = date_directory / flight_id
        try:
            directory.mkdir()
            break
        except FileExistsError:
            flight_id = f"{base_id}_{suffix}"
            suffix += 1
    fsync_directory(date_directory)
    fsync_directory(date_directory.parent)
    return flight_id, directory


@dataclass(frozen=True)
class FlightSpan:
    """What listings need of one flight, read from its ``flight.yaml``.

    ``ended_at`` is None while open or when cut off; ``flown`` is None while
    undecided (open, no takeoff yet).
    """

    id: str
    path: Path
    started_at: datetime
    ended_at: datetime | None
    flown: bool | None
    end_reason: str | None = None
    cut_off: bool = False

    @property
    def open(self) -> bool:
        return self.ended_at is None and not self.cut_off


def flight_folders(profile_root: Path) -> list[Path]:
    """Every ``<date>/<flight id>`` folder of a profile, in start order."""
    folders = []
    try:
        dates = list(Path(profile_root).iterdir())
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []
    for date in dates:
        if not DATE_FOLDER.match(date.name) or not date.is_dir() or date.is_symlink():
            continue
        try:
            names = list(date.iterdir())
        except OSError:
            continue
        for folder in names:
            if FLIGHT_FOLDER.match(folder.name) and folder.is_dir() and not folder.is_symlink():
                folders.append(folder)
    return sorted(folders, key=lambda folder: _flight_order(folder.name))


def read_flight_yaml(path: Path) -> dict:
    """A flight folder's ``flight.yaml`` as a dict ({} when missing/broken)."""
    try:
        data = yaml.safe_load((Path(path) / FLIGHT_FILE).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):  # silent: absent or unreadable; the fallback stands in
        return {}
    return data if isinstance(data, dict) else {}


def flight_span(path: Path) -> FlightSpan:
    path = Path(path)
    data = read_flight_yaml(path)
    started = parse_iso8601(data.get("started_at")) or flight_id_start(path.name)
    flown = data.get("flown")
    return FlightSpan(
        id=path.name,
        path=path,
        started_at=started if started is not None else datetime.min.replace(tzinfo=timezone.utc),
        ended_at=parse_iso8601(data.get("ended_at")),
        flown=flown if isinstance(flown, bool) else None,
        end_reason=data.get("end_reason") or None,
        cut_off=bool(data.get("cut_off", False)),
    )


def list_flights(profile_root: Path) -> list[FlightSpan]:
    spans = [flight_span(folder) for folder in flight_folders(profile_root)]
    return sorted(spans, key=lambda span: (span.started_at, _flight_order(span.id)))


def find_flight(profile_root: Path, flight_id: str) -> Path | None:
    start = flight_id_start(flight_id)
    if start is None:
        return None
    candidate = Path(profile_root) / start.strftime("%Y-%m-%d") / flight_id
    return candidate if candidate.is_dir() else None
