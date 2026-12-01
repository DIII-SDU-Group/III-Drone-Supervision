"""Runtime sessions: the logs of one III system run in the flight data tree.

A session is one III system run, from the system daemon's boot of the
managed entities to the system's stop. It logs into the runtime host's flight
data tree, next to the flight recordings and PX4 logs::

    <flight_data_root>/<profile>/logs/<UTC date>/<session id>/
        session.yaml        id, profile, host, start and (at a clean stop) end
        <entity>/process.log, current.log   bounded supervision logs
        <entity>/ros/       ROS_LOG_DIR of that entity
        journal/runtime_api.log, journal/system_daemon.log
        flights.txt         flight ids recorded in the session, one per line

The session id is the UTC start time ``YYYY-MM-DD_HH-MM-SSZ`` (``_2``, ``_3``
on a clash). ``session.yaml`` is written at the start, so a session cut off
by a power loss still describes itself; one without ``ended_at`` was cut off.
The ground computer mirrors the tree with ``iii logs pull``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
from threading import Lock
from typing import Callable

import yaml

from .log_retention import DEFAULT_DAEMON_LOG_MAX_BYTES, configured_max_bytes, write_bounded_log


FLIGHT_DATA_ROOT = Path("/home/iii/ws/flight-data")
LOGS = "logs"
SESSION_FILE = "session.yaml"
FLIGHTS_FILE = "flights.txt"
JOURNAL_DIRECTORY = "journal"
ROS_LOG_DIRECTORY = "ros"
# The ground computer's own logs, when it mirrors into the same tree.
GROUND_DIRECTORY = "ground"

DEFAULT_START_REASON = "system start"
DEFAULT_STOP_REASON = "system stop"
DEFAULT_SHUTDOWN_REASON = "system shutdown"
DEFAULT_SESSION_LOG_MAX_BYTES = 2_000_000_000
SESSION_LOG_MAX_BYTES_ENVIRONMENT = "III_SESSION_LOG_MAX_BYTES"

SESSION_ID_ENVIRONMENT = "III_SESSION_ID"
SESSION_DIR_ENVIRONMENT = "III_SESSION_DIR"

_DATE_FOLDER = re.compile(r"^\d{4}-\d{2}-\d{2}$")
_SESSION_FOLDER = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}Z(_\d+)?$")

# The units whose journal each session keeps, by the file it goes to.
JOURNAL_UNITS = {
    "runtime_api": "iii-runtime-api.service",
    "system_daemon": "iii-system-daemon.service",
}
JOURNAL_EXPORT_PERIOD_SEC = 30.0


def resolve_flight_data_root() -> Path:
    """``<workspace>/flight-data``, like the runtime directory's resolution.

    ``III_FLIGHT_DATA_ROOT`` points an isolated harness elsewhere; otherwise
    the workspace of this checkout, else the runtime host's workspace.
    """
    configured = os.environ.get("III_FLIGHT_DATA_ROOT")
    if configured:
        return Path(configured).expanduser()
    from .system_spec import _workspace_root_from_env

    workspace_root = _workspace_root_from_env()
    if workspace_root is not None:
        return workspace_root / "flight-data"
    return FLIGHT_DATA_ROOT


def profile_logs_directory(profile: str, root: Path | None = None) -> Path:
    """``<flight_data_root>/<profile>/logs``."""
    return (root if root is not None else resolve_flight_data_root()) / profile / LOGS


def _utc(now: datetime | None) -> datetime:
    if now is None:
        return datetime.now(timezone.utc)
    return now.astimezone(timezone.utc) if now.tzinfo else now.replace(tzinfo=timezone.utc)


def session_id_at(now: datetime) -> str:
    return _utc(now).strftime("%Y-%m-%d_%H-%M-%SZ")


def iso8601(now: datetime) -> str:
    return _utc(now).strftime("%Y-%m-%dT%H:%M:%SZ")


def _workspace_source() -> str:
    """``git describe`` of the workspace when cheaply available, else ""."""
    from .system_spec import _workspace_root_from_env

    workspace_root = _workspace_root_from_env()
    if workspace_root is None or not (workspace_root / ".git").exists() or shutil.which("git") is None:
        return ""
    try:
        result = subprocess.run(
            ["git", "-C", str(workspace_root), "describe", "--always", "--dirty", "--tags"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    return result.stdout.strip() if result.returncode == 0 else ""


def _write_atomically(path: Path, text: str) -> None:
    """Replace ``path`` so a power loss leaves the old or the new file whole."""
    temporary = path.with_name(f".{path.name}.tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


@dataclass
class RuntimeSession:
    """One session folder and what its ``session.yaml`` says."""

    session_id: str
    profile: str
    directory: Path
    host: str
    started_at: str
    start_reason: str
    source: str = ""
    ended_at: str | None = None
    end_reason: str | None = None
    _lock: Lock = field(default_factory=Lock, repr=False, compare=False)

    @property
    def ended(self) -> bool:
        return self.ended_at is not None

    def entity_directory(self, entity_id: str) -> Path:
        return self.directory / entity_id

    def ros_log_directory(self, entity_id: str) -> Path:
        return self.entity_directory(entity_id) / ROS_LOG_DIRECTORY

    def journal_directory(self) -> Path:
        return self.directory / JOURNAL_DIRECTORY

    def environment(self) -> dict[str, str]:
        """What every managed entity of the session gets in its environment."""
        return {
            SESSION_ID_ENVIRONMENT: self.session_id,
            SESSION_DIR_ENVIRONMENT: str(self.directory),
        }

    def prepare_entity(self, entity_id: str) -> tuple[Path, dict[str, str]]:
        """Create an entity's folders; return it and the entity's environment."""
        ros_log_directory = self.ros_log_directory(entity_id)
        ros_log_directory.mkdir(parents=True, exist_ok=True)
        return (
            self.entity_directory(entity_id),
            {**self.environment(), "ROS_LOG_DIR": str(ros_log_directory)},
        )

    def record(self) -> dict[str, str]:
        record = {
            "session_id": self.session_id,
            "profile": self.profile,
            "host": self.host,
            "started_at": self.started_at,
            "start_reason": self.start_reason,
            "source": self.source,
        }
        if self.ended_at is not None:
            record["ended_at"] = self.ended_at
            record["end_reason"] = self.end_reason or ""
        return record

    def status(self) -> dict[str, str]:
        return {
            "session_id": self.session_id,
            "session_dir": str(self.directory),
            "session_started_at": self.started_at,
        }

    def write(self) -> None:
        with self._lock:
            _write_atomically(
                self.directory / SESSION_FILE,
                yaml.safe_dump(self.record(), sort_keys=False, default_flow_style=False),
            )

    def end(self, reason: str | None, *, now: datetime | None = None) -> None:
        """Record a clean stop. A session ends once; later ends keep the first."""
        if self.ended:
            return
        self.ended_at = iso8601(_utc(now))
        self.end_reason = reason or DEFAULT_STOP_REASON
        self.write()

    def resume(self) -> None:
        """The stopped system is started again with the same processes."""
        if not self.ended:
            return
        self.ended_at = None
        self.end_reason = None
        self.write()


def _session_folders(logs_directory: Path) -> list[Path]:
    """Every ``<date>/<session id>`` folder, oldest first."""
    folders = []
    try:
        dates = sorted(logs_directory.iterdir())
    except OSError:
        return []
    for date in dates:
        if not _DATE_FOLDER.match(date.name) or not date.is_dir() or date.is_symlink():
            continue
        try:
            names = sorted(date.iterdir())
        except OSError:
            continue
        for folder in names:
            if _SESSION_FOLDER.match(folder.name) and folder.is_dir() and not folder.is_symlink():
                folders.append(folder)
    return sorted(folders, key=_session_order)


def _session_order(folder: Path) -> tuple[str, str, int]:
    """Start time, then clash suffix: ``..Z`` < ``..Z_2`` < ``..Z_10``."""
    base, _, suffix = folder.name.partition("Z_")
    return (folder.parent.name, base.rstrip("Z"), int(suffix) if suffix.isdigit() else 1)


def _folder_size(folder: Path) -> int:
    size = 0
    for directory, _, names in os.walk(folder):
        for name in names:
            try:
                size += os.lstat(os.path.join(directory, name)).st_size
            except OSError:
                continue
    return size


def prune_sessions(logs_directory: Path, max_bytes: int, *, keep: Path | None = None) -> list[Path]:
    """Delete the oldest whole sessions beyond ``max_bytes`` in total.

    The newest sessions that fit in ``max_bytes`` together stay. Only
    ``<date>/<session id>`` folders count and go; ``keep`` (the active
    session) and the ground computer's ``ground/`` folder never do. Emptied
    date folders are removed.
    """
    folders = _session_folders(logs_directory)
    keep_resolved = keep.resolve() if keep is not None else None
    total = 0
    removed = []
    for folder in reversed(folders):
        size = _folder_size(folder)
        total += size
        if total <= max_bytes or folder.resolve() == keep_resolved:
            continue
        shutil.rmtree(folder, ignore_errors=True)
        removed.append(folder)
        try:
            folder.parent.rmdir()
        except OSError:
            pass
    return removed


def configured_session_log_max_bytes() -> int:
    return configured_max_bytes(SESSION_LOG_MAX_BYTES_ENVIRONMENT, DEFAULT_SESSION_LOG_MAX_BYTES)


def open_session(
    profile: str,
    *,
    start_reason: str | None = None,
    root: Path | None = None,
    now: datetime | None = None,
    host: str | None = None,
    source: Callable[[], str] = _workspace_source,
    max_bytes: int | None = None,
) -> RuntimeSession:
    """Create the session folder, write ``session.yaml`` and apply retention."""
    started = _utc(now)
    logs_directory = profile_logs_directory(profile, root)
    date_directory = logs_directory / started.strftime("%Y-%m-%d")
    date_directory.mkdir(parents=True, exist_ok=True)
    base_id = session_id_at(started)
    session_id = base_id
    suffix = 2
    while True:
        directory = date_directory / session_id
        try:
            # Claims the id: a concurrent or earlier session keeps its own.
            directory.mkdir()
            break
        except FileExistsError:
            session_id = f"{base_id}_{suffix}"
            suffix += 1

    session = RuntimeSession(
        session_id=session_id,
        profile=profile,
        directory=directory,
        host=host if host is not None else socket.gethostname(),
        started_at=iso8601(started),
        start_reason=start_reason or DEFAULT_START_REASON,
        source=source(),
    )
    session.write()
    prune_sessions(
        logs_directory,
        max_bytes if max_bytes is not None else configured_session_log_max_bytes(),
        keep=directory,
    )
    return session


def _journal_since(started_at: str) -> str:
    """journalctl's --since form of an ISO 8601 UTC time."""
    return started_at.replace("T", " ").rstrip("Z") + " UTC"


class JournalExporter:
    """Copies the runtime units' journal into the active session as it grows.

    Each unit's journal from the session start on is appended to
    ``journal/<name>.log`` (``short-iso-precise``) every export, resuming at
    the cursor kept in ``journal/.<name>.cursor``, so a cut power loses at
    most one period. Without journalctl (devcontainer, SIM) nothing happens.
    """

    def __init__(
        self,
        *,
        units: dict[str, str] | None = None,
        journalctl: str | None = None,
        run: Callable[..., subprocess.CompletedProcess] = subprocess.run,
        timeout_sec: float = 10.0,
    ):
        self.units = dict(JOURNAL_UNITS if units is None else units)
        self.journalctl = journalctl if journalctl is not None else shutil.which("journalctl")
        self._run = run
        self._timeout_sec = timeout_sec
        self._lock = Lock()

    @property
    def available(self) -> bool:
        return bool(self.journalctl) and bool(self.units)

    def export(self, session: RuntimeSession | None) -> None:
        if session is None or not self.available:
            return
        with self._lock:
            for name, unit in self.units.items():
                try:
                    self._export_unit(session, name, unit)
                except Exception:
                    # Best effort: logging must never disturb the runtime.
                    continue

    def _export_unit(self, session: RuntimeSession, name: str, unit: str) -> None:
        journal_directory = session.journal_directory()
        journal_directory.mkdir(parents=True, exist_ok=True)
        cursor_path = journal_directory / f".{name}.cursor"
        try:
            cursor = cursor_path.read_text(encoding="utf-8").strip()
        except OSError:
            cursor = ""
        command = [
            str(self.journalctl),
            "--unit", unit,
            "--output", "short-iso-precise",
            "--no-pager",
            "--quiet",
            "--show-cursor",
        ]
        # The cursor is kept here rather than with --cursor-file: some
        # journalctl versions refuse --since together with a cursor option.
        if cursor:
            command += ["--after-cursor", cursor]
        else:
            command += ["--since", _journal_since(session.started_at)]
        result = self._run(
            command,
            capture_output=True,
            text=True,
            timeout=self._timeout_sec,
            check=False,
        )
        if result.returncode != 0:
            return
        lines = []
        new_cursor = cursor
        for line in result.stdout.splitlines():
            if line.startswith("-- cursor: "):
                new_cursor = line[len("-- cursor: "):].strip()
            elif line.startswith("-- ") and line.endswith(" --"):
                continue  # "-- No entries --", "-- Boot ... --"
            else:
                lines.append(line)
        if lines:
            write_bounded_log(
                journal_directory / f"{name}.log",
                "\n".join(lines) + "\n",
                max_bytes=configured_max_bytes(
                    "III_SYSTEM_DAEMON_LOG_MAX_BYTES", DEFAULT_DAEMON_LOG_MAX_BYTES
                ),
            )
        if new_cursor and new_cursor != cursor:
            _write_atomically(cursor_path, new_cursor + "\n")
