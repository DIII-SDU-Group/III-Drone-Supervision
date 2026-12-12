"""Flight data retention (docs/flight-data.md "Retention").

Whole flights go, oldest first, while the profile's flight data exceeds
``max_bytes`` or the file system's free space is below ``min_free_bytes``;
never the open flight. PX4 logs no flight claims (``unknown/px4/*.ulg``)
count towards the total and go in the same oldest-first order (``.part``
downloads in progress stay), and so do the PX4 logs of no flight pulled on
request (``px4-only/*.ulg``, ``iii flight-data pull --px4-log``). Emptied
date folders are removed.

On the aircraft profiles (every profile but ``sim``) a flight that has not
been pulled is never deleted: ``iii flight-data pull`` writes ``.pulled.json``
(the pulled files and their sizes) into a flight once its copy matches the
host's, and a flight counts as pulled while its files still match that list
(``unknown/.pulled.json`` for the unclaimed PX4 logs, ``px4-only/.pulled.json``
for the PX4 logs of no flight: one log counts as pulled while the note lists
it at its size). Flights retention
would delete but keeps unpulled are reported (``Retention.kept_unpulled``);
the controller turns them into a storage warning. In ``sim`` (a workstation,
nothing to pull) only the size cap applies: free space never deletes a
flight, so other processes filling the disk never cost flight data.

Below ``hard_floor_bytes`` of free space the controller stops recording new
bags instead (``III_FLIGHT_DATA_HARD_FLOOR_BYTES``, default 2e9).

API:

- ``retention_limits() -> (max_bytes, min_free_bytes)`` from
  ``III_FLIGHT_DATA_MAX_BYTES`` (default 40e9) and
  ``III_FLIGHT_DATA_MIN_FREE_BYTES`` (default 15e9); invalid values fall back.
- ``hard_floor_bytes() -> int``.
- ``policy(profile) -> (keep_unpulled, free_space_floor)``: both true except in ``sim``.
- ``enforce(profile_root, *, open_flight_id, max_bytes=None, min_free_bytes=None,
  keep_unpulled=True, free_space_floor=True, disk_usage=shutil.disk_usage) -> Retention``.
- ``flight_files(path) -> dict[str, int]``: a flight's files (``.part`` downloads and
  the marker left out), as the pull compares them.
- ``is_pulled(path) -> bool``; ``unknown_log_pulled(profile_root, log) -> bool``;
  ``px4_only_log_pulled(profile_root, log) -> bool``.
- ``profile_usage(profile_root) -> int``: bytes of the profile's flights and
  unclaimed PX4 logs.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
from typing import Any, Callable

from . import layout


MAX_BYTES_ENVIRONMENT = "III_FLIGHT_DATA_MAX_BYTES"
MIN_FREE_BYTES_ENVIRONMENT = "III_FLIGHT_DATA_MIN_FREE_BYTES"
DEFAULT_MAX_BYTES = 40_000_000_000
DEFAULT_MIN_FREE_BYTES = 15_000_000_000
HARD_FLOOR_BYTES_ENVIRONMENT = "III_FLIGHT_DATA_HARD_FLOOR_BYTES"
DEFAULT_HARD_FLOOR_BYTES = 2_000_000_000
# Written by ``iii flight-data pull`` into a flight it copied completely.
PULLED_MARKER = ".pulled.json"
PARTIAL_SUFFIXES = (".part", ".part.cancelled")
# Profiles on a workstation: nothing is pulled, only the size cap applies.
WORKSTATION_PROFILES = frozenset({"sim"})


def _configured_bytes(name: str, default: int) -> int:
    try:
        value = int(float(os.environ.get(name, "") or default))
    except ValueError:  # silent: not a valid value; the fallback stands in
        return default
    return value if value >= 0 else default


def retention_limits() -> tuple[int, int]:
    return (
        _configured_bytes(MAX_BYTES_ENVIRONMENT, DEFAULT_MAX_BYTES),
        _configured_bytes(MIN_FREE_BYTES_ENVIRONMENT, DEFAULT_MIN_FREE_BYTES),
    )


def hard_floor_bytes() -> int:
    return _configured_bytes(HARD_FLOOR_BYTES_ENVIRONMENT, DEFAULT_HARD_FLOOR_BYTES)


def policy(profile: str | None) -> tuple[bool, bool]:
    """``(keep_unpulled, free_space_floor)`` for a runtime profile."""
    aircraft = (profile or "").strip().lower() not in WORKSTATION_PROFILES
    return aircraft, aircraft


@dataclass
class Retention:
    """What one ``enforce`` did and left."""

    deleted: list[str] = field(default_factory=list)
    # Flights (and unclaimed PX4 logs) the limits would delete, kept because
    # they have not been pulled; oldest first.
    kept_unpulled: list[str] = field(default_factory=list)
    kept_unpulled_bytes: int = 0
    total_bytes: int = 0
    free_bytes: int | None = None
    over_budget: bool = False
    low_space: bool = False


def flight_files(path: Path) -> dict[str, int]:
    files: dict[str, int] = {}
    for directory, _, names in os.walk(path):
        for name in names:
            if name.endswith(PARTIAL_SUFFIXES) or name in (PULLED_MARKER, PULLED_MARKER + ".tmp"):
                continue
            full = os.path.join(directory, name)
            try:
                files[os.path.relpath(full, path)] = os.lstat(full).st_size
            except OSError:
                continue
    return files


def _pulled_files(directory: Path) -> dict[str, int] | None:
    try:
        data = json.loads((Path(directory) / PULLED_MARKER).read_text(encoding="utf-8"))
        return {str(name): int(size) for name, size in data["files"]}
    except (OSError, ValueError, KeyError, TypeError):  # silent: absent or unreadable; the fallback stands in
        return None


def is_pulled(path: Path) -> bool:
    """The flight's files are those a pull copied (``.pulled.json``)."""
    pulled = _pulled_files(path)
    return pulled is not None and pulled == flight_files(path)


def _log_pulled(directory: Path, log: Path) -> bool:
    """``directory/.pulled.json`` lists ``log`` at its size."""
    pulled = _pulled_files(directory)
    if pulled is None:
        return False
    try:
        size = os.lstat(log).st_size
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return False
    return pulled.get(os.path.relpath(log, directory)) == size


def unknown_log_pulled(profile_root: Path, log: Path) -> bool:
    """An unclaimed PX4 log was pulled with ``<profile>/unknown`` as it is now."""
    return _log_pulled(Path(profile_root) / layout.UNKNOWN_DIRECTORY, log)


def px4_only_log_pulled(profile_root: Path, log: Path) -> bool:
    """A PX4 log of no flight (``<profile>/px4-only``) was pulled at its present size."""
    return _log_pulled(layout.px4_only_dir(profile_root), log)


def _size(path: Path) -> int:
    if path.is_file() or path.is_symlink():
        try:
            return os.lstat(path).st_size
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return 0
    size = 0
    for directory, _, names in os.walk(path):
        for name in names:
            try:
                size += os.lstat(os.path.join(directory, name)).st_size
            except OSError:
                continue
    return size


def _loose_px4_logs(directory: Path, prefix: str) -> list[tuple[datetime, str, Path]]:
    """The PX4 logs directly in ``directory`` (not in a flight), dated by their name."""
    found = []
    try:
        entries = list(directory.iterdir())
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []
    for entry in entries:
        if not entry.is_file() or entry.name.endswith(PARTIAL_SUFFIXES) or entry.name.startswith(PULLED_MARKER):
            continue
        start = layout.flight_id_start(entry.name.split(".", 1)[0])
        if start is None:
            try:
                start = datetime.fromtimestamp(entry.stat().st_mtime, timezone.utc)
            except OSError:
                continue
        found.append((start, f"{prefix}/{entry.name}", entry))
    return found


def _unknown_px4_logs(profile_root: Path) -> list[tuple[datetime, str, Path]]:
    return _loose_px4_logs(layout.unknown_px4_dir(profile_root),
                           f"{layout.UNKNOWN_DIRECTORY}/{layout.PX4_DIRECTORY}")


def _px4_only_logs(profile_root: Path) -> list[tuple[datetime, str, Path]]:
    return _loose_px4_logs(layout.px4_only_dir(profile_root), layout.PX4_ONLY_DIRECTORY)


def _candidates(profile_root: Path) -> list[tuple[datetime, str, Path]]:
    candidates = []
    for folder in layout.flight_folders(profile_root):
        start = layout.flight_id_start(folder.name)
        if start is not None:
            candidates.append((start, folder.name, folder))
    candidates += _unknown_px4_logs(profile_root)
    candidates += _px4_only_logs(profile_root)
    # Stable: flights keep their clash-suffix order at equal starts.
    return sorted(candidates, key=lambda item: item[0])


def profile_usage(profile_root: Path) -> int:
    return sum(_size(path) for _, _, path in _candidates(Path(profile_root)))


def _free_bytes(profile_root: Path, disk_usage: Callable[[str], Any]) -> int | None:
    probe = Path(profile_root)
    while not probe.exists() and probe != probe.parent:
        probe = probe.parent
    try:
        return int(disk_usage(str(probe)).free)
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None


# A flight split off while idle (``idle_split``) in which nothing happened but
# these is only idle recording: when storage is short it is deleted like a
# pulled flight, oldest first, also on the aircraft profiles (a SIM or bench
# III left booted for days must not fill the disk with idle bags).
IDLE_SPLIT = "idle_split"
QUIET_IDLE_EVENTS = frozenset({
    "flight_opened", "flight_closed", "recording_started", "recording_stopped", "recording_dropped",
    "processes_running", "parameters_recorded", "px4_log_listing", "px4_sd_card", "px4_clock_set",
    "clock_unsynchronized", "clock_synchronized", "storage_warning", "storage_recovered",
    "recording_unhealthy", "recording_healthy", "px4_log_listed",
    # PX4's mode on the ground (its first value at the flight's open, a mode
    # switched while disarmed): nothing flew.
    "px4_mode",
})


def is_quiet_idle(path: Path) -> bool:
    """An idle-split flight, not flown, in which nothing but idle recording happened."""
    data = layout.read_flight_yaml(path)
    if IDLE_SPLIT not in (data.get("start_reason"), data.get("end_reason")):
        return False
    if data.get("flown") or int(data.get("takeoffs") or 0) or data.get("px4_logs"):
        return False
    try:
        with (Path(path) / layout.TIMELINE_FILE).open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                try:
                    name = json.loads(line).get("event")
                except (ValueError, AttributeError):
                    continue
                if name not in QUIET_IDLE_EVENTS:
                    return False
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return False
    return True


def enforce(
    profile_root: Path,
    *,
    open_flight_id: str | None,
    max_bytes: int | None = None,
    min_free_bytes: int | None = None,
    keep_unpulled: bool = True,
    free_space_floor: bool = True,
    disk_usage: Callable[[str], Any] = shutil.disk_usage,
) -> Retention:
    profile_root = Path(profile_root)
    default_max, default_min_free = retention_limits()
    max_bytes = default_max if max_bytes is None else max_bytes
    min_free_bytes = default_min_free if min_free_bytes is None else min_free_bytes

    candidates = [(start, name, path, _size(path)) for start, name, path in _candidates(profile_root)]
    result = Retention(total_bytes=sum(size for *_, size in candidates))
    free = _free_bytes(profile_root, disk_usage)

    def needed() -> tuple[bool, bool]:
        over_total = result.total_bytes > max_bytes
        low_space = free_space_floor and free is not None and free < min_free_bytes
        return over_total, low_space

    for _, name, path, size in candidates:
        if not any(needed()):
            break
        if name == open_flight_id:
            continue
        if keep_unpulled:
            if name.startswith(f"{layout.UNKNOWN_DIRECTORY}/"):
                pulled = unknown_log_pulled(profile_root, path)
            elif name.startswith(f"{layout.PX4_ONLY_DIRECTORY}/"):
                pulled = px4_only_log_pulled(profile_root, path)
            else:
                pulled = is_pulled(path) or is_quiet_idle(path)
            if not pulled:
                result.kept_unpulled.append(name)
                result.kept_unpulled_bytes += size
                continue
        if path.is_dir() and not path.is_symlink():
            shutil.rmtree(path, ignore_errors=True)
        else:
            try:
                path.unlink()
            except OSError:  # silent: teardown or cleanup, best effort
                pass
        if path.exists():
            continue
        result.deleted.append(name)
        result.total_bytes -= size
        if free is not None:
            free += size
        if path.parent.parent == profile_root and layout.DATE_FOLDER.match(path.parent.name):
            try:
                path.parent.rmdir()
            except OSError:  # silent: teardown or cleanup, best effort
                pass
    result.free_bytes = free
    result.over_budget, result.low_space = needed()
    return result
