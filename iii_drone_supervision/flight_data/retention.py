"""Flight data retention (docs/flight-data.md "Retention").

Whole flights go, oldest first, while the profile's flight data exceeds
``max_bytes`` or the file system's free space is below ``min_free_bytes``;
never the open flight. PX4 logs no flight claims (``unknown/px4/*.ulg``)
count towards the total and go in the same oldest-first order (``.part``
downloads in progress stay). Emptied date folders are removed.

API:

- ``retention_limits() -> (max_bytes, min_free_bytes)`` from
  ``III_FLIGHT_DATA_MAX_BYTES`` (default 40e9) and
  ``III_FLIGHT_DATA_MIN_FREE_BYTES`` (default 15e9); invalid values fall back.
- ``enforce(profile_root, *, open_flight_id, max_bytes=None, min_free_bytes=None,
  disk_usage=shutil.disk_usage) -> list[str]``: the deleted flight ids
  (``unknown/px4/<file>`` for unclaimed PX4 logs), oldest first.
- ``profile_usage(profile_root) -> int``: bytes of the profile's flights and
  unclaimed PX4 logs.
"""

from __future__ import annotations

from datetime import datetime, timezone
import os
from pathlib import Path
import shutil
from typing import Any, Callable

from . import layout


MAX_BYTES_ENVIRONMENT = "III_FLIGHT_DATA_MAX_BYTES"
MIN_FREE_BYTES_ENVIRONMENT = "III_FLIGHT_DATA_MIN_FREE_BYTES"
DEFAULT_MAX_BYTES = 40_000_000_000
DEFAULT_MIN_FREE_BYTES = 15_000_000_000


def _configured_bytes(name: str, default: int) -> int:
    try:
        value = int(float(os.environ.get(name, "") or default))
    except ValueError:
        return default
    return value if value >= 0 else default


def retention_limits() -> tuple[int, int]:
    return (
        _configured_bytes(MAX_BYTES_ENVIRONMENT, DEFAULT_MAX_BYTES),
        _configured_bytes(MIN_FREE_BYTES_ENVIRONMENT, DEFAULT_MIN_FREE_BYTES),
    )


def _size(path: Path) -> int:
    if path.is_file() or path.is_symlink():
        try:
            return os.lstat(path).st_size
        except OSError:
            return 0
    size = 0
    for directory, _, names in os.walk(path):
        for name in names:
            try:
                size += os.lstat(os.path.join(directory, name)).st_size
            except OSError:
                continue
    return size


def _unknown_px4_logs(profile_root: Path) -> list[tuple[datetime, str, Path]]:
    directory = layout.unknown_px4_dir(profile_root)
    found = []
    try:
        entries = list(directory.iterdir())
    except OSError:
        return []
    for entry in entries:
        if not entry.is_file() or entry.name.endswith(".part"):
            continue
        start = layout.flight_id_start(entry.name.split(".", 1)[0])
        if start is None:
            try:
                start = datetime.fromtimestamp(entry.stat().st_mtime, timezone.utc)
            except OSError:
                continue
        found.append((start, f"{layout.UNKNOWN_DIRECTORY}/{layout.PX4_DIRECTORY}/{entry.name}", entry))
    return found


def _candidates(profile_root: Path) -> list[tuple[datetime, str, Path]]:
    candidates = []
    for folder in layout.flight_folders(profile_root):
        start = layout.flight_id_start(folder.name)
        if start is not None:
            candidates.append((start, folder.name, folder))
    candidates += _unknown_px4_logs(profile_root)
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
    except OSError:
        return None


def enforce(
    profile_root: Path,
    *,
    open_flight_id: str | None,
    max_bytes: int | None = None,
    min_free_bytes: int | None = None,
    disk_usage: Callable[[str], Any] = shutil.disk_usage,
) -> list[str]:
    profile_root = Path(profile_root)
    default_max, default_min_free = retention_limits()
    max_bytes = default_max if max_bytes is None else max_bytes
    min_free_bytes = default_min_free if min_free_bytes is None else min_free_bytes

    candidates = [(start, name, path, _size(path)) for start, name, path in _candidates(profile_root)]
    total = sum(size for *_, size in candidates)
    free = _free_bytes(profile_root, disk_usage)

    deleted = []
    for _, name, path, size in candidates:
        over_total = total > max_bytes
        low_space = free is not None and free < min_free_bytes
        if not (over_total or low_space):
            break
        if name == open_flight_id:
            continue
        if path.is_dir() and not path.is_symlink():
            shutil.rmtree(path, ignore_errors=True)
        else:
            try:
                path.unlink()
            except OSError:
                pass
        if path.exists():
            continue
        deleted.append(name)
        total -= size
        if free is not None:
            free += size
        if path.parent.parent == profile_root and layout.DATE_FOLDER.match(path.parent.name):
            try:
                path.parent.rmdir()
            except OSError:
                pass
    return deleted
