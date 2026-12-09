"""Managed nodes' captured output into the open flight (docs/flight-data.md "III logs").

Each entity's output goes to ``<flight>/logs/<entity>/output.log``. Only whole
lines are written: a partial line waits for its newline (also across a
``switch``, so a line is never split between two flights). Files stay open
(no reopen per line); writes are flushed at once and fsynced about every
``fsync_period_s`` (call ``sync()`` from a timer so the last writes before a
quiet period are fsynced too). Each file keeps at most ``max_bytes_per_file``
bytes, dropping its oldest half when full (``log_retention`` style).

API:

- ``FlightLogRouter(logs_dir, *, max_bytes_per_file=..., fsync_period_s=2.0,
  clock=time.monotonic)``.
- ``.write(entity_id, text: str | bytes)``.
- ``.switch(new_logs_dir)``: later lines go to the new flight; the old files
  are fsynced and closed.
- ``.move(rename)``: the flight folder is renamed: ``rename()`` runs with
  writes held (no write can recreate the old path) and returns the new logs
  dir, which later lines go to.
- ``.sync()``: flush and fsync every open file now.
- ``.close()``: write pending partial lines (newline added), fsync, close.
- ``.logs_dir``, ``.log_path(entity_id)``.
"""

from __future__ import annotations

import os
from pathlib import Path
import re
from threading import Lock
import time
from typing import Callable, BinaryIO

from . import layout
from ..log_retention import DEFAULT_ENTITY_LOG_MAX_BYTES, _compact


DEFAULT_FSYNC_PERIOD_S = 2.0
# A "line" without a newline is written once this long (progress output).
MAX_PARTIAL_LINE_BYTES = 64 * 1024

_SAFE_ENTITY = re.compile(r"[^A-Za-z0-9_.-]")


def entity_directory_name(entity_id: str) -> str:
    name = _SAFE_ENTITY.sub("_", entity_id or "")
    return "entity" if name in ("", ".", "..") else name


class FlightLogRouter:
    def __init__(
        self,
        logs_dir: Path,
        *,
        max_bytes_per_file: int = DEFAULT_ENTITY_LOG_MAX_BYTES,
        fsync_period_s: float = DEFAULT_FSYNC_PERIOD_S,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._logs_dir = Path(logs_dir)
        self._max_bytes = max(1024, int(max_bytes_per_file))
        self._fsync_period_s = fsync_period_s
        self._clock = clock
        self._lock = Lock()
        self._partial: dict[str, bytes] = {}
        self._files: dict[str, BinaryIO] = {}
        self._sizes: dict[str, int] = {}
        self._dirty: set[str] = set()
        self._last_fsync = clock()
        self._closed = False

    @property
    def logs_dir(self) -> Path:
        return self._logs_dir

    def log_path(self, entity_id: str) -> Path:
        return self._logs_dir / entity_directory_name(entity_id) / layout.OUTPUT_LOG

    def _file(self, entity_id: str) -> BinaryIO:
        stream = self._files.get(entity_id)
        if stream is None:
            path = self.log_path(entity_id)
            path.parent.mkdir(parents=True, exist_ok=True)
            stream = path.open("ab")
            self._files[entity_id] = stream
            self._sizes[entity_id] = stream.tell()
        return stream

    def _append(self, entity_id: str, payload: bytes) -> None:
        if not payload:
            return
        stream = self._file(entity_id)
        if self._sizes[entity_id] + len(payload) > self._max_bytes:
            path = self.log_path(entity_id)
            stream.close()
            del self._files[entity_id]
            if len(payload) > self._max_bytes:
                payload = payload[-(self._max_bytes // 2):]
            _compact(path, self._sizes[entity_id], max(0, self._max_bytes // 2 - len(payload)))
            stream = self._file(entity_id)
        stream.write(payload)
        stream.flush()
        self._sizes[entity_id] += len(payload)
        self._dirty.add(entity_id)

    def _fsync_dirty(self) -> None:
        for entity_id in list(self._dirty):
            stream = self._files.get(entity_id)
            if stream is None:
                continue
            try:
                stream.flush()
                os.fsync(stream.fileno())
            except OSError:  # silent: teardown or cleanup, best effort
                pass
        self._dirty.clear()
        self._last_fsync = self._clock()

    def write(self, entity_id: str, text: str | bytes) -> None:
        payload = text.encode("utf-8", errors="replace") if isinstance(text, str) else bytes(text)
        if not payload:
            return
        with self._lock:
            if self._closed:
                return
            buffered = self._partial.pop(entity_id, b"") + payload
            newline = buffered.rfind(b"\n")
            complete, rest = (buffered[: newline + 1], buffered[newline + 1 :]) if newline >= 0 else (b"", buffered)
            if len(rest) >= MAX_PARTIAL_LINE_BYTES:
                complete, rest = complete + rest + b"\n", b""
            if rest:
                self._partial[entity_id] = rest
            try:
                self._append(entity_id, complete)
            except OSError:  # silent: absent or unreadable; the fallback stands in
                return
            if self._clock() - self._last_fsync >= self._fsync_period_s:
                self._fsync_dirty()

    def sync(self) -> None:
        with self._lock:
            self._fsync_dirty()

    def _close_files(self) -> None:
        self._fsync_dirty()
        for stream in self._files.values():
            try:
                stream.close()
            except OSError:  # silent: teardown or cleanup, best effort
                pass
        self._files.clear()
        self._sizes.clear()

    def switch(self, new_logs_dir: Path) -> None:
        with self._lock:
            self._close_files()
            self._logs_dir = Path(new_logs_dir)

    def move(self, rename: Callable[[], Path]) -> None:
        with self._lock:
            self._close_files()
            self._logs_dir = Path(rename())

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            for entity_id, rest in list(self._partial.items()):
                try:
                    self._append(entity_id, rest + b"\n")
                except OSError:  # silent: teardown or cleanup, best effort
                    pass
            self._partial.clear()
            self._close_files()
            self._closed = True
