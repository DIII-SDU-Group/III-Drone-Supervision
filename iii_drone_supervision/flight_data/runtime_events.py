"""The Runtime API's event log and the operator's commands, into the open flight
(docs/flight-data.md "Operator commands").

The Runtime API appends its structured events (``OperatorEvent``: command
requests, decisions and results, availability, ...) to
``<III_RUNTIME_SESSION_LOG_ROOT>/sessions/<session>/runtime-api.jsonl``, one
session per Runtime API process. The daemon copies the new lines of the
newest session into ``<flight>/logs/runtime_api/events.jsonl`` about every
``COPY_PERIOD_S`` and at each cut, and writes each operator command into the
timeline: ``operator_command`` (``command``, ``request_id``, ``source``:
``gui``, ``cli``, ``mcp``, ...; ``client``, ``accepted``, ``reason``,
``requester``: who asked, docs/flight-data.md "Requests") for a
decision and ``operator_command_result`` (``command``, ``request_id``,
``status``, ``message``) for a result. The read position (session and byte
offset) is kept in ``logs/runtime_api/.events.cursor``, so a daemon restart
resumes where the last copy ended.

API: ``RuntimeEventCopier(root=None)``; ``.available``;
``.copy_into(record)`` (never raises); ``.lock``.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from threading import Lock
from typing import Any

from . import layout

ROOT_ENVIRONMENT = "III_RUNTIME_SESSION_LOG_ROOT"
EVENTS_FILE = "runtime-api.jsonl"
DIRECTORY = "runtime_api"
COPY_NAME = "events.jsonl"
CURSOR_NAME = ".events.cursor"
COPY_PERIOD_S = 5.0
# One copy reads at most this much (a backlog is copied over several periods).
MAX_COPY_BYTES = 4 << 20
CLIENT_SOURCES = {
    "iii-gc-v2-browser": "gui",
    "remote-cli": "cli",
    "iii-mcp": "mcp",
    "iii-config-sync": "sync",
}


def source_of(client: Any) -> str:
    text = str(client or "")
    if text in CLIENT_SOURCES:
        return CLIENT_SOURCES[text]
    if text.startswith("iii-gc"):
        return "gui"
    if "mcp" in text:
        return "mcp"
    return text or "runtime"


class RuntimeEventCopier:
    def __init__(self, root: Path | str | None = None):
        configured = root if root is not None else os.environ.get(ROOT_ENVIRONMENT)
        self.root = Path(configured).expanduser() if configured else None
        self._lock = Lock()

    @property
    def available(self) -> bool:
        return self.root is not None

    @property
    def lock(self) -> Lock:
        return self._lock

    def _newest_session(self) -> Path | None:
        sessions = self.root / "sessions" if self.root is not None else None
        if sessions is None or not sessions.is_dir():
            return None
        newest, newest_time = None, -1.0
        for entry in sessions.iterdir():
            path = entry / EVENTS_FILE
            try:
                modified = path.stat().st_mtime
            except OSError:
                continue
            if modified > newest_time:
                newest, newest_time = path, modified
        return newest

    def copy_into(self, record: Any) -> int:
        """Copy the new events into ``record``'s logs; returns the lines copied."""
        if not self.available:
            return 0
        with self._lock:
            try:
                return self._copy(record)
            except Exception:  # silent: reporting never fails its caller
                # Best effort: logging must never disturb the runtime.
                return 0

    def _copy(self, record: Any) -> int:
        target = record.logs_dir / DIRECTORY
        if not record.path.is_dir():
            return 0
        source = self._newest_session()
        if source is None:
            return 0
        cursor_path = target / CURSOR_NAME
        try:
            cursor = json.loads(cursor_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            cursor = None
        session = source.parent.name
        if isinstance(cursor, dict) and cursor.get("session") == session:
            offset = int(cursor.get("offset") or 0)
        elif isinstance(cursor, dict) and cursor.get("session"):
            offset = 0  # the Runtime API restarted: its new session from the start
        else:
            # The flight's first copy: from the flight's start on.
            offset = self._offset_at(source, record.started_at)
        try:
            size = source.stat().st_size
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return 0
        if size < offset:
            offset = 0
        if size == offset:
            if cursor is None:
                target.mkdir(parents=True, exist_ok=True)
                layout.write_atomically(cursor_path, json.dumps({"session": session, "offset": offset}) + "\n")
            return 0
        with source.open("rb") as stream:
            stream.seek(offset)
            chunk = stream.read(min(size - offset, MAX_COPY_BYTES))
        end = chunk.rfind(b"\n")
        if end < 0:
            return 0
        chunk = chunk[: end + 1]
        target.mkdir(parents=True, exist_ok=True)
        with (target / COPY_NAME).open("ab") as stream:
            stream.write(chunk)
            stream.flush()
            os.fsync(stream.fileno())
        lines = chunk.decode("utf-8", errors="replace").splitlines()
        for line in lines:
            self._timeline(record, line)
        layout.write_atomically(cursor_path, json.dumps({"session": session, "offset": offset + len(chunk)}) + "\n")
        return len(lines)

    @staticmethod
    def _offset_at(source: Path, started: Any) -> int:
        """The byte offset of the first event at or after ``started``."""
        if started is None:
            return 0
        offset = 0
        try:
            with source.open("rb") as stream:
                for raw in stream:
                    try:
                        moment = layout.parse_iso8601((json.loads(raw).get("event") or {}).get("timestamp"))
                    except (ValueError, AttributeError):
                        moment = None
                    if moment is not None and moment >= started:
                        return offset
                    offset += len(raw)
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return 0
        return offset

    @staticmethod
    def _timeline(record: Any, line: str) -> None:
        try:
            event = (json.loads(line) or {}).get("event") or {}
        except (ValueError, AttributeError):  # silent: not a valid value; the fallback stands in
            return
        category = event.get("category")
        details = event.get("details") or {}
        at = layout.parse_iso8601(event.get("timestamp"))
        if category == "command_decision":
            client = details.get("client_label")
            record.event(
                "operator_command",
                at=at,
                command=event.get("command_id"),
                request_id=event.get("request_id"),
                source=source_of(client),
                client=client,
                accepted=bool(details.get("accepted")),
                **({"reason": details["reason"]} if details.get("reason") else {}),
                # Who asked (docs/flight-data.md "Requests"): the HTTP request's requester.
                **({"requester": details["requester"]} if isinstance(details.get("requester"), dict) else {}),
            )
        elif category == "command_result":
            record.event(
                "operator_command_result",
                at=at,
                command=event.get("command_id"),
                request_id=event.get("request_id"),
                status=details.get("status"),
                **({"message": details["message"]} if details.get("message") else {}),
            )
