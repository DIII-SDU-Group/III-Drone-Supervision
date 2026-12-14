"""The Runtime API's event log and the operator's commands, into the open flight
(docs/flight-data.md "Operator commands").

The Runtime API appends its structured events (``OperatorEvent``: command
requests, decisions and results, availability, ...) to
``<III_RUNTIME_SESSION_LOG_ROOT>/sessions/<session>/runtime-api.jsonl``, one
session per Runtime API process, and names the session's boot and process in
``session.json`` beside it (``boot_id``, ``pid``, ``monotonic_ns``: its start
on that boot's monotonic clock). The daemon copies the new lines into the
open flight's ``logs/runtime_api/events.jsonl`` about every ``COPY_PERIOD_S``
and at each cut, and writes each operator command into the timeline:
``operator_command`` (``command``, ``request_id``, ``source``: ``gui``,
``cli``, ``mcp``, ...; ``client``, ``accepted``, ``reason``, ``requester``:
who asked, docs/flight-data.md "Requests") for a decision and
``operator_command_result`` (``command``, ``request_id``, ``status``,
``message``) for a result.

One read position for the whole flight-data tree (``CURSOR_NAME`` at its
root: boot, session, byte offset, the flight the last copy went into),
carried across cuts and daemon restarts: every line is copied once, into the
flight open when it was copied. Only this boot's sessions are copied into the
open flight, in their start order (a Runtime API restart within the boot:
the rest of its old session, then the new one from its start); another boot's
session never is. There is no search by time: the Pi's clock is stale until
chrony synchronizes it (2026-12-14: a first copy that searched the previous
boot's session by the new flight's stale start time copied all of it again).
At a daemon start the rest of the previous boot's sessions goes into that
boot's cut-off flight (``copy_rest_of_boot``). A session without
``session.json`` (a Runtime API older than this) is never copied.

API: ``RuntimeEventCopier(root=None, *, boot_id=read_boot_id)``;
``.available``; ``.copy_into(record)`` (never raises);
``.copy_rest_of_boot(record, boot_id)`` (never raises); ``.lock``.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from threading import Lock
from typing import Any, Callable

from . import layout

ROOT_ENVIRONMENT = "III_RUNTIME_SESSION_LOG_ROOT"
EVENTS_FILE = "runtime-api.jsonl"
SESSION_FILE = "session.json"
DIRECTORY = "runtime_api"
COPY_NAME = "events.jsonl"
# The daemon-wide read position, at the flight-data root.
CURSOR_NAME = ".runtime_events.cursor"
COPY_PERIOD_S = 5.0
# One copy reads at most this much (a backlog is copied over several periods).
MAX_COPY_BYTES = 4 << 20
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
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


def read_boot_id() -> str:
    try:
        return BOOT_ID_PATH.read_text(encoding="ascii").strip()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return ""


def cursor_path_of(record: Any) -> Path:
    """The flight-data root's cursor (``<root>/<profile>/<date>/<flight>``)."""
    return Path(record.path).parent.parent.parent / CURSOR_NAME


class RuntimeEventCopier:
    def __init__(self, root: Path | str | None = None, *, boot_id: Callable[[], str] = read_boot_id):
        configured = root if root is not None else os.environ.get(ROOT_ENVIRONMENT)
        self.root = Path(configured).expanduser() if configured else None
        self._boot_id = boot_id
        self._lock = Lock()

    @property
    def available(self) -> bool:
        return self.root is not None

    @property
    def lock(self) -> Lock:
        return self._lock

    def sessions(self, boot_id: str) -> list[dict[str, Any]]:
        """The sessions of one boot, in their start order (``session.json``)."""
        sessions_dir = self.root / "sessions" if self.root is not None else None
        if not boot_id or sessions_dir is None or not sessions_dir.is_dir():
            return []
        found = []
        for entry in sessions_dir.iterdir():
            try:
                info = json.loads((entry / SESSION_FILE).read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue  # no session.json: an older Runtime API's, never copied
            if not isinstance(info, dict) or info.get("boot_id") != boot_id:
                continue
            found.append({"id": entry.name, "path": entry / EVENTS_FILE,
                          "monotonic_ns": int(info.get("monotonic_ns") or 0)})
        return sorted(found, key=lambda session: (session["monotonic_ns"], session["id"]))

    @staticmethod
    def _read_cursor(path: Path) -> dict[str, Any]:
        try:
            cursor = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):  # silent: no cursor yet; this boot starts from its first session
            return {}
        return cursor if isinstance(cursor, dict) else {}

    def copy_into(self, record: Any) -> int:
        """Copy this boot's new events into ``record``'s logs; returns the lines copied."""
        if not self.available:
            return 0
        with self._lock:
            try:
                return self._copy(record, self._boot_id())
            except Exception:  # silent: reporting never fails its caller
                # Best effort: logging must never disturb the runtime.
                return 0

    def copy_rest_of_boot(self, record: Any, boot_id: str | None) -> int:
        """A daemon start: what the last copy of ``boot_id`` left, into its cut-off flight ``record``.

        Only when the cursor is that boot's (or, for a flight that names no
        boot, when the cursor's last copy went into it).
        """
        if not self.available:
            return 0
        with self._lock:
            try:
                cursor = self._read_cursor(cursor_path_of(record))
                boot = boot_id or (cursor.get("boot_id") if cursor.get("flight") == record.id else None)
                if not boot or cursor.get("boot_id") != boot:
                    return 0
                return self._copy(record, boot)
            except Exception:  # silent: reporting never fails its caller
                return 0

    def _copy(self, record: Any, boot: str) -> int:
        if not Path(record.path).is_dir() or not boot:
            return 0
        cursor_path = cursor_path_of(record)
        cursor = self._read_cursor(cursor_path)
        sessions = self.sessions(boot)
        if not sessions:
            return 0
        ids = [session["id"] for session in sessions]
        if cursor.get("boot_id") == boot and cursor.get("session") in ids:
            first = ids.index(cursor["session"])
            offset = int(cursor.get("offset") or 0)
        else:
            # This boot's first copy: its first session from the start.
            first, offset = 0, 0
        copied = 0
        budget = MAX_COPY_BYTES
        position = {"boot_id": boot, "session": ids[first], "offset": offset, "flight": record.id}
        for index in range(first, len(sessions)):
            start = offset if index == first else 0
            lines, end, read = self._copy_session(record, sessions[index]["path"], start, budget)
            copied += lines
            budget -= read
            position = {"boot_id": boot, "session": ids[index], "offset": end, "flight": record.id}
            if budget <= 0:
                break
        if position != cursor:
            layout.write_atomically(cursor_path, json.dumps(position) + "\n")
        return copied

    def _copy_session(self, record: Any, source: Path, offset: int, budget: int) -> tuple[int, int, int]:
        """(lines copied, the new offset, bytes read) of one session from ``offset``."""
        try:
            size = source.stat().st_size
        except OSError:  # silent: absent or unreadable (no event yet)
            return 0, offset, 0
        if size < offset:
            offset = 0  # rotated (runtime-api.1.jsonl): the new file from its start
        if size == offset or budget <= 0:
            return 0, offset, 0
        with source.open("rb") as stream:
            stream.seek(offset)
            chunk = stream.read(min(size - offset, budget))
        end = chunk.rfind(b"\n")
        if end < 0:
            return 0, offset, len(chunk)
        chunk = chunk[: end + 1]
        target = record.logs_dir / DIRECTORY
        target.mkdir(parents=True, exist_ok=True)
        with (target / COPY_NAME).open("ab") as stream:
            stream.write(chunk)
            stream.flush()
            os.fsync(stream.fileno())
        lines = chunk.decode("utf-8", errors="replace").splitlines()
        for line in lines:
            self._timeline(record, line)
        return len(lines), offset + len(chunk), len(chunk)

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
