"""The flight's III parameters (docs/flight-data.md "Parameters").

The configuration server (a boot-level entity) is the source of truth: it
publishes its complete active set and one document per tuning WAL record
(``iii_drone_configuration.flight_record_feed``). ``ParameterRecorder``
writes them into the open flight:

- ``parameters/active.yaml``: the active set in force when the flight opened
  (or, when the server was not up yet, e.g. right after III boot, as soon as
  it publishes): every managed parameter value, the set's name, source file
  and SHA-256, the revision and the boot-only values pending a restart;
  flight.yaml gets a ``parameters`` summary and the timeline
  ``parameters_recorded``; ``parameters_pending_at_boot`` when the server
  started in this flight with values pending (a new boot puts the pending
  values in force first, so this means they are not in force);
- ``parameters/updates.jsonl``: every update during the flight, one line per
  WAL record (time, source: GUI, CLI, MCP, sync, ..., result per parameter:
  applied live, saved for its node's start, pending boot-only, rejected), and
  a ``parameter_updated`` timeline event each; a change of the active set
  without a WAL record (another set selected, the server restarted) is an
  ``active_set`` line (and ``parameter_set_changed`` when the set changed).

Updates from before the flight (the topic's transient-local history after a
daemon restart) are not the flight's and are skipped; each WAL record is
written once.

API: ``ParameterRecorder(now)``; ``.attach(record)`` (flight opened; None at a
close), ``.on_active_set(document)``, ``.on_update(document)`` (any thread),
``.status()``.
"""

from __future__ import annotations

from datetime import datetime, timedelta
import json
import os
from threading import RLock
from typing import Any, Callable, Mapping

import yaml

from . import layout

PARAMETERS_DIRECTORY = "parameters"
ACTIVE_FILE = "active.yaml"
UPDATES_FILE = "updates.jsonl"
# Timeline events name at most this many changes (updates.jsonl has all).
TIMELINE_CHANGES = 20
# An update stamped this much before the flight's start still belongs to it
# (the server stamps it, the daemon opens the flight).
START_TOLERANCE = timedelta(seconds=1)
_ACTIVE_KEYS = ("parameter_set", "default_parameter_set", "source_file", "source_file_sha256",
                "server_started_at", "pending_boot_values")


def _identity(document: Mapping[str, Any]) -> dict:
    return {key: document.get(key) for key in _ACTIVE_KEYS}


class ParameterRecorder:
    def __init__(self, now: Callable[[], datetime]):
        self._now = now
        self._lock = RLock()
        self._record: Any = None
        self._latest: dict | None = None
        self._written: dict | None = None
        self._seen: set[tuple] = set()
        self._updates = 0
        self._last_error: str | None = None

    # -- the flight --------------------------------------------------------------

    def attach(self, record: Any) -> None:
        with self._lock:
            self._record = record
            self._written = None
            self._seen = set()
            self._updates = 0
            if record is not None and self._latest is not None:
                self._write_active(self._latest)

    # -- inputs ------------------------------------------------------------------

    def on_active_set(self, document: Mapping[str, Any]) -> None:
        if not isinstance(document, Mapping) or not isinstance(document.get("values"), Mapping):
            return
        with self._lock:
            self._latest = dict(document)
            if self._record is None:
                return
            if self._written is None:
                self._write_active(self._latest)
            elif _identity(self._written) != _identity(document):
                self._note_active_change(self._written, document)
                self._written = dict(document)

    def on_update(self, document: Mapping[str, Any]) -> None:
        if not isinstance(document, Mapping):
            return
        with self._lock:
            record = self._record
            if record is None:
                return
            key = (document.get("session_id"), document.get("wal_sequence"))
            if key in self._seen:
                return
            stamp = layout.parse_iso8601(document.get("t"))
            started = record.started_at
            if stamp is not None and started is not None and stamp < started - START_TOLERANCE:
                return  # history from before this flight
            self._seen.add(key)
            self._append(record, dict(document))
            self._updates += 1
            changes = list(document.get("changes") or [])
            record.event(
                "parameter_updated",
                at=self._now(),
                source=document.get("source"),
                kind=document.get("kind"),
                revision=document.get("revision"),
                wal_sequence=document.get("wal_sequence"),
                changes=[
                    {key: change.get(key) for key in ("name", "old", "new", "result")}
                    for change in changes[:TIMELINE_CHANGES]
                ],
                **({"more_changes": len(changes) - TIMELINE_CHANGES} if len(changes) > TIMELINE_CHANGES else {}),
                **({"reason": document["reason"]} if document.get("reason") else {}),
            )

    # -- writing -----------------------------------------------------------------

    def _directory(self, record: Any):
        directory = record.path / PARAMETERS_DIRECTORY
        directory.mkdir(parents=True, exist_ok=True)
        return directory

    def _write_active(self, document: Mapping[str, Any]) -> None:
        record = self._record
        try:
            body = dict(document)
            body["recorded_at"] = layout.iso8601(self._now())
            layout.write_atomically(
                self._directory(record) / ACTIVE_FILE,
                yaml.safe_dump(body, sort_keys=False, default_flow_style=False, width=1000, allow_unicode=True),
            )
            self._written = dict(document)
            pending = sorted((document.get("pending_boot_values") or {}).keys())
            record.update(parameters={
                "parameter_set": document.get("parameter_set"),
                "source_file": document.get("source_file"),
                "source_file_sha256": document.get("source_file_sha256"),
                "revision": document.get("revision"),
                "count": len(document.get("values") or {}),
                "pending_boot": pending,
            })
            record.event(
                "parameters_recorded",
                at=self._now(),
                parameter_set=document.get("parameter_set"),
                revision=document.get("revision"),
                values=len(document.get("values") or {}),
                pending_boot=pending,
            )
            server_started = layout.parse_iso8601(document.get("server_started_at"))
            started = record.started_at
            if pending and server_started is not None and started is not None and server_started >= started - START_TOLERANCE:
                record.event(
                    "parameters_pending_at_boot",
                    at=self._now(),
                    names=pending,
                    detail="the server started in this flight with boot-only values pending a "
                           "restart (a new boot puts them in force; these are not): a running node "
                           "holds another value, or the server restarted within the boot",
                )
            self._last_error = None
        except Exception as exc:
            self._last_error = f"recording the active parameter set: {exc}"
            raise

    def _note_active_change(self, before: Mapping[str, Any], after: Mapping[str, Any]) -> None:
        record = self._record
        line = {
            "kind": "active_set",
            "t": after.get("published_at"),
            "parameter_set": after.get("parameter_set"),
            "previous_parameter_set": before.get("parameter_set"),
            "source_file": after.get("source_file"),
            "source_file_sha256": after.get("source_file_sha256"),
            "revision": after.get("revision"),
            "server_started_at": after.get("server_started_at"),
            "pending_boot": sorted((after.get("pending_boot_values") or {}).keys()),
        }
        self._append(record, line)
        if after.get("parameter_set") != before.get("parameter_set"):
            record.event(
                "parameter_set_changed",
                at=self._now(),
                parameter_set=after.get("parameter_set"),
                previous=before.get("parameter_set"),
                revision=after.get("revision"),
            )

    def _append(self, record: Any, line: Mapping[str, Any]) -> None:
        path = self._directory(record) / UPDATES_FILE
        created = not path.exists()
        with path.open("ab") as stream:
            stream.write((json.dumps(line, separators=(", ", ": "), default=str) + "\n").encode("utf-8"))
            stream.flush()
            os.fsync(stream.fileno())
        if created:
            layout.fsync_directory(path.parent)

    def status(self) -> dict:
        with self._lock:
            latest = self._latest or {}
            return {
                "active_set_received": self._latest is not None,
                "parameter_set": latest.get("parameter_set"),
                "revision": latest.get("revision"),
                "pending_boot": sorted((latest.get("pending_boot_values") or {}).keys()),
                "recorded": self._written is not None,
                "updates": self._updates,
                "error": self._last_error,
            }
