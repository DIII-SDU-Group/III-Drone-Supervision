"""Who asked the system daemon for what: its log and the open flight (docs/flight-data.md "Requests").

Every request that can stop or change the running system or the vehicle is
attributed: the client names its requester (``iii_drone_contracts.requester``:
the client kind, user, host, pid, command line, the MCP tool, the Runtime API
client), and the daemon adds the socket peer the kernel names
(``SO_PEERCRED``: pid, uid, command line, parent), so a request of an older
client or of a script is attributed too.

Each request gets one INFO line when it starts (WARN when it is refused), with
its operation id, its arguments and its requester, and one line when it ends
(INFO done, WARN failed). The open flight's timeline gets ``system_request``
(``command``, ``operation_id``, ``outcome``: ``started``, ``accepted`` or
``refused``; ``by``, ``requester``, ``arguments``, ``error``) and, for a
request that runs, ``system_request_result`` (``outcome``: ``succeeded`` or
``failed``; ``seconds``, ``error``). A boot's ``system_request`` waits for the
flight the boot opens; a shutdown's flight ends with ``flight_closed`` naming
the operation and the requester.

API: ``peer_of(connection)``; ``attribute(request, peer)``;
``RequestLog(logger, flight_data_getter)`` with ``started``, ``refused``,
``finished``, ``answered``, ``recorded``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import socket
import struct
import time
from typing import Any, Callable, Mapping

try:
    from iii_drone_contracts import requester as requester_info
except ImportError:  # pragma: no cover - the Contracts package is an exec dependency
    requester_info = None

# The request fields that say what was asked (never the requester itself,
# timeouts or progress plumbing).
ARGUMENT_KEYS = (
    "profile", "select_nodes", "include_dependencies", "service_id", "entity_id", "reason", "force",
    "cold", "cleanup", "activate", "enabled", "check", "flights", "all", "px4_logs", "list", "operation",
)
MAX_ARGUMENT_CHARS = 1000


def peer_of(connection: Any) -> dict | None:
    """The process on the other end of a Unix socket (``SO_PEERCRED``), or None."""
    try:
        raw = connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
        pid, uid, _gid = struct.unpack("3i", raw)
    except (OSError, AttributeError, struct.error):  # silent: not a Unix socket; the client's claim stands
        return None
    peer: dict[str, Any] = {"pid": pid, "uid": uid}
    if requester_info is None:
        return peer
    peer["user"] = requester_info.user_name(uid)
    argv = requester_info.process_argv(pid)
    if argv:
        peer["command_line"] = requester_info.command_line(argv)
    parent = requester_info.describe_process(requester_info.parent_pid(pid))
    if parent:
        peer["parent"] = parent
    return peer


def attribute(request: dict, peer: Mapping[str, Any] | None) -> dict:
    """``request["requester"]``: the client's (sanitized) with the socket peer; returned."""
    claimed = request.get("requester")
    if requester_info is None:
        merged = dict(claimed) if isinstance(claimed, Mapping) else {"kind": "unknown"}
    else:
        merged = requester_info.merge_peer(claimed if isinstance(claimed, Mapping) else None, peer)
    request["requester"] = merged
    return merged


def describe(requester: Mapping[str, Any] | None) -> str:
    if requester_info is None:
        return str((requester or {}).get("kind") or "an unknown requester")
    return requester_info.describe(requester)


def arguments(request: Mapping[str, Any]) -> dict:
    """What was asked: the set fields among ``ARGUMENT_KEYS`` (and a recorded action's ``arguments``)."""
    found = {key: request[key] for key in ARGUMENT_KEYS if request.get(key) not in (None, "", [], False)}
    extra = request.get("arguments")
    if isinstance(extra, Mapping) and extra:
        found.update({str(key): value for key, value in extra.items()})
    text = json.dumps(found, default=str, sort_keys=True)
    if len(text) > MAX_ARGUMENT_CHARS:
        return {"truncated": text[: MAX_ARGUMENT_CHARS - 3] + "..."}
    return found


def _argument_text(values: Mapping[str, Any]) -> str:
    return ", ".join(f"{key}={value}" for key, value in values.items())


def subject(command: str, request: Mapping[str, Any], operation_id: str | None) -> str:
    """``shutdown (operation 3f2a, select_nodes=['x'], force=True)``."""
    parts = [f"operation {operation_id}"] if operation_id else []
    values = arguments(request)
    if values:
        parts.append(_argument_text(values))
    return f"{command} ({', '.join(parts)})" if parts else str(command)


@dataclass
class Started:
    command: str
    operation_id: str | None
    requester: dict
    arguments: dict
    at: datetime
    mono: float
    flight_id: str | None = None
    extra: dict = field(default_factory=dict)


class RequestLog:
    """One line per request in the daemon's log, and its events in the open flight."""

    def __init__(self, logger: Any, flight_data: Callable[[], Any] | None = None,
                 clock: Callable[[], datetime] | None = None, monotonic: Callable[[], float] = time.monotonic):
        self._logger = logger
        self._flight_data = flight_data or (lambda: None)
        self._clock = clock or (lambda: datetime.now(timezone.utc))
        self._monotonic = monotonic

    # -- the timeline ------------------------------------------------------------------

    def _event(self, name: str, *, at: datetime | None = None, **fields: Any) -> str | None:
        """Write ``name`` into the open flight: its id, or None when none is open."""
        controller = self._flight_data()
        writer = getattr(controller, "request_event", None)
        if not callable(writer):
            return None
        try:
            return writer(name, at=at, **{key: value for key, value in fields.items() if value not in (None, "", {}, [])})
        except Exception as exc:  # pragma: no cover - reporting never fails a request
            self._logger.warning("writing %s into the flight failed: %s", name, exc)
            return None

    def _context(self, started: Started | None) -> None:
        """The request a flight closed by it names (a shutdown's ``flight_closed``)."""
        controller = self._flight_data()
        setter = getattr(controller, "set_request_context", None)
        if not callable(setter):
            return
        try:
            setter(None if started is None else {
                "operation_id": started.operation_id, "command": started.command,
                "requested_by": describe(started.requester),
            })
        except Exception as exc:  # pragma: no cover - reporting never fails a request
            self._logger.warning("noting the running request failed: %s", exc)

    def _request_fields(self, started: Started, outcome: str, error: str | None = None) -> dict:
        return {
            "command": started.command, "operation_id": started.operation_id, "outcome": outcome,
            "by": describe(started.requester), "requester": started.requester, "arguments": started.arguments,
            "error": error, **started.extra,
        }

    # -- requests that run (lifecycle operations) --------------------------------------

    def started(self, command: str, request: Mapping[str, Any], operation_id: str | None, **extra: Any) -> Started:
        """A request starts running: one INFO line and ``system_request`` (``started``)."""
        requester = dict(request.get("requester") or {"kind": "unknown"})
        started = Started(command=str(command), operation_id=operation_id, requester=requester,
                          arguments=arguments(request), at=self._clock(), mono=self._monotonic(),
                          extra={key: value for key, value in extra.items() if value is not None})
        self._logger.info("request %s from %s", subject(started.command, request, operation_id), describe(requester))
        started.flight_id = self._event("system_request", at=started.at, **self._request_fields(started, "started"))
        self._context(started)
        return started

    def refused(self, command: str, request: Mapping[str, Any], operation_id: str | None, error: Any) -> None:
        """A request refused before it ran: one WARN line and ``system_request`` (``refused``)."""
        requester = dict(request.get("requester") or {"kind": "unknown"})
        started = Started(command=str(command), operation_id=operation_id, requester=requester,
                          arguments=arguments(request), at=self._clock(), mono=self._monotonic())
        self._logger.warning("request %s from %s refused: %s", subject(started.command, request, operation_id),
                             describe(requester), error)
        self._event("system_request", at=started.at, **self._request_fields(started, "refused", str(error)))

    def finished(self, started: Started, response: Mapping[str, Any] | None) -> None:
        """The request ended: one line (INFO done, WARN failed) and ``system_request_result``."""
        self._context(None)
        elapsed = self._monotonic() - started.mono
        ok = bool((response or {}).get("ok"))
        error = None if ok else str((response or {}).get("error") or "no reply")
        name = f"{started.command} (operation {started.operation_id})" if started.operation_id else started.command
        if ok:
            self._logger.info("request %s done: ok in %.1f s", name, elapsed)
        else:
            self._logger.warning("request %s failed in %.1f s: %s", name, elapsed, error)
        if started.flight_id is None:
            # No flight was open when it started (a boot opens one): its request first.
            started.flight_id = self._event("system_request", at=started.at,
                                            **self._request_fields(started, "started"))
            if started.flight_id is None:
                return
        self._event("system_request_result", command=started.command, operation_id=started.operation_id,
                    outcome="succeeded" if ok else "failed", seconds=round(elapsed, 1), error=error)

    # -- requests answered at once -----------------------------------------------------

    def answered(self, command: str, request: Mapping[str, Any], response: Mapping[str, Any] | None,
                 *, what: str | None = None) -> None:
        """A request answered at once (a PX4 reboot, an auto-boot switch, ...): one line, one event."""
        requester = dict(request.get("requester") or {"kind": "unknown"})
        operation_id = request.get("operation_id") or None
        ok = bool((response or {}).get("ok"))
        error = None if ok else str((response or {}).get("error") or "no reply")
        started = Started(command=what or str(command), operation_id=operation_id, requester=requester,
                          arguments=arguments(request), at=self._clock(), mono=self._monotonic())
        text = subject(started.command, request, operation_id)
        if ok:
            self._logger.info("request %s from %s accepted", text, describe(requester))
        else:
            self._logger.warning("request %s from %s refused: %s", text, describe(requester), error)
        self._event("system_request", at=started.at,
                    **self._request_fields(started, "accepted" if ok else "refused", error))

    def recorded(self, request: Mapping[str, Any]) -> dict:
        """``record_request``: an action that did not pass through the daemon, named by its client."""
        action = str(request.get("action") or "").strip()
        outcome = str(request.get("outcome") or "").strip()
        if not action or outcome not in ("started", "succeeded", "failed"):
            return {"ok": False, "error": "record_request needs an action and an outcome (started, succeeded, failed)"}
        requester = dict(request.get("requester") or {"kind": "unknown"})
        operation_id = request.get("operation_id") or None
        error = str(request["error"])[:MAX_ARGUMENT_CHARS] if request.get("error") else None
        started = Started(command=action[:200], operation_id=operation_id, requester=requester,
                          arguments=arguments(request), at=self._clock(), mono=self._monotonic())
        text = subject(started.command, request, operation_id)
        if outcome == "started":
            self._logger.info("action %s from %s", text, describe(requester))
            flight = self._event("system_request", at=started.at, **self._request_fields(started, "started"))
        else:
            name = f"{started.command} (operation {operation_id})" if operation_id else started.command
            if outcome == "succeeded":
                self._logger.info("action %s from %s succeeded", name, describe(requester))
            else:
                self._logger.warning("action %s from %s failed: %s", name, describe(requester), error)
            flight = self._event("system_request_result", at=started.at, command=started.command,
                                 operation_id=operation_id, outcome=outcome, by=describe(requester), error=error)
        return {"ok": True, "result": {"recorded": True, "flight_id": flight}}
