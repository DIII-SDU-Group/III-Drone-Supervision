"""Live progress of III's lifecycle operations, step by step (one stream for every client).

The daemon runs one lifecycle command at a time (boot, start, stop, restart
warm or cold, shutdown, service start/stop/restart, auto-boot, and the
automatic recovery of an entity that went down on its own). Each is an
operation: queued when its request arrives, running while the system manager
works through its steps, then succeeded or failed. The system manager reports
each step (``Reporter.step``): shutting entities down, opening the flight,
starting each boot-level entity and waiting for it to be ready, every node's
lifecycle transitions, waiting for the lifecycle services, verifying the
result. Every change is an event with a sequence number.

Clients follow an operation with the daemon's ``lifecycle_progress``
command (answered at once, beside a running command; a long poll with
``wait_sec``): the III CLI prints it, the Runtime API publishes it to the GUI
(``SystemDomainState.lifecycle_operation``), so they cannot drift. The
operation is ``iii.lifecycle-operation/v1`` (``iii_drone_contracts.lifecycle``);
the step states are explained in ``iii_drone_contracts.lifecycle_text``.

A client may give its own operation id (``operation_id`` in the request) so
it can follow the operation before the daemon dequeues it, a ``title`` and a
``source``. An operation with ``hold_open`` stays running after the daemon's
command until the client finishes its own steps with
``lifecycle_progress_update`` (the Runtime API's "Apply pending constants"
confirms the constants after the cold restart); a client that never does is
finished as failed after ``HOLD_OPEN_TIMEOUT_S``.
"""

from __future__ import annotations

from collections import OrderedDict, deque
from datetime import datetime, timezone
import threading
import time
from typing import Callable
import uuid

SCHEMA = "iii.lifecycle-operation/v1"
STEP_STATES = ("pending", "running", "waiting", "done", "failed", "skipped")
FINAL_STEP_STATES = ("waiting", "done", "failed", "skipped")
FINAL_STATES = ("succeeded", "failed")
KEEP_OPERATIONS = 16
MAX_EVENTS = 2000
MAX_WAIT_S = 30.0
HOLD_OPEN_TIMEOUT_S = 180.0

TITLES = {
    "boot": "Boot",
    "start": "Start",
    "stop": "Stop",
    "restart": "Restart",
    "shutdown": "Shutdown",
    "service_start": "Service start",
    "service_stop": "Service stop",
    "service_restart": "Service restart",
    # The daemon's own: an entity that went down on its own (recovery.py).
    "recover": "Automatic recovery",
}


def _iso(seconds: float | None) -> str | None:
    if seconds is None:
        return None
    return datetime.fromtimestamp(seconds, timezone.utc).isoformat().replace("+00:00", "Z")


def default_title(request: dict) -> str:
    """``Restart (cold, tf)`` from a lifecycle request."""
    command = str(request.get("command") or "")
    title = TITLES.get(command, command.replace("_", " ").capitalize() or "Lifecycle operation")
    parts = []
    if command == "restart":
        parts.append("cold" if request.get("cold") else "warm")
    if command == "start" and request.get("activate") is False:
        parts.append("configure only")
    if command == "stop" and request.get("cleanup") is False:
        parts.append("deactivate only")
    if request.get("service_id"):
        parts.append(str(request["service_id"]))
    selected = request.get("select_nodes") or []
    if selected:
        parts.append(", ".join(str(node) for node in selected))
        if request.get("include_dependencies"):
            parts.append("with dependencies")
    return title + (f" ({', '.join(parts)})" if parts else "")


def _parameters(request: dict) -> dict:
    keep = ("profile", "cold", "activate", "cleanup", "select_nodes", "include_dependencies", "service_id", "reason")
    return {key: request[key] for key in keep if key in request}


class _Step:
    __slots__ = ("id", "label", "phase", "entity", "state", "detail", "started", "ended", "started_wall", "order")

    def __init__(self, step_id: str, label: str, phase: str | None, entity: str | None, order: int):
        self.id = step_id
        self.label = label
        self.phase = phase
        self.entity = entity
        self.state = "pending"
        self.detail: str | None = None
        self.started: float | None = None
        self.ended: float | None = None
        self.started_wall: float | None = None
        self.order = order

    def as_dict(self, now: float) -> dict:
        elapsed = None
        if self.started is not None:
            elapsed = round((self.ended if self.ended is not None else now) - self.started, 3)
        return {
            "id": self.id,
            "label": self.label,
            "phase": self.phase,
            "entity": self.entity,
            "state": self.state,
            "detail": self.detail,
            "started_at": _iso(self.started_wall),
            "elapsed_s": elapsed,
        }


class _Operation:
    def __init__(self, operation_id: str, request: dict, *, wall: float, mono: float, queued_behind: str | None):
        self.id = operation_id
        self.command = str(request.get("command") or "")
        self.title = str(request.get("title") or default_title(request))
        self.source = request.get("source")
        self.parameters = _parameters(request)
        self.hold_open = bool(request.get("hold_open"))
        self.state = "queued"
        self.queued_behind = queued_behind
        self.queued_wall = wall
        self.started: float | None = None
        self.started_wall: float | None = None
        self.ended: float | None = None
        self.ended_wall: float | None = None
        self.command_ended: float | None = None
        self.phases: list[str] = []
        self.phase_meta: dict[str, dict] = {}
        self.steps: "OrderedDict[str, _Step]" = OrderedDict()
        self.result: str | None = None
        self.error: str | None = None
        self.warnings: list[str] = []
        self.seq = 0
        self.events: deque = deque(maxlen=MAX_EVENTS)

    def as_dict(self, now: float) -> dict:
        elapsed = None
        if self.started is not None:
            elapsed = round((self.ended if self.ended is not None else now) - self.started, 3)
        return {
            "schema": SCHEMA,
            "id": self.id,
            "command": self.command,
            "title": self.title,
            "state": self.state,
            "source": self.source,
            "parameters": dict(self.parameters),
            "queued_behind": self.queued_behind if self.state == "queued" else None,
            "queued_at": _iso(self.queued_wall),
            "started_at": _iso(self.started_wall),
            "finished_at": _iso(self.ended_wall),
            "elapsed_s": elapsed,
            "phases": list(self.phases),
            "steps": [step.as_dict(now) for step in self.steps.values()],
            "result": self.result,
            "error": self.error,
            "warnings": list(self.warnings),
            "seq": self.seq,
        }


class LifecycleProgress:
    """Every lifecycle operation of this daemon start (the last ``KEEP_OPERATIONS``)."""

    def __init__(
        self,
        *,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
        keep: int = KEEP_OPERATIONS,
    ):
        self._clock = clock
        self._monotonic = monotonic
        self._keep = keep
        self._cond = threading.Condition()
        self._seq = 0
        self._operations: "OrderedDict[str, _Operation]" = OrderedDict()
        self._running: str | None = None

    # -- events (lock held) -------------------------------------------------------------

    def _emit(self, operation: _Operation, kind: str, step: _Step | None = None) -> None:
        self._seq += 1
        operation.seq = self._seq
        now = self._monotonic()
        event = {
            "seq": self._seq,
            "operation_id": operation.id,
            "type": kind,
            "state": operation.state,
            "at": _iso(self._clock()),
            "elapsed_s": None if operation.started is None else round(now - operation.started, 3),
        }
        if step is not None:
            event["step"] = step.as_dict(now)
        operation.events.append(event)
        self._cond.notify_all()

    def _trim(self) -> None:
        while len(self._operations) > self._keep:
            oldest = next(iter(self._operations))
            if self._operations[oldest].state not in FINAL_STATES:
                break
            self._operations.pop(oldest)

    # -- lifecycle of an operation ----------------------------------------------------

    def queue(self, request: dict, *, queued_behind: str | None = None) -> str:
        """An operation for ``request`` (its ``operation_id``, else a new one), queued."""
        operation_id = str(request.get("operation_id") or uuid.uuid4().hex)
        with self._cond:
            if operation_id in self._operations:
                return operation_id
            operation = _Operation(
                operation_id, request, wall=self._clock(), mono=self._monotonic(), queued_behind=queued_behind,
            )
            self._operations[operation_id] = operation
            self._emit(operation, "operation")
            self._trim()
        return operation_id

    def begin(self, request: dict) -> "Reporter":
        """The operation of ``request`` starts running (queued first if it was not)."""
        operation_id = self.queue(request)
        with self._cond:
            operation = self._operations[operation_id]
            operation.state = "running"
            operation.started = self._monotonic()
            operation.started_wall = self._clock()
            self._running = operation_id
            self._emit(operation, "operation")
        return Reporter(self, operation_id)

    @property
    def seq(self) -> int:
        """The last event's number: it moves whenever any operation makes progress."""
        with self._cond:
            return self._seq

    def operation_ids(self) -> list[str]:
        with self._cond:
            return list(self._operations)

    def snapshot(self, operation_id: str | None = None) -> dict | None:
        """The operation (by id), else the running one, else the latest one."""
        with self._cond:
            self._expire_held()
            operation = self._select(operation_id)
            return None if operation is None else operation.as_dict(self._monotonic())

    def _select(self, operation_id: str | None) -> _Operation | None:
        if operation_id:
            return self._operations.get(operation_id)
        for operation in reversed(self._operations.values()):
            if operation.state in ("running", "queued"):
                return operation
        return next(reversed(self._operations.values()), None) if self._operations else None

    def follow(self, operation_id: str | None = None, *, since: int = 0, wait_sec: float = 0.0) -> dict:
        """``{"operation", "events", "seq"}``: the operation and its events after ``since``.

        Waits up to ``wait_sec`` (bounded) for a new event when there is none;
        an operation id that is not known yet (the request is on its way) is
        waited for too.
        """
        deadline = self._monotonic() + max(0.0, min(float(wait_sec or 0.0), MAX_WAIT_S))
        with self._cond:
            while True:
                self._expire_held()
                operation = self._select(operation_id)
                events = []
                if operation is not None:
                    events = [event for event in operation.events if event["seq"] > since]
                final = operation is not None and operation.state in FINAL_STATES
                remaining = deadline - self._monotonic()
                # A named operation that ended has nothing more to say; a
                # follower of "the latest" waits for the next operation.
                if events or (final and operation_id) or remaining <= 0:
                    break
                self._cond.wait(timeout=min(remaining, 1.0))
            return {
                "operation": None if operation is None else operation.as_dict(self._monotonic()),
                "events": events,
                "seq": self._seq,
            }

    # -- held-open operations (a client's own steps) -------------------------------------

    def _expire_held(self) -> None:
        now = self._monotonic()
        for operation in self._operations.values():
            if (
                operation.state == "running"
                and operation.command_ended is not None
                and now - operation.command_ended > HOLD_OPEN_TIMEOUT_S
            ):
                self._finish_locked(
                    operation, ok=False,
                    error=f"the client that asked for it did not finish its own steps within {HOLD_OPEN_TIMEOUT_S:.0f} s",
                )

    def update(self, operation_id: str, *, steps: list[dict] | None = None, finish: dict | None = None) -> dict:
        """``lifecycle_progress_update``: a client's own steps of a held-open operation, and its end."""
        with self._cond:
            operation = self._operations.get(operation_id)
            if operation is None:
                raise KeyError(f"no lifecycle operation {operation_id}")
            if operation.state in FINAL_STATES:
                return operation.as_dict(self._monotonic())
            reporter = Reporter(self, operation_id)
            for item in steps or []:
                if not isinstance(item, dict) or not item.get("key"):
                    continue
                if item.get("phase"):
                    reporter._phase_locked(operation, str(item["phase"]))
                reporter._step_locked(
                    operation, str(item["key"]), item.get("label"), item.get("state"), item.get("detail"),
                    item.get("entity"), phase=item.get("phase"),
                )
            if finish is not None:
                self._finish_locked(
                    operation, ok=bool(finish.get("ok")), error=finish.get("error"), result=finish.get("result"),
                )
            return operation.as_dict(self._monotonic())

    # -- end -------------------------------------------------------------------------------

    def _finish_locked(self, operation: _Operation, *, ok: bool, error: str | None = None,
                       result: str | None = None) -> None:
        now = self._monotonic()
        for step in operation.steps.values():
            if step.state == "pending":
                step.state = "skipped"
                step.detail = step.detail or ("not reached" if not ok else "not needed")
                self._emit(operation, "step", step)
            elif step.state == "running":
                if ok:
                    step.state = "waiting"
                else:
                    step.state = "skipped"
                    step.detail = f"interrupted: {step.detail}" if step.detail else "interrupted"
                step.ended = now
                self._emit(operation, "step", step)
        operation.state = "succeeded" if ok else "failed"
        operation.error = None if ok else (error or operation.error or "the operation failed")
        if result:
            operation.result = result
        operation.ended = now
        operation.ended_wall = self._clock()
        if self._running == operation.id:
            self._running = None
        self._emit(operation, "operation")
        self._trim()


class Reporter:
    """One operation's steps, reported by the system manager (thread-safe)."""

    def __init__(self, progress: LifecycleProgress | None, operation_id: str | None):
        self._progress = progress
        self.operation_id = operation_id
        self._phase: str | None = None

    def __bool__(self) -> bool:
        return self._progress is not None

    def _operation(self) -> _Operation | None:
        if self._progress is None:
            return None
        return self._progress._operations.get(self.operation_id)

    # -- phases ------------------------------------------------------------------------------

    def phase(self, name: str, *, operation: str | None = None, final_transition: str | None = None,
              expects_exits: bool = False) -> None:
        """The steps that follow belong to phase ``name`` (Shut down, Boot, Stop, Start, ...).

        ``operation`` (bringup or bringdown) and ``final_transition`` (config,
        active or shutdown) say when a node's step is done; in a phase that
        ``expects_exits`` a process exit is no failure.
        """
        if self._progress is None:
            return
        with self._progress._cond:
            operation_record = self._operation()
            if operation_record is None:
                return
            self._phase_locked(operation_record, name)
            operation_record.phase_meta[name] = {
                "operation": operation, "final_transition": final_transition, "expects_exits": expects_exits,
            }

    def _phase_locked(self, operation: _Operation, name: str) -> None:
        self._phase = name
        if name not in operation.phases:
            operation.phases.append(name)

    @property
    def current_phase(self) -> str | None:
        return self._phase

    def phase_meta(self) -> dict:
        operation = self._operation()
        if operation is None or self._phase is None:
            return {}
        return dict(operation.phase_meta.get(self._phase) or {})

    # -- steps -------------------------------------------------------------------------------

    def _step_id(self, key: str, phase: str | None) -> str:
        return f"{phase}/{key}" if phase else key

    def _step_locked(self, operation: _Operation, key: str, label: str | None, state: str | None,
                     detail: str | None, entity: str | None, *, phase: str | None = None,
                     only_if: tuple[str, ...] | None = None) -> dict | None:
        phase = phase if phase is not None else self._phase
        step_id = self._step_id(key, phase)
        step = operation.steps.get(step_id)
        created = step is None
        if step is None:
            step = _Step(step_id, str(label or key), phase, entity, len(operation.steps))
            operation.steps[step_id] = step
        elif only_if is not None and step.state not in only_if:
            return None
        changed = False
        if label is not None and str(label) != step.label:
            step.label = str(label)
            changed = True
        if entity is not None and step.entity != entity:
            step.entity = entity
        if state is not None and state != step.state:
            if state not in STEP_STATES:
                raise ValueError(f"unknown step state {state!r}")
            now = self._progress._monotonic()
            if state == "running" and step.started is None:
                step.started = now
                step.started_wall = self._progress._clock()
            if state in FINAL_STEP_STATES:
                if step.started is None and state != "skipped":
                    step.started = now
                    step.started_wall = self._progress._clock()
                step.ended = now
            elif state in ("running", "pending"):
                step.ended = None
                if state == "pending":
                    step.started = None
                    step.started_wall = None
            step.state = state
            changed = True
        if detail is not None and detail != step.detail:
            step.detail = detail
            changed = True
        if changed or created:
            self._progress._emit(operation, "step", step)
        return step.as_dict(self._progress._monotonic())

    def step(self, key: str, label: str | None = None, state: str | None = None, detail: str | None = None,
             *, entity: str | None = None, phase: str | None = None,
             only_if: tuple[str, ...] | None = None) -> dict | None:
        """Create or update a step of the current phase (``only_if``: only from these states)."""
        if self._progress is None:
            return None
        with self._progress._cond:
            operation = self._operation()
            if operation is None or operation.state in FINAL_STATES:
                return None
            return self._step_locked(operation, key, label, state, detail, entity, phase=phase, only_if=only_if)

    def steps(self, phase: str | None = None) -> dict[str, dict]:
        """``{key: step}`` of a phase (the current one by default)."""
        if self._progress is None:
            return {}
        with self._progress._cond:
            operation = self._operation()
            if operation is None:
                return {}
            phase = phase if phase is not None else self._phase
            prefix = f"{phase}/" if phase else ""
            now = self._progress._monotonic()
            return {
                step_id[len(prefix):]: step.as_dict(now)
                for step_id, step in operation.steps.items()
                if step.phase == phase
            }

    def entity_exited(self, entity: str, detail: str) -> None:
        """A process exited: its step in a phase that brings it up fails (it is not up)."""
        if self._progress is None:
            return
        with self._progress._cond:
            operation = self._operation()
            if operation is None or operation.state in FINAL_STATES or self._phase is None:
                return
            meta = operation.phase_meta.get(self._phase) or {}
            if meta.get("expects_exits"):
                return
            for step in list(operation.steps.values()):
                if step.phase == self._phase and step.entity == entity and step.state in ("running", "done", "waiting"):
                    self._step_locked(operation, step.id[len(self._phase) + 1:], None, "failed", detail, None)

    def warn(self, text: str) -> None:
        if self._progress is None or not text:
            return
        with self._progress._cond:
            operation = self._operation()
            if operation is None or text in operation.warnings:
                return
            operation.warnings.append(text)
            self._progress._emit(operation, "operation")

    def result(self, text: str) -> None:
        if self._progress is None:
            return
        with self._progress._cond:
            operation = self._operation()
            if operation is not None:
                operation.result = text

    def finish(self, *, ok: bool, error: str | None = None, result: str | None = None) -> None:
        """The daemon's command ended; a held-open operation waits for its client."""
        if self._progress is None:
            return
        with self._progress._cond:
            operation = self._operation()
            if operation is None or operation.state in FINAL_STATES:
                return
            if operation.hold_open and ok:
                operation.command_ended = self._progress._monotonic()
                if result:
                    operation.result = result
                self._progress._emit(operation, "operation")
                return
            self._progress._finish_locked(operation, ok=ok, error=error, result=result)


NULL_REPORTER = Reporter(None, None)


def response_outcome(response: dict | None) -> tuple[bool, str | None]:
    """``(ok, error)`` of a daemon reply to a lifecycle command."""
    if not isinstance(response, dict):
        return False, "no reply"
    if not response.get("ok"):
        return False, str(response.get("error") or "the command was refused")
    result = response.get("result")
    if isinstance(result, dict) and result.get("success") is False:
        return False, str(result.get("error") or "the command did not succeed")
    if isinstance(result, dict) and result.get("booted") is False:
        return False, str(result.get("error") or "III is not booted")
    return True, None
