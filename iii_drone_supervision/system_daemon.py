"""Background daemon exposing the III system manager over a Unix socket.

It also owns flight data (``flight_data.controller``, docs/flight-data.md):
``{"command": "flight_data_status"}`` and ``flight_data`` in the ``status``
reply carry the open flight, recording, PX4 link, PX4 logs and storage.
``{"command": "flight_data_px4_download", "flights": [<id>, ...]}`` (or
``"all": true``) asks the daemon to download those flights' PX4 logs still on
PX4 (``iii flight-data pull``); ``"px4_logs": [<selector>, ...]`` also names
PX4 logs (``{"kind": "latest" | "latest_flown"}``, ``{"kind": "id", "id": n}``,
``{"kind": "time", "time": ISO, "tolerance_seconds": s}``), also logs of no
flight, downloaded into ``<profile>/px4-only``; ``"list": true`` only lists
PX4's logs into the request (``iii flight-data px4-logs``). It answers at
once, refused unless the aircraft is disarmed and landed (downloads also
unless III's arming authority, a boot entity, reports and is registered with
PX4, i.e. III is booted and PX4 is on the DDS agent).
A flight it cannot serve (another profile's, no such flight, the open one) is
skipped with its reason (``skipped``) and the rest is downloaded::

    {"ok": true, "result": {"request": {"id": ..., "state": "queued", ...}}}
    {"ok": true, "result": {"request": {...}, "skipped": [{"flight_id": ..., "reason": "other_profile", "detail": ...}]}}
    {"ok": false, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "the aircraft is armed"}
    {"ok": false, "code": "PX4_LOG_ARMING_CHECK_NOT_RUNNING", "error": "III's arming authority has not reported ..."}

``{"command": "flight_data_cut", "note": "battery swap"}`` cuts the open
flight at once (``iii flight-data cut``, the GUI's "Cut flight"): closed
cleanly, the next one opened; refused while PX4 reports the aircraft armed
or in the air, or a mission or custom operation is active::

    {"ok": true, "result": {"closed": <id>, "opened": <id>}}
    {"ok": false, "code": "FLIGHT_CUT_REFUSED", "error": "the aircraft is armed: disarm first"}

While a PX4 log downloads, ``restart``, ``shutdown``, ``kill_session``,
``service_stop`` and ``service_restart`` are refused (they could stop the
arming authority or the DDS agent)::

    {"ok": false, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS",
     "error": "PX4 log still downloading: <file>, 40 % of 16.0 MB, about 42 s left; ...",
     "px4_log": {...}}

``kill_session`` does nothing else: the CLI asks before it kills the tmux
session.

``{"command": "px4_reboot", "force": false, "check": false}`` reboots the
flight controller through the PX4 link (``iii px4 reboot``); it answers at
once and is refused unless PX4 reports disarmed and landed (``force``
overrides only a state PX4 has not reported), no mission or custom
operation is active, no PX4 log downloads, no lifecycle command is queued
or running and III's flight stack is stopped::

    {"ok": true, "result": {"allowed": true, "refusals": [], "px4_reboot": {"state": "sending", ...}}}
    {"ok": false, "code": "PX4_REBOOT_REFUSED", "error": "...", "refusals": [{"code", "reason", "resolve", "overridable"}]}

``"check": true`` only reports the refusals. ``{"command":
"px4_reboot_status"}`` follows the reboot (``px4_reboot`` in the
``flight_data`` status too); ``boot``, ``start`` and ``restart`` are refused
while it runs (``PX4_REBOOT_IN_PROGRESS``).

The daemon holds arming at III's arming authority (``arming_holds``,
docs/runtime-launch-and-node-graph.md "Arming authority") while a lifecycle
command runs (``system_daemon/lifecycle/<n>``, an operation hold that ends at
the command's timeout), a PX4 log downloads and the flight controller
reboots; ``arming`` in the ``status`` reply is the authority's PX4
registration and active holds. A lifecycle command whose hold cannot reach
the authority still runs (boot starts the authority; the others are recovery
actions or are refused in flight anyway): its reply's ``arming_hold`` says so
and the daemon logs a WARN.

Lifecycle commands are refused in flight (``lifecycle_gate``, arming audit D1
and D9): on ``real`` and ``opti_track`` the whole-stack ``stop`` and
``restart``, every ``shutdown`` and stopping or restarting ``micro_ros_agent``
or ``arming_authority`` while PX4 reports the aircraft armed or in the air
(``"force": true`` overrides only a state PX4 has not reported), and stopping
``arming_authority`` while another owner holds arming (never overridden)::

    {"ok": false, "code": "LIFECYCLE_REFUSED_IN_FLIGHT", "error": "...", "refusals": [...], "overridable": false}

``{"command": "lifecycle_check", "operation": <command or daemon_stop |
daemon_restart>, ...}`` answers that rule at once without running anything
(``iii system daemon stop|restart`` and the Runtime API's daemon route ask it
before systemd stops the daemon)::

    {"ok": true, "result": {"allowed": true, "refusals": [], "forced": []}}

It also owns live visualization (``visualization.controller``,
docs/live-visualization.md): ``{"command": "viz_start", "profile": <name>}``,
``{"command": "viz_stop"}`` and ``{"command": "viz_status"}``, answered at
once, and ``visualization`` in the ``status`` reply.

Every lifecycle command (``boot``, ``start``, ``stop``, ``restart``,
``shutdown``, ``service_start``, ``service_stop``, ``service_restart``, an
auto-boot attempt, and an automatic recovery attempt) is an operation of steps (``lifecycle_progress``,
``iii.lifecycle-operation/v1``): queued when its request arrives, then running
step by step (shutting entities down, opening the flight, each boot-level
entity starting and becoming ready, each node's lifecycle transitions, waiting
for the lifecycle services, verifying the result), then succeeded or failed.
A request may carry its own ``operation_id``, a ``title`` and a ``source``;
the reply's result carries ``operation_id``. ``{"command":
"lifecycle_progress", "operation_id": <id or omitted for the running or
latest one>, "since": <seq>, "wait_sec": <s>}`` answers at once, beside a
running command (a long poll of up to 30 s for the next event)::

    {"ok": true, "result": {"operation": {...}, "events": [{"seq", "type", "step", ...}], "seq": 42}}

``{"command": "lifecycle_progress_update", "operation_id", "steps": [{"key",
"label", "state", "detail", "phase"}], "finish": {"ok", "error", "result"}}``
adds a client's own steps to an operation it asked for with ``"hold_open":
true`` and ends it (the Runtime API's "Apply pending constants").

Automatic recovery (``recovery``, docs/supervision-and-process-management.md
section 10): an entity the operator started that goes down on its own (its
process exits, or its wrapper sees its process exit or its monitor topic go
silent) is brought back by the daemon. When no lifecycle command is queued or
running, each due attempt runs as a lifecycle operation ``recover`` (source
``auto-recovery``, title ``Automatic recovery (<entity>, attempt n of 5)``),
without an arming hold; a PX4 reboot waits for it like for any lifecycle
command. ``recovery`` in the ``status`` and ``runtime_status`` replies has
each entity's state.

Auto-boot (``autoboot``): when the daemon starts on a host with a provisioned
aircraft profile it boots III (never starts the stack), retrying a failed boot
a bounded number of times. An explicit ``shutdown`` holds III down through
later daemon starts of the same OS boot until the next explicit ``boot``; a
power cycle clears it (``shutdown_hold_cleared`` in the timeline of the next
flight the daemon opens). ``{"command":
"autoboot"}`` reports it and ``{"command": "autoboot", "enabled": false}``
switches it (persisted), answered at once; ``autoboot`` is also in the
``ping``, ``status`` and ``runtime_status`` replies::

    {"ok": true, "result": {"autoboot": {"enabled": true, "state": "booted", "settled": true, ...}}}

Who asked (``request_record``, docs/flight-data.md "Requests"): every
state-changing request may carry a ``requester`` (``iii_drone_contracts.requester``:
kind, user, host, pid, command line, MCP tool, Runtime API client); the daemon
adds the socket peer (``SO_PEERCRED``) and logs one line per request with its
operation id, arguments and requester (WARN when refused) and writes
``system_request`` / ``system_request_result`` into the open flight. A
``lifecycle_check`` with ``"announce": true`` (``daemon_stop`` or
``daemon_restart``, optional ``window_s``) names who stops the daemon next.
``{"command": "record_request", "action", "outcome": "started" | "succeeded"
| "failed", "arguments", "operation_id", "error", "requester"}`` records an
action a client took past the daemon (an MCP tool's PX4 command, a CLI
gripper command), answered at once::

    {"ok": true, "result": {"recorded": true, "flight_id": "2026-12-12_11-50-02Z"}}
"""

from __future__ import annotations

import asyncio
import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import inspect
import json
import logging
import os
from pathlib import Path
from queue import Empty, Queue
import signal
import socketserver
import sys
from threading import Event, Lock, Thread
import time

from . import autoboot as autoboot_policy
from . import lifecycle_gate
from . import request_record
from . import setup_drift
from .arming_holds import ArmingHolds
from .lifecycle_progress import LifecycleProgress, response_outcome
from .system_manager import SystemManager
from .system_spec import resolve_runtime_dir
# A daemon stop announced this long ago or less names its requester when the
# daemon stops (systemd stops it right after the announcement).
from .flight_data.controller import DAEMON_STOP_ANNOUNCEMENT_S, FlightDataController
from .visualization import controller as visualization
from .log_retention import (
    BoundedLogStream,
    DEFAULT_DAEMON_LOG_MAX_BYTES,
    configured_max_bytes,
    write_bounded_log,
)
from .log_setup import configure_daemon_logging, get_logger

LOGGER = get_logger("iii.daemon")
# Requests of a handler without a daemon runtime (tests): logged, no flight.
_REQUESTS = request_record.RequestLog(LOGGER)


class _DaemonStopLogs(logging.Filter):
    """At a daemon stop, launch's SIGTERM handler logs four ERROR lines ("user
    interrupted with ctrl-\\ (SIGTERM)", "using SIGTERM can result in orphaned
    processes", "make sure no processes launched are still running", "run task
    was canceled"). The stop is expected: one INFO line instead."""

    SIGTERM_TEXTS = (
        "using SIGTERM can result in orphaned processes",
        "make sure no processes launched are still running",
        "run task was canceled",
    )

    def __init__(self) -> None:
        super().__init__()
        self.stopping = False

    def filter(self, record: logging.LogRecord) -> bool:
        if not self.stopping:
            return True
        message = record.getMessage()
        if message.startswith("user interrupted with ctrl-"):
            record.levelno, record.levelname = logging.INFO, "INFO"
            record.msg, record.args = "the daemon stops: ending the launched processes", ()
            return True
        return not any(text in message for text in self.SIGTERM_TEXTS)


def _closed_loop_unraisable_hook(previous):
    """The launch's subprocess transports collected after the daemon's event
    loop closed raise "Event loop is closed" in ``__del__`` (a 15-line
    traceback each, 14 at a stop): one DEBUG line each instead."""

    def hook(unraisable) -> None:
        exc = unraisable.exc_value
        if isinstance(exc, RuntimeError) and str(exc) == "Event loop is closed":
            LOGGER.debug("transport collected after the event loop closed: %r", unraisable.object)
            return
        previous(unraisable)

    return hook


def default_socket_path() -> Path:
    configured = Path(resolve_runtime_dir()) / "system_manager.sock"
    configured.parent.mkdir(parents=True, exist_ok=True)
    return configured


@contextmanager
def _daemon_lock(socket_path: Path):
    lock_path = socket_path.with_name(f"{socket_path.stem}.lock")
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    lock_file = open(lock_path, "w", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock_file.close()
        raise RuntimeError(
            f"System daemon is already running; lock is held at {lock_path}"
        ) from exc

    try:
        lock_file.write(f"{os.getpid()}\n")
        lock_file.flush()
        yield
    finally:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        lock_file.close()
        try:
            lock_path.unlink()
        except FileNotFoundError:  # silent: teardown or cleanup, best effort
            pass


class _DaemonServer(socketserver.ThreadingUnixStreamServer):
    allow_reuse_address = True

    def __init__(
        self,
        socket_path: str,
        manager: SystemManager,
        flight_data: FlightDataController | None = None,
        viz: "visualization.VisualizationController | None" = None,
    ):
        self.manager = manager
        self.flight_data = flight_data
        self.visualization = viz
        super().__init__(socket_path, _DaemonHandler)


def _visualization_status(viz) -> dict:
    return visualization.status(viz)


def _flight_data_status(flight_data) -> dict:
    if flight_data is None:
        return {"available": False, "error": "flight data is not running in this daemon"}
    try:
        return flight_data.status()
    except Exception as exc:  # never fail the status
        return {"available": False, "error": f"flight data status failed: {exc}"}


def _software_status(flight_data) -> dict:
    """The software the flights record (the deployment stamp): ``iii system status``."""
    if flight_data is None:
        return {"source": "none", "summary": "unknown (flight data is not running)"}
    try:
        return flight_data.status_software()
    except Exception as exc:  # never fail the status
        return {"source": "none", "summary": f"unknown ({exc})"}


def _kill_session(flight_data) -> dict:
    refusal = _gate(flight_data, "kill_session")
    if refusal is not None:
        return refusal
    return {"ok": True, "result": {"allowed": True}}


def _px4_download(flight_data, request: dict) -> dict:
    """``flight_data_px4_download``: answered at once, not behind a lifecycle command."""
    if flight_data is None:
        return {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "flight data is not running in this daemon"}
    flights = request.get("flights") or []
    if not isinstance(flights, list):
        return {"ok": False, "error": "flights must be a list of flight ids"}
    px4_logs = request.get("px4_logs") or []
    if not isinstance(px4_logs, list):
        return {"ok": False, "error": "px4_logs must be a list of PX4 log selectors"}
    options = {}
    if px4_logs:
        options["px4_logs"] = px4_logs
    if request.get("list"):
        options["list_logs"] = True
    try:
        reply = flight_data.request_px4_download([str(f) for f in flights], all_flights=bool(request.get("all")),
                                                 **options)
    except Exception as exc:  # never fail the daemon
        return {"ok": False, "error": f"the PX4 log download request failed: {exc}"}
    if not reply.get("ok"):
        return {key: value for key, value in reply.items() if key in ("ok", "code", "error", "request", "skipped")}
    return {"ok": True, "result": {key: value for key, value in reply.items() if key != "ok"}}


def _flight_cut(flight_data, request: dict) -> dict:
    """``flight_data_cut``: an operator's cut, answered once the closed flight is complete."""
    if flight_data is None:
        return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "flight data is not running in this daemon"}
    note = request.get("note")
    if note is not None and not isinstance(note, str):
        return {"ok": False, "error": "note must be text"}
    try:
        reply = flight_data.request_cut(note=note, requested_by=request.get("requester"),
                                        operation_id=request.get("operation_id"))
    except Exception as exc:  # never fail the daemon
        return {"ok": False, "error": f"the flight cut failed: {exc}"}
    if not reply.get("ok"):
        return {key: value for key, value in reply.items() if key in ("ok", "code", "error")}
    return {"ok": True, "result": {key: value for key, value in reply.items() if key != "ok"}}


def _gate(flight_data, command: str) -> dict | None:
    """The refusal of a command while a PX4 log downloads."""
    if flight_data is None:
        return None
    try:
        return flight_data.command_gate(command)
    except Exception as exc:  # pragma: no cover - defensive runtime path
        LOGGER.warning("flight data gate failed: %s; the command is not gated", exc)
        return None


VIZ_COMMANDS = ("viz_start", "viz_stop", "viz_status")
PROGRESS_COMMANDS = ("lifecycle_progress", "lifecycle_progress_update")
# Commands that change the running system: a flight controller reboot waits
# for them (queued or running).
LIFECYCLE_COMMANDS = (
    "boot", "start", "stop", "restart", "shutdown", "service_start", "service_stop", "service_restart",
)
# The daemon's arming hold while a lifecycle command runs (an operation hold:
# system_daemon/lifecycle/<n>, ending at the command's timeout).
LIFECYCLE_HOLD = "lifecycle"
# The daemon's own lifecycle operation: an automatic recovery attempt of an
# entity that went down on its own (recovery.py). It holds no arming: it
# restores what the operator started, also in flight (the airborne-safety
# table in docs/supervision-and-process-management.md section 10).
RECOVER_COMMAND = "recover"
DEFAULT_REQUEST_TIMEOUT_S = 300.0


def _request_timeout(request: dict) -> float:
    try:
        return float(
            request.get("daemon_timeout_sec")
            or os.environ.get("III_SYSTEM_DAEMON_REQUEST_TIMEOUT_SEC", str(DEFAULT_REQUEST_TIMEOUT_S))
        )
    except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
        return DEFAULT_REQUEST_TIMEOUT_S


def _gate_profile(manager, autoboot=None) -> str | None:
    """The profile the in-flight refusal reads: III's booted profile, else the provisioned one."""
    if getattr(manager, "booted", False):
        name = getattr(manager, "_profile_name", None)
        if name:
            return str(name)
    provisioned = getattr(autoboot, "profile", None) if autoboot is not None else None
    return provisioned or os.environ.get("III_SYSTEM_PROFILE") or None


def _vehicle(flight_data) -> tuple:
    """PX4's state from the daemon's PX4 link: (telemetry, link error)."""
    reader = getattr(flight_data, "vehicle_telemetry", None)
    if flight_data is None or not callable(reader):
        return None, "flight data (which owns the PX4 link) is not running in this daemon"
    try:
        return reader()
    except Exception as exc:  # never fail the daemon
        return None, f"reading the PX4 link failed: {exc}"


def _lifecycle_refusal(manager, request: dict, flight_data=None, arming_holds=None, autoboot=None,
                       *, operation: str | None = None, log: bool = True) -> tuple[dict | None, list]:
    """``(reply, forced)``: the in-flight and authority refusal (``lifecycle_gate``) of a command."""
    command = operation or str(request.get("command"))
    if (lifecycle_gate.flight_gated(command, request) is None
            and not lifecycle_gate.stops_authority(command, request)):
        return None, []
    telemetry, link_error = _vehicle(flight_data)
    authority = None
    if arming_holds is not None and hasattr(arming_holds, "authority"):
        try:
            authority = arming_holds.authority()
        except Exception:  # pragma: no cover - defensive runtime path
            authority = None
    what, found = lifecycle_gate.refusals(
        command, request,
        profile=_gate_profile(manager, autoboot),
        telemetry=telemetry, link_error=link_error,
        authority=authority, now=time.monotonic(),
        own_prefixes=(f"system_daemon/{LIFECYCLE_HOLD}",),
    )
    remaining = lifecycle_gate.blocking(found, force=bool(request.get("force")))
    if remaining:
        reply = lifecycle_gate.refusal_reply(command, what, found, remaining)
        if log:
            # An expected refusal (in flight, the authority's holds): one line
            # (a lifecycle command's: its request line, request_record).
            LOGGER.warning("%s", reply['error'])
        return reply, []
    forced = [refusal.as_dict() for refusal in found]
    if forced:
        LOGGER.warning("%s: --force overrode: %s", command.replace('_', ' '),
                       "; ".join(refusal["reason"] for refusal in forced))
    return None, forced


def _lifecycle_check(manager, request: dict, flight_data=None, arming_holds=None, autoboot=None) -> dict:
    """``lifecycle_check``: the refusal of ``operation`` now, without running it."""
    operation = str(request.get("operation") or "")
    if not operation:
        return {"ok": False, "error": "operation is required"}
    reply, forced = _lifecycle_refusal(manager, request, flight_data, arming_holds, autoboot, operation=operation)
    if reply is not None:
        return reply
    return {"ok": True, "result": {"allowed": True, "refusals": forced, "forced": [r["code"] for r in forced]}}


def _running_entities(manager) -> list[str]:
    running = getattr(manager, "running_entities", None)
    if not callable(running):
        return []
    try:
        return sorted(running())
    except Exception as exc:  # pragma: no cover - defensive runtime path
        LOGGER.warning("reading the running entities failed: %s", exc)
        return []


def _px4_reboot(manager, flight_data, request: dict, *, lifecycle=()) -> dict:
    """``px4_reboot``: answered at once; the reboot runs on its own thread."""
    if flight_data is None or not hasattr(flight_data, "request_px4_reboot"):
        return {"ok": False, "code": "PX4_REBOOT_REFUSED",
                "error": "flight data (which owns the PX4 link) is not running in this daemon"}
    try:
        reply = flight_data.request_px4_reboot(
            force=bool(request.get("force")),
            check=bool(request.get("check")),
            lifecycle=list(lifecycle),
            running=_running_entities(manager),
        )
    except Exception as exc:  # never fail the daemon
        LOGGER.exception("the PX4 reboot request failed")
        return {"ok": False, "error": f"the PX4 reboot request failed: {exc}"}
    if not reply.get("ok"):
        return reply
    return {"ok": True, "result": {key: value for key, value in reply.items() if key != "ok"}}


def _px4_reboot_status(flight_data) -> dict:
    if flight_data is None or not hasattr(flight_data, "px4_reboot_status"):
        return {"ok": True, "result": {"px4_reboot": {"active": False, "state": "unavailable"}}}
    try:
        return {"ok": True, "result": {"px4_reboot": flight_data.px4_reboot_status()}}
    except Exception as exc:  # never fail the daemon
        return {"ok": False, "error": f"the PX4 reboot status failed: {exc}"}


def _progress_command(progress: LifecycleProgress | None, request: dict) -> dict:
    """``lifecycle_progress`` (follow an operation) and ``lifecycle_progress_update``."""
    if progress is None:
        return {"ok": False, "error": "lifecycle progress is not running in this daemon"}
    command = request.get("command")
    operation_id = request.get("operation_id") or None
    try:
        if command == "lifecycle_progress":
            return {"ok": True, "result": progress.follow(
                str(operation_id) if operation_id else None,
                since=int(request.get("since") or 0),
                wait_sec=float(request.get("wait_sec") or 0.0),
            )}
        if not operation_id:
            return {"ok": False, "error": "operation_id is required"}
        steps = request.get("steps") or []
        finish = request.get("finish")
        if not isinstance(steps, list) or (finish is not None and not isinstance(finish, dict)):
            return {"ok": False, "error": "steps must be a list and finish an object"}
        return {"ok": True, "result": {"operation": progress.update(str(operation_id), steps=steps, finish=finish)}}
    except KeyError as exc:
        return {"ok": False, "code": "LIFECYCLE_OPERATION_UNKNOWN", "error": str(exc.args[0] if exc.args else exc)}
    except (TypeError, ValueError) as exc:
        return {"ok": False, "error": f"invalid lifecycle progress request: {exc}"}


_STATUS_FAILURE: dict[str, str] = {}


def _status_reply(manager, flight_data=None, *, visualization=None, arming_holds=None, autoboot=None,
                  progress: LifecycleProgress | None = None, setup=None) -> dict:
    """``status``: the system, flight data, visualization, arming, software, auto-boot,
    setup drift and the running (else the latest) lifecycle operation."""
    try:
        status = manager.status()
    except Exception as exc:  # pragma: no cover - exercised in integration tests
        # Polled every second: the traceback once per failure text.
        failure = f"{type(exc).__name__}: {exc}"
        if _STATUS_FAILURE.get("text") != failure:
            LOGGER.exception("status failed")
        _STATUS_FAILURE["text"] = failure
        return {"ok": False, "error": str(exc)}
    if _STATUS_FAILURE.pop("text", None) is not None:
        LOGGER.info("status recovered")
    status["flight_data"] = _flight_data_status(flight_data)
    status["visualization"] = _visualization_status(visualization)
    status["arming"] = _arming_status(arming_holds)
    status["software"] = _software_status(flight_data)
    if autoboot is not None:
        status["autoboot"] = _autoboot_status(autoboot)
    if progress is not None:
        status["lifecycle_operation"] = progress.snapshot()
    if setup is not None:
        status["setup_drift"] = setup_drift.snapshot_of(setup)
    return {"ok": True, "result": status}


def _with_operation(response: dict | None, operation_id: str) -> dict:
    """The operation's id in a lifecycle command's reply."""
    if not isinstance(response, dict):
        return response
    response["operation_id"] = operation_id
    result = response.get("result")
    if isinstance(result, dict):
        result.setdefault("operation_id", operation_id)
    return response


def _autoboot_status(autoboot) -> dict:
    if autoboot is None:
        return {"available": False, "detail": "auto-boot is not running in this daemon"}
    try:
        return autoboot.snapshot()
    except Exception as exc:  # never fail the status
        return {"available": False, "detail": f"auto-boot status failed: {exc}"}


def _autoboot_command(autoboot, request: dict) -> dict:
    """``autoboot``: the auto-boot state, or ``"enabled": true|false`` to switch it."""
    if autoboot is None:
        return {"ok": False, "error": "auto-boot is not running in this daemon"}
    enabled = request.get("enabled")
    if enabled is None:
        return {"ok": True, "result": {"autoboot": _autoboot_status(autoboot)}}
    if not isinstance(enabled, bool):
        return {"ok": False, "error": "enabled must be true or false"}
    try:
        snapshot = autoboot.set_enabled(enabled)
    except Exception as exc:  # never fail the daemon
        return {"ok": False, "error": f"switching auto-boot failed: {exc}"}
    # Its one line, with the requester, is the request's (_log_immediate_request).
    return {"ok": True, "result": {"autoboot": snapshot}}


class _DaemonHandler(socketserver.StreamRequestHandler):
    def handle(self):
        raw = self.rfile.readline()
        if not raw:
            return
        request = json.loads(raw.decode("utf-8"))
        command = request.get("command")
        runtime = getattr(self.server, "runtime", None)
        autoboot = getattr(runtime, "autoboot", None)
        requests = getattr(runtime, "requests", None) or _REQUESTS
        if _state_changing(request):
            # Who asked (docs/flight-data.md "Requests"): the client's claim
            # and the process the kernel names on the other end of the socket.
            request_record.attribute(request, request_record.peer_of(getattr(self, "connection", None)))
        # Whether this daemon still runs the setup a restart would give it
        # (docs: "Setup drift"); `iii system boot` restarts a drifted idle
        # daemon on a development host.
        setup = getattr(self.server, "setup_drift", None)
        if command == "ping":
            response = {"ok": True, "result": {"booted": self.server.manager.booted}}  # type: ignore[attr-defined]
            if autoboot is not None:
                response["result"]["autoboot"] = _autoboot_status(autoboot)
            if setup is not None:
                response["result"]["setup_drift"] = setup_drift.snapshot_of(setup)
        elif command == "status":
            # Answered at once, beside a running lifecycle command (it waited
            # behind a whole restart before), with that command's progress.
            response = _status_reply(
                self.server.manager, self.server.flight_data,  # type: ignore[attr-defined]
                visualization=getattr(self.server, "visualization", None),
                arming_holds=getattr(runtime, "arming_holds", None), autoboot=autoboot,
                progress=getattr(runtime, "progress", None), setup=setup,
            )
        elif command == "runtime_status":
            response = {"ok": True, "result": self.server.manager.runtime_snapshot()}  # type: ignore[attr-defined]
            if response["result"].get("booted"):
                # The tmux layout of the booted system: a client that missed the
                # boot's answer (a timeout) opens it from here (iii system attach).
                try:
                    response["result"]["tmux"] = self.server.manager.tmux_session_spec()  # type: ignore[attr-defined]
                except Exception:  # noqa: BLE001  # silent: the layout never fails the status
                    pass
            if autoboot is not None:
                response["result"]["autoboot"] = _autoboot_status(autoboot)
            response["result"]["software"] = _software_status(self.server.flight_data)  # type: ignore[attr-defined]
            if setup is not None:
                # Polled several times a second by the Runtime API: a comparison
                # up to POLL_MAX_AGE_SEC old (ping and status compare afresh).
                response["result"]["setup_drift"] = setup_drift.snapshot_of(
                    setup, max_age_sec=setup_drift.POLL_MAX_AGE_SEC)
        elif command == "autoboot":
            # Answered at once, not behind a running lifecycle command.
            response = _autoboot_command(autoboot, request)
        elif command == "flight_data_status":
            # Answered at once, not behind a running lifecycle command.
            response = {"ok": True, "result": {"flight_data": _flight_data_status(self.server.flight_data)}}  # type: ignore[attr-defined]
        elif command == "kill_session":
            response = _kill_session(self.server.flight_data)  # type: ignore[attr-defined]
        elif command == "flight_data_px4_download":
            response = _px4_download(self.server.flight_data, request)  # type: ignore[attr-defined]
        elif command == "flight_data_cut":
            response = _flight_cut(self.server.flight_data, request)  # type: ignore[attr-defined]
        elif command == "px4_reboot":
            if runtime is None:
                response = _px4_reboot(self.server.manager, self.server.flight_data, request)  # type: ignore[attr-defined]
            else:
                # Atomic against a lifecycle command being queued meanwhile.
                with runtime.lifecycle_lock:
                    response = _px4_reboot(
                        self.server.manager, self.server.flight_data, request,  # type: ignore[attr-defined]
                        lifecycle=runtime.lifecycle_commands(),
                    )
        elif command == "px4_reboot_status":
            response = _px4_reboot_status(self.server.flight_data)  # type: ignore[attr-defined]
        elif command in PROGRESS_COMMANDS:
            # Answered at once (a bounded long poll), beside a running lifecycle command.
            response = _progress_command(getattr(runtime, "progress", None), request)
        elif command == "lifecycle_check":
            # Answered at once, not behind a running lifecycle command.
            response = _lifecycle_check(
                self.server.manager, request, self.server.flight_data,  # type: ignore[attr-defined]
                getattr(runtime, "arming_holds", None), autoboot,
            )
            if request.get("announce"):
                _note_daemon_stop(self.server.flight_data, request, response)  # type: ignore[attr-defined]
        elif command == "record_request":
            # An action that did not pass through the daemon, named by its client.
            response = requests.recorded(request)
        elif command in VIZ_COMMANDS:
            # Answered at once, not behind a running lifecycle command.
            response = visualization.handle(self.server.visualization, request)  # type: ignore[attr-defined]
        else:
            response = self.server.dispatch(request)  # type: ignore[attr-defined]
        _log_immediate_request(requests, request, response)
        try:
            self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))
        except (BrokenPipeError, ConnectionResetError):  # silent: the client went away
            # The caller can legitimately time out or disconnect while a
            # bounded lifecycle command is still completing. The command
            # result remains available from daemon state; avoid an unhandled
            # socketserver traceback that obscures the actual lifecycle logs.
            return


# Requests answered at once that change the system or the vehicle, by
# command: whether a request changes anything (a PX4 reboot's check, a PX4 log
# listing and an auto-boot query do not).
IMMEDIATE_STATE_CHANGING = {
    "px4_reboot": lambda request: not request.get("check"),
    "flight_data_px4_download": lambda request: not request.get("list"),
    "flight_data_cut": lambda request: True,
    "autoboot": lambda request: request.get("enabled") is not None,
    "kill_session": lambda request: True,
    "viz_start": lambda request: True,
    "viz_stop": lambda request: True,
    # A daemon stop or restart the client is about to run through systemd.
    "lifecycle_check": lambda request: bool(request.get("announce")),
}
def _state_changing(request: dict) -> bool:
    command = request.get("command")
    if command in LIFECYCLE_COMMANDS or command == "record_request":
        return True
    changes = IMMEDIATE_STATE_CHANGING.get(command)
    return bool(changes and changes(request))


def _log_immediate_request(requests: "request_record.RequestLog", request: dict, response: dict | None) -> None:
    """One line (WARN if refused) and one timeline event per state-changing request answered at once."""
    command = request.get("command")
    changes = IMMEDIATE_STATE_CHANGING.get(command)
    if not changes or not changes(request):
        return
    what = str(request.get("operation")) if command == "lifecycle_check" else None
    try:
        requests.answered(command, request, response, what=what)
    except Exception as exc:  # pragma: no cover - reporting never fails a request
        LOGGER.warning("recording the %s request failed: %s", command, exc)


def _note_daemon_stop(flight_data, request: dict, response: dict | None) -> None:
    """An allowed, announced daemon stop or restart: the requester the closing flight names."""
    if flight_data is None or not (response or {}).get("ok"):
        return
    operation = str(request.get("operation") or "")
    if operation not in ("daemon_stop", "daemon_restart"):
        return
    try:
        window = float(request.get("window_s") or DAEMON_STOP_ANNOUNCEMENT_S)
    except (TypeError, ValueError):  # silent: not a number; the default window stands in
        window = DAEMON_STOP_ANNOUNCEMENT_S
    try:
        flight_data.daemon_stop_announcement = {
            "operation": operation, "operation_id": request.get("operation_id") or None,
            "requested_by": request_record.describe(request.get("requester")), "mono": time.monotonic(),
            # Provisioning announces before its playbook (minutes): at most 30 min.
            "window_s": min(max(window, 10.0), 1800.0),
        }
    except Exception as exc:  # pragma: no cover - reporting never fails a request
        LOGGER.warning("noting the announced %s failed: %s", operation, exc)


def _announced_stop(flight_data) -> dict | None:
    """The daemon stop announced within ``DAEMON_STOP_ANNOUNCEMENT_S``, else None."""
    announced = getattr(flight_data, "daemon_stop_announcement", None)
    if not isinstance(announced, dict):
        return None
    window = float(announced.get("window_s") or DAEMON_STOP_ANNOUNCEMENT_S)
    if time.monotonic() - float(announced.get("mono") or 0.0) > window:
        return None
    return announced


@dataclass
class _QueuedRequest:
    request: dict
    done: Event
    response: dict | None = None


class _DaemonRuntime:
    def __init__(
        self,
        manager: SystemManager,
        flight_data: FlightDataController | None = None,
        arming_holds: ArmingHolds | None = None,
        autoboot: "autoboot_policy.AutoBoot | None" = None,
    ):
        self.manager = manager
        self.flight_data = flight_data
        self.arming_holds = arming_holds
        self.autoboot = autoboot
        # The timeline event of a hold cleared at this daemon start: written
        # into the first flight a boot opens (none is open while III is held).
        self._cleared_hold_pending = autoboot is not None and bool(autoboot.cleared_shutdown)
        self.visualization = None
        self._requests: Queue[_QueuedRequest] = Queue()
        self._stopped = Event()
        # Lifecycle commands queued or running, for the PX4 reboot's refusal.
        self.lifecycle_lock = Lock()
        self._lifecycle: list[str] = []
        # Every lifecycle operation's steps (``lifecycle_progress``).
        self.progress = LifecycleProgress()
        # Who asked for what: the log and the open flight (request_record).
        self.requests = request_record.RequestLog(LOGGER, lambda: self.flight_data)

    def lifecycle_commands(self) -> list[str]:
        return list(self._lifecycle)

    def dispatch(self, request: dict) -> dict:
        queued = _QueuedRequest(request=request, done=Event())
        if request.get("command") in LIFECYCLE_COMMANDS:
            with self.lifecycle_lock:
                behind = self._lifecycle[-1] if self._lifecycle else None
                # Followable from now on, also while it waits in the queue.
                request["operation_id"] = self.progress.queue(request, queued_behind=behind)
                self._lifecycle.append(str(request.get("command")))
        self._requests.put(queued)
        timeout_sec = float(
            request.get("daemon_timeout_sec")
            or os.environ.get("III_SYSTEM_DAEMON_REQUEST_TIMEOUT_SEC", "300")
        )
        if request.get("command") in LIFECYCLE_COMMANDS:
            # A lifecycle operation is answered when it ends, however long it
            # takes while it makes progress (its steps report at least every
            # few seconds); the timeout bounds a stall, not the operation: a
            # boot that took 254 s was reported failed at 240 s although it
            # succeeded.
            stalled = self._wait_while_progressing(queued, timeout_sec)
            if stalled is not None:
                return {
                    "ok": False,
                    "error": f"System daemon command '{request.get('command')}' made no progress for "
                             f"{stalled:.1f}s (operation {request.get('operation_id')})",
                }
        elif not queued.done.wait(timeout=timeout_sec):
            return {
                "ok": False,
                "error": f"Timed out waiting for system daemon command '{request.get('command')}' after {timeout_sec:.1f}s",
            }
        assert queued.response is not None
        return queued.response

    def _wait_while_progressing(self, queued: "_QueuedRequest", stall_sec: float) -> float | None:
        """Wait for ``queued``; the seconds without progress when it stalled, else None."""
        last_seq = self.progress.seq
        last_change = time.monotonic()
        while not queued.done.wait(timeout=min(1.0, max(0.05, stall_sec / 4))):
            seq = self.progress.seq
            now = time.monotonic()
            if seq != last_seq:
                last_seq, last_change = seq, now
            elif now - last_change >= stall_sec:
                return now - last_change
        return None

    async def run(self) -> None:
        while not self._stopped.is_set():
            processed = False
            while True:
                try:
                    queued = self._requests.get_nowait()
                except Empty:
                    break

                command = queued.request.get("command")
                logged = command in LIFECYCLE_COMMANDS
                refusal = _command_refusal(
                    self.manager, queued.request, self.flight_data, self.arming_holds, self.autoboot,
                )
                owner, hold = (None, None) if refusal is not None else self._hold_for(command, queued.request)
                reporter = self._begin_operation(queued.request) if command in LIFECYCLE_COMMANDS else None
                operation_id = reporter.operation_id if reporter is not None else queued.request.get("operation_id")
                started = None
                try:
                    if refusal is not None:
                        queued.response = refusal
                        if logged:
                            self.requests.refused(command, queued.request, operation_id, refusal.get("error"))
                    else:
                        if logged:
                            started = self.requests.started(command, queued.request, operation_id)
                        queued.response = await _handle_request(
                            self.manager, queued.request, self.flight_data, visualization=self.visualization,
                            arming_holds=self.arming_holds, autoboot=self.autoboot, gated=True, quiet=logged,
                        )
                        _note_hold(queued.response, hold)
                        self._record_boot_intent(command, queued.request, queued.response)
                finally:
                    if started is not None:
                        self.requests.finished(started, queued.response)
                    if reporter is not None:
                        self._end_operation(reporter, queued.response)
                        queued.response = _with_operation(queued.response, reporter.operation_id)
                    if owner is not None:
                        self._release_hold(owner)
                    if command in LIFECYCLE_COMMANDS:
                        with self.lifecycle_lock:
                            if command in self._lifecycle:
                                self._lifecycle.remove(command)
                queued.done.set()
                processed = True

            if not processed and self.autoboot is not None and self.autoboot.due():
                await self._autoboot_attempt()
                processed = True

            if not processed:
                due = self._recovery_due()
                if due:
                    await self._recovery_attempt(due[0])
                    processed = True

            if not processed:
                await asyncio.sleep(0.05)

    def _begin_operation(self, request: dict):
        """The lifecycle operation of ``request`` runs: the manager reports into it."""
        reporter = self.progress.begin(request)
        self.manager.progress = reporter
        return reporter

    def _end_operation(self, reporter, response: dict | None) -> None:
        self.manager.progress = None
        ok, error = response_outcome(response)
        result = (response or {}).get("result") if isinstance(response, dict) else None
        summary = None
        if ok and isinstance(result, dict) and result.get("booted") and result.get("profile"):
            summary = f"III is booted ({result['profile']})."
        try:
            reporter.finish(ok=ok, error=error, result=summary)
        except Exception as exc:  # pragma: no cover - progress never fails a command
            LOGGER.warning("finishing the lifecycle progress failed: %s", exc)

    def _record_boot_intent(self, command, request: dict, response: dict | None) -> None:
        """An explicit shutdown holds III down through later daemon starts; an explicit boot lifts that."""
        if self.autoboot is None or command not in ("boot", "shutdown") or not (response or {}).get("ok"):
            return
        # The operator's command takes over from pending auto-boot attempts.
        self.autoboot.cancel(f"an explicit {command}")
        try:
            if command == "shutdown":
                self.autoboot.policy.record_shutdown(_reason(request))
                LOGGER.info("operator shutdown recorded: III stays down until iii system boot or a power cycle")
            elif self.manager.booted:
                self._report_cleared_hold()
                self.autoboot.policy.clear_shutdown()
        except Exception as exc:  # never fail the command
            LOGGER.warning("recording the %s for auto-boot failed: %s", command, exc)

    def _report_cleared_hold(self) -> None:
        """Once: the hold this daemon start cleared after a power cycle, in the open flight's timeline."""
        if not self._cleared_hold_pending:
            return
        self._cleared_hold_pending = False
        cleared = self.autoboot.cleared_shutdown or {}
        self._flight_event(
            "shutdown_hold_cleared", cause="power_cycle",
            shut_down_at=cleared.get("at"), reason=cleared.get("reason"),
            held_boot_id=cleared.get("boot_id"), boot_id=cleared.get("current_boot_id"),
            cleared_at=cleared.get("cleared_at"),
        )

    async def _autoboot_attempt(self) -> None:
        """One auto-boot attempt, serialized with the operator's commands like one of them."""
        autoboot = self.autoboot
        profile = autoboot.begin()
        LOGGER.info("auto-boot: %s", autoboot.detail)
        request = {
            "command": "boot", "profile": profile, "reason": "auto-boot at daemon start",
            "title": f"Auto-boot ({profile}, attempt {autoboot.attempts})", "source": "auto-boot",
            "requester": _own_requester("autoboot"),
        }
        with self.lifecycle_lock:
            self._lifecycle.append("boot")
        owner, _hold = self._hold_for("boot", {})
        reporter = self._begin_operation(request)
        started = self.requests.started("boot", request, reporter.operation_id)
        response = None
        try:
            response = await _handle_request(
                self.manager,
                request,
                self.flight_data,
                visualization=self.visualization,
                arming_holds=self.arming_holds,
                quiet=True,
            )
        except Exception as exc:  # pragma: no cover - _handle_request answers errors itself
            response = {"ok": False, "error": str(exc)}
        finally:
            self.requests.finished(started, response)
            self._end_operation(reporter, response)
            if owner is not None:
                self._release_hold(owner)
            with self.lifecycle_lock:
                if "boot" in self._lifecycle:
                    self._lifecycle.remove("boot")
        if response.get("ok") and getattr(self.manager, "booted", False):
            autoboot.succeeded(response.get("result"))
            LOGGER.info("auto-boot: %s", autoboot.detail)
            self._report_cleared_hold()
            self._flight_event("auto_boot", profile=profile, attempt=autoboot.attempts, outcome="booted")
            return
        error = str(response.get("error") or "the boot did not leave III booted")
        delay = autoboot.failed(error)
        LOGGER.info("auto-boot: %s", autoboot.detail)
        self._flight_event(
            "auto_boot", profile=profile, attempt=autoboot.attempts,
            outcome="retrying" if delay is not None else "failed", error=error,
        )

    def _recovery_due(self) -> list[str]:
        due = getattr(self.manager, "recovery_due", None)
        if not callable(due):
            return []
        try:
            return list(due())
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.warning("reading the due recovery attempts failed: %s", exc)
            return []

    async def _recovery_attempt(self, entity_id: str) -> None:
        """One automatic recovery attempt, serialized with the operator's commands like one of them.

        A lifecycle operation of its own (``recover``, source ``auto-recovery``):
        the CLI, the GUI and the MCP follow it like any other. No arming hold.
        """
        manager = self.manager
        try:
            attempt, maximum, reason = manager.next_recovery_attempt(entity_id)
        except Exception:  # pragma: no cover - only the title
            attempt, maximum, reason = 0, 0, ""
        request = {
            "command": RECOVER_COMMAND, "select_nodes": [entity_id], "reason": reason,
            "title": f"Automatic recovery ({entity_id}, attempt {attempt} of {maximum})",
            "source": "auto-recovery", "requester": _own_requester("recovery"),
        }
        with self.lifecycle_lock:
            self._lifecycle.append(RECOVER_COMMAND)
        reporter = self._begin_operation(request)
        started = self.requests.started(RECOVER_COMMAND, request, reporter.operation_id)
        response = None
        try:
            result = await asyncio.to_thread(manager.run_recovery_attempt, entity_id)
            response = {"ok": True, "result": result}
        except Exception as exc:  # pragma: no cover - run_recovery_attempt reports its own failures
            LOGGER.exception("automatic recovery of %s failed", entity_id)
            response = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        finally:
            self.requests.finished(started, response)
            self._end_operation(reporter, response)
            with self.lifecycle_lock:
                if RECOVER_COMMAND in self._lifecycle:
                    self._lifecycle.remove(RECOVER_COMMAND)

    def _flight_event(self, name: str, **fields) -> None:
        event = getattr(self.manager, "_flight_event", None)
        if event is None:
            return
        try:
            event(name, **fields)
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.warning("flight event %s failed: %s", name, exc)

    def stop(self) -> None:
        self._stopped.set()

    def _hold_for(self, command, request: dict) -> tuple[str | None, dict | None]:
        """Hold arming while a lifecycle command runs: ``(owner, arming_hold note)``.

        An operation hold of its own (``system_daemon/lifecycle/<n>``) that
        ends at the command's timeout (D7). It never waits; when it cannot
        reach the authority the command still runs (boot starts the
        authority; the rest are recovery actions or refused in flight), with a
        WARN and the note in its reply.
        """
        holds = self.arming_holds
        if command not in LIFECYCLE_COMMANDS:
            return None, None
        if holds is None:
            return None, {"held": False, "detail": "the daemon has no arming hold client"}
        reason = f"III system {str(command).replace('_', ' ')} running"
        try:
            owner = holds.acquire(LIFECYCLE_HOLD, reason, _request_timeout(request))
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.warning("holding arming for %s failed: %s", command, exc)
            return None, {"held": False, "detail": f"holding arming failed: {exc}"}
        unreachable = None
        check = getattr(holds, "unreachable", None)
        if callable(check):
            try:
                unreachable = check()
            except Exception as exc:  # pragma: no cover - defensive runtime path
                unreachable = str(exc)
        if unreachable is not None and getattr(self.manager, "booted", False):
            LOGGER.warning("%s runs without an arming hold: %s", command, unreachable)
        return owner, {"owner": owner, "held": unreachable is None, "detail": unreachable or "held"}

    def _release_hold(self, owner: str) -> None:
        try:
            self.arming_holds.release_owner(owner)
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.warning("releasing the lifecycle arming hold failed: %s", exc)


async def _maybe_await(result):
    if inspect.isawaitable(result):
        return await result
    return result


def _reason(request: dict) -> str | None:
    """The optional ``reason`` of a stop or shutdown."""
    reason = request.get("reason")
    if isinstance(reason, str) and reason.strip():
        return reason.strip()
    return None


def _arming_status(arming_holds) -> dict:
    if arming_holds is None:
        return {"client_running": False, "detail": "the daemon has no arming hold client"}
    try:
        return arming_holds.status()
    except Exception as exc:  # never fail the status
        return {"client_running": False, "detail": f"arming status failed: {exc}"}


def _note_hold(response: dict | None, hold: dict | None) -> None:
    """The lifecycle hold's note (``arming_hold``) in a command's result."""
    if hold is None or not isinstance(response, dict):
        return
    result = response.get("result")
    if isinstance(result, dict):
        result.setdefault("arming_hold", hold)


def _command_refusal(manager, request: dict, flight_data=None, arming_holds=None, autoboot=None) -> dict | None:
    """Why a queued command must not run now: a PX4 log download, a reboot, or in flight."""
    refusal = _gate(flight_data, request.get("command"))
    if refusal is not None:
        return refusal
    reply, _forced = _lifecycle_refusal(manager, request, flight_data, arming_holds, autoboot, log=False)
    return reply


def _own_requester(kind: str) -> dict:
    """The daemon itself as a requester: its auto-boot or its automatic recovery."""
    requester_info = request_record.requester_info
    if requester_info is None:
        return {"kind": kind, "pid": os.getpid()}
    try:
        return requester_info.for_process(kind)
    except Exception:  # pragma: no cover - attribution never fails a request  # silent: minimal requester
        return {"kind": kind, "pid": os.getpid()}


def _request_context(request: dict) -> str:
    """The fields of a lifecycle request worth a log line."""
    fields = []
    for key in ("profile", "reason", "select_nodes", "service_id", "source", "force"):
        value = request.get(key)
        if value not in (None, "", [], False):
            fields.append(f"{key}={value}")
    return f" ({', '.join(fields)})" if fields else ""


def _exception_text(exc: BaseException) -> str:
    if isinstance(exc, KeyError) and exc.args:
        return str(exc.args[0])
    return str(exc)


# Raised by the manager's guards for an expected refusal (not booted, already
# booted with another profile, unknown entity or profile): one WARNING line,
# no traceback (the logging audit's S3).
REFUSAL_EXCEPTIONS = (RuntimeError, KeyError, ValueError)


async def _handle_request(
    manager: SystemManager, request: dict, flight_data=None, *, visualization=None, arming_holds=None,
    autoboot=None, gated: bool = False, quiet: bool = False,
) -> dict:
    """Run ``request``; ``gated``: its refusal was checked; ``quiet``: the caller logs it (request_record)."""
    command = request["command"]
    logged = command in LIFECYCLE_COMMANDS and not quiet
    if logged:
        LOGGER.info("request %s%s", command, _request_context(request))
    started = time.monotonic()
    if not gated:
        refusal = _command_refusal(manager, request, flight_data, arming_holds, autoboot)
        if refusal is not None:
            if not quiet:
                LOGGER.warning("request %s refused: %s", command, refusal.get("error"))
            return refusal
    try:
        response = await _run_request(
            manager, request, flight_data, visualization=visualization, arming_holds=arming_holds,
            autoboot=autoboot,
        )
    except REFUSAL_EXCEPTIONS as exc:
        if not quiet:
            LOGGER.warning("request %s refused: %s", command, _exception_text(exc))
        LOGGER.debug("request %s refusal", command, exc_info=exc)
        return {"ok": False, "error": str(exc)}
    except Exception as exc:  # pragma: no cover - exercised in integration tests
        LOGGER.exception("request %s failed", command)
        return {"ok": False, "error": str(exc)}
    if response is None:
        LOGGER.warning("unknown request %s", command)
        return {"ok": False, "error": f"Unknown command: {command}"}
    if logged:
        elapsed = time.monotonic() - started
        if response.get("ok"):
            LOGGER.info("request %s done: ok in %.1f s", command, elapsed)
        else:
            LOGGER.warning("request %s failed in %.1f s: %s", command, elapsed, response.get("error"))
    return response


async def _run_request(
    manager: SystemManager, request: dict, flight_data=None, *, visualization=None, arming_holds=None,
    autoboot=None,
) -> dict | None:
    """The reply of ``request`` (None for an unknown command); guards raise."""
    command = request["command"]
    if command == "ping":
        return {"ok": True, "result": {"booted": manager.booted}}
    if command == "boot":
        return {
            "ok": True,
            "result": await _maybe_await(manager.boot(request["profile"], reason=_reason(request))),
        }
    if command == "start":
        return {
            "ok": True,
            "result": await asyncio.to_thread(
                manager.start,
                activate=request["activate"],
                select_nodes=request["select_nodes"],
                include_dependencies=request["include_dependencies"],
            ),
        }
    if command == "stop":
        return {
            "ok": True,
            "result": await asyncio.to_thread(
                manager.stop,
                cleanup=request["cleanup"],
                select_nodes=request["select_nodes"],
                include_dependencies=request["include_dependencies"],
                reason=_reason(request),
            ),
        }
    if command == "restart":
        return {
            "ok": True,
            "result": await _maybe_await(
                manager.restart(
                    cold=request["cold"],
                    select_nodes=request["select_nodes"],
                    include_dependencies=request["include_dependencies"],
                )
            ),
        }
    if command == "shutdown":
        return {
            "ok": True,
            "result": await _maybe_await(
                manager.shutdown_runtime(
                    select_nodes=request["select_nodes"],
                    include_dependencies=request["include_dependencies"],
                    reason=_reason(request),
                )
            ),
        }
    if command == "status":
        return await asyncio.to_thread(
            _status_reply, manager, flight_data, visualization=visualization, arming_holds=arming_holds,
            autoboot=autoboot,
        )
    if command == "flight_data_status":
        return {"ok": True, "result": {"flight_data": _flight_data_status(flight_data)}}
    if command == "kill_session":
        return {"ok": True, "result": {"allowed": True}}
    if command == "flight_data_px4_download":
        return _px4_download(flight_data, request)
    if command == "flight_data_cut":
        return _flight_cut(flight_data, request)
    if command == "px4_reboot":
        return _px4_reboot(manager, flight_data, request)
    if command == "px4_reboot_status":
        return _px4_reboot_status(flight_data)
    if command == "runtime_status":
        return {"ok": True, "result": manager.runtime_snapshot()}
    if command == "autoboot":
        return _autoboot_command(autoboot, request)
    if command == "lifecycle_check":
        return _lifecycle_check(manager, request, flight_data, arming_holds, autoboot)
    if command == "list_nodes":
        return {"ok": True, "result": {"managed_nodes": manager.managed_node_ids()}}
    if command == "list_services":
        return {"ok": True, "result": {"services": manager.service_ids()}}
    if command == "service_start":
        return {
            "ok": True,
            "result": await asyncio.to_thread(
                manager.service_start, request["service_id"]
            ),
        }
    if command == "service_stop":
        return {
            "ok": True,
            "result": await asyncio.to_thread(
                manager.service_stop, request["service_id"]
            ),
        }
    if command == "service_restart":
        return {
            "ok": True,
            "result": await asyncio.to_thread(
                manager.service_restart, request["service_id"]
            ),
        }
    if command == "tmux_spec":
        return {"ok": True, "result": manager.tmux_session_spec()}
    if command == "log_dir":
        return {
            "ok": True,
            "result": {"log_dir": manager.log_dir(request["entity_id"])},
        }
    return None


def serve(socket_path: Path) -> None:
    # First thing: the env and setup files this daemon was started from, not
    # ones changed during its start-up (docs: "Setup drift").
    setup = setup_drift.at_process_start()
    with _daemon_lock(socket_path):
        if socket_path.exists():
            socket_path.unlink()

        manager = SystemManager()
        arming_holds = None
        try:
            # After the manager: its ROS context is up.
            arming_holds = ArmingHolds()
            arming_holds.start()
        except Exception:  # arming holds never keep the daemon from serving
            LOGGER.exception("arming hold client unavailable; the daemon serves without it")
        autoboot = None
        try:
            # Decided once, at this daemon start (docs: "Auto-boot").
            autoboot = autoboot_policy.at_daemon_start()
            if autoboot.cleared_shutdown_note:
                LOGGER.info("auto-boot: %s", autoboot.cleared_shutdown_note)
            LOGGER.info("auto-boot: %s: %s", autoboot.state, autoboot.detail)
        except Exception:  # auto-boot never keeps the daemon from serving
            LOGGER.exception("auto-boot unavailable; the daemon serves without it")
        runtime = _DaemonRuntime(manager, arming_holds=arming_holds, autoboot=autoboot)
        flight_data = None
        viz = None

        def processes() -> dict:
            """Every live process III runs, the live visualization's included."""
            roots = manager.process_roots()
            service = getattr(viz, "_process", None)
            pid = getattr(service, "running_pid", None) if service is not None else None
            if pid:
                roots[visualization.SERVICE_ID] = pid
            return roots

        try:
            # Each flight records the daemon's setup drift with its environment
            # (docs/flight-data.md "Runtime").
            flight_data = FlightDataController(arming_holds=arming_holds, processes=processes,
                                               setup_state=lambda: setup_drift.snapshot_of(setup))
            manager.set_flight_data(flight_data)
            runtime.flight_data = flight_data
            flight_data.start()
        except Exception:  # flight data never keeps the daemon from serving
            LOGGER.exception("flight data unavailable; the daemon serves without it")
        try:
            # Off until `iii viz start`; its output goes to the open flight.
            viz = visualization.VisualizationController(
                lambda text: manager._write_entity_log(visualization.SERVICE_ID, text)
            )
            runtime.visualization = viz
        except Exception:  # visualization never keeps the daemon from serving
            LOGGER.exception("live visualization unavailable; the daemon serves without it")
        server = _DaemonServer(str(socket_path), manager, flight_data, viz)
        server.dispatch = runtime.dispatch  # type: ignore[attr-defined]
        server.runtime = runtime  # type: ignore[attr-defined]
        # The manager, flight data and visualization have loaded their code.
        setup_drift.code_loaded(setup)
        server.setup_drift = setup  # type: ignore[attr-defined]
        server_thread = Thread(
            target=server.serve_forever, kwargs={"poll_interval": 0.5}, daemon=True
        )
        server_thread.start()

        stop_logs = _DaemonStopLogs()
        logging.getLogger("launch").addFilter(stop_logs)
        sys.unraisablehook = _closed_loop_unraisable_hook(sys.unraisablehook)

        def request_stop(signum, frame):
            del frame
            announced = _announced_stop(flight_data)
            if announced is not None:
                LOGGER.info("received signal %s; stopping: %s announced by %s (operation %s)",
                            signal.Signals(signum).name, announced.get("operation"),
                            announced.get("requested_by"), announced.get("operation_id"))
            else:
                LOGGER.info("received signal %s; stopping (no client announced this stop: systemd, "
                            "a direct systemctl or a kill)", signal.Signals(signum).name)
            stop_logs.stopping = True
            begin_daemon_stop(manager, flight_data, signal.Signals(signum).name, announced)
            runtime.stop()

        previous_handlers = {
            sig: signal.signal(sig, request_stop)
            for sig in (signal.SIGINT, signal.SIGTERM)
        }

        try:
            asyncio.run(runtime.run())
        finally:
            for sig, previous_handler in previous_handlers.items():
                signal.signal(sig, previous_handler)
            runtime.stop()
            server.shutdown()
            server.server_close()
            server_thread.join(timeout=1.0)
            if viz is not None:
                viz.close()
            finish_daemon_stop(manager, flight_data, arming_holds)
            if socket_path.exists():
                socket_path.unlink()


def begin_daemon_stop(manager, flight_data, signal_name: str = "SIGTERM", announced: dict | None = None) -> None:
    """SIGTERM (or SIGINT): the daemon stops (docs/supervision-and-process-management.md section 8).

    First of all, before anything is stopped: the daemon is "stopping", so an
    exit from now on is its own stop (``node_stopped``, reason ``daemon
    stop``), never an unexpected exit: no automatic recovery or restart, no
    new bag. systemd (``KillMode=mixed``) signals only the daemon; it stops
    its children itself (``finish_daemon_stop``).
    """
    for what, target in (("the system manager", manager), ("flight data", flight_data)):
        begin = getattr(target, "begin_daemon_stop", None) if target is not None else None
        if not callable(begin):
            continue
        try:
            if target is flight_data:
                begin(signal_name, announced)
            else:
                begin()
        except Exception:  # never keep the daemon from stopping
            LOGGER.exception("marking %s as stopping failed", what)


def finish_daemon_stop(manager, flight_data, arming_holds=None) -> None:
    """The stop, in order, within systemd's 20 s stop timeout: close the open
    flight (the recorder stops cleanly, its bag finalized), then stop the
    managed nodes and the boot-level entities (the manager), last rclpy."""
    if flight_data is not None:
        try:
            # The open flight ends with the daemon (a crash leaves it to the
            # next start, which closes it as cut off). Its ROS node goes
            # before rclpy shuts down with the manager.
            flight_data.close("daemon_stop")
        except Exception:  # never keep the daemon from stopping
            LOGGER.exception("closing the flight at the daemon stop failed")
    if arming_holds is not None:
        try:
            arming_holds.stop()
        except Exception:  # never keep the daemon from stopping
            LOGGER.exception("stopping the arming hold client failed")
    manager.close()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser()
    parser.add_argument("--socket", default=str(default_socket_path()))
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    configured = os.environ.get("III_SYSTEM_DAEMON_LOG")
    if configured == "-":
        # Under systemd: log to the journal, which flight data copies into
        # the open flight's logs/journal/.
        configure_daemon_logging()
        serve(Path(args.socket))
        return 0
    daemon_log = Path(
        configured or resolve_runtime_dir() / "system_manager.log"
    ).expanduser()
    max_bytes = configured_max_bytes(
        "III_SYSTEM_DAEMON_LOG_MAX_BYTES",
        DEFAULT_DAEMON_LOG_MAX_BYTES,
    )
    write_bounded_log(daemon_log, b"", max_bytes=max_bytes)
    stream = BoundedLogStream(daemon_log, max_bytes)
    sys.stdout = stream
    sys.stderr = stream
    configure_daemon_logging(journal=False)
    serve(Path(args.socket))
    return 0


if __name__ == "__main__":
    sys.exit(main())
