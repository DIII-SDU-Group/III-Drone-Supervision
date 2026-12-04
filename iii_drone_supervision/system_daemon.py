"""Background daemon exposing the III system manager over a Unix socket.

It also owns flight data (``flight_data.controller``, docs/flight-data.md):
``{"command": "flight_data_status"}`` and ``flight_data`` in the ``status``
reply carry the open flight, recording, PX4 link, PX4 logs and storage.
``{"command": "flight_data_px4_download", "flights": [<id>, ...]}`` (or
``"all": true``) asks the daemon to download those flights' PX4 logs still on
PX4 (``iii flight-data pull``); it answers at once, refused unless the
aircraft is disarmed and landed::

    {"ok": true, "result": {"request": {"id": ..., "state": "queued", ...}}}
    {"ok": false, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "the aircraft is armed"}

While a PX4 log downloads, ``boot``, ``start``, ``restart``, ``shutdown`` and
``kill_session`` are refused::

    {"ok": false, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS",
     "error": "PX4 log still downloading: <file>, 40 % of 16.0 MB, about 42 s left; ...",
     "px4_log": {...}}

``kill_session`` does nothing else: the CLI asks before it kills the tmux
session.

While the aircraft may hang on the cable (``cable_hold``: the gripper
reports CLOSED, Core reports it on the cable or a cable mission mode runs),
``stop``, ``restart``, ``shutdown`` and ``service_start``/``stop``/``restart``
are refused, and so is ``px4_reboot`` (never overridden by ``force``)::

    {"ok": false, "code": "III_CABLE_HOLD", "error": "Cable hold: ...", "cable_hold": {...}}

``{"command": "cable_hold"}`` (answered at once) reports it as
``{"ok": true, "result": {"cable_hold": {"available", "held", "reason",
"gripper_known_open", "gripper_closed", "inputs": {...}, ...}}}``; it is also
``cable_hold`` in the ``runtime_status`` reply and in ``flight_data``. The
CLI reads it before ``iii system daemon stop|restart`` and ``iii api
stop|restart``, and the Runtime API and ``iii deploy dev`` fall back to it.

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

It also owns live visualization (``visualization.controller``,
docs/live-visualization.md): ``{"command": "viz_start", "profile": <name>}``,
``{"command": "viz_stop"}`` and ``{"command": "viz_status"}``, answered at
once, and ``visualization`` in the ``status`` reply.
"""

from __future__ import annotations

import asyncio
import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import inspect
import json
import os
from pathlib import Path
from queue import Empty, Queue
import signal
import socketserver
import sys
from threading import Event, Lock, Thread
import traceback

from .system_manager import SystemManager
from .system_spec import resolve_runtime_dir
from .flight_data.controller import FlightDataController
from .visualization import controller as visualization
from .log_retention import (
    BoundedLogStream,
    DEFAULT_DAEMON_LOG_MAX_BYTES,
    configured_max_bytes,
    write_bounded_log,
)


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
        except FileNotFoundError:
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


def _cable_hold_status(flight_data) -> dict:
    """The cable hold as the daemon's flight data reads it (never raises)."""
    reader = getattr(flight_data, "cable_hold", None) if flight_data is not None else None
    if not callable(reader):
        return {"available": False, "held": False, "reason": None, "gripper_known_open": False,
                "error": "flight data (which reads the cable hold) is not running in this daemon",
                "source": "system_daemon"}
    try:
        return reader()
    except Exception as exc:  # never fail the status
        return {"available": False, "held": False, "reason": None, "gripper_known_open": False,
                "error": f"the cable hold could not be read: {exc}", "source": "system_daemon"}


def _runtime_status(manager, flight_data) -> dict:
    return {**manager.runtime_snapshot(), "cable_hold": _cable_hold_status(flight_data)}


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
    try:
        reply = flight_data.request_px4_download([str(f) for f in flights], all_flights=bool(request.get("all")))
    except Exception as exc:  # never fail the daemon
        return {"ok": False, "error": f"the PX4 log download request failed: {exc}"}
    if not reply.get("ok"):
        return {key: value for key, value in reply.items() if key in ("ok", "code", "error", "request")}
    return {"ok": True, "result": {key: value for key, value in reply.items() if key != "ok"}}


def _gate(flight_data, command: str) -> dict | None:
    """The refusal of a command while a PX4 log downloads."""
    if flight_data is None:
        return None
    try:
        return flight_data.command_gate(command)
    except Exception as exc:  # pragma: no cover - defensive runtime path
        print(f"[system_daemon] flight data gate failed: {exc}", flush=True)
        return None


VIZ_COMMANDS = ("viz_start", "viz_stop", "viz_status")
# Commands that change the running system: a flight controller reboot waits
# for them (queued or running).
LIFECYCLE_COMMANDS = (
    "boot", "start", "stop", "restart", "shutdown", "service_start", "service_stop", "service_restart",
)


def _running_entities(manager) -> list[str]:
    running = getattr(manager, "running_entities", None)
    if not callable(running):
        return []
    try:
        return sorted(running())
    except Exception as exc:  # pragma: no cover - defensive runtime path
        print(f"[system_daemon] reading the running entities failed: {exc}", flush=True)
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
        traceback.print_exc()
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


class _DaemonHandler(socketserver.StreamRequestHandler):
    def handle(self):
        raw = self.rfile.readline()
        if not raw:
            return
        request = json.loads(raw.decode("utf-8"))
        command = request.get("command")
        if command == "ping":
            response = {"ok": True, "result": {"booted": self.server.manager.booted}}  # type: ignore[attr-defined]
        elif command == "runtime_status":
            response = {"ok": True, "result": _runtime_status(self.server.manager, self.server.flight_data)}  # type: ignore[attr-defined]
        elif command == "cable_hold":
            # Answered at once, not behind a running lifecycle command.
            response = {"ok": True, "result": {"cable_hold": _cable_hold_status(self.server.flight_data)}}  # type: ignore[attr-defined]
        elif command == "flight_data_status":
            # Answered at once, not behind a running lifecycle command.
            response = {"ok": True, "result": {"flight_data": _flight_data_status(self.server.flight_data)}}  # type: ignore[attr-defined]
        elif command == "kill_session":
            response = _kill_session(self.server.flight_data)  # type: ignore[attr-defined]
        elif command == "flight_data_px4_download":
            response = _px4_download(self.server.flight_data, request)  # type: ignore[attr-defined]
        elif command == "px4_reboot":
            runtime = getattr(self.server, "runtime", None)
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
        elif command in VIZ_COMMANDS:
            # Answered at once, not behind a running lifecycle command.
            response = visualization.handle(self.server.visualization, request)  # type: ignore[attr-defined]
        else:
            response = self.server.dispatch(request)  # type: ignore[attr-defined]
        try:
            self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))
        except (BrokenPipeError, ConnectionResetError):
            # The caller can legitimately time out or disconnect while a
            # bounded lifecycle command is still completing. The command
            # result remains available from daemon state; avoid an unhandled
            # socketserver traceback that obscures the actual lifecycle logs.
            return


@dataclass
class _QueuedRequest:
    request: dict
    done: Event
    response: dict | None = None


class _DaemonRuntime:
    def __init__(self, manager: SystemManager, flight_data: FlightDataController | None = None):
        self.manager = manager
        self.flight_data = flight_data
        self.visualization = None
        self._requests: Queue[_QueuedRequest] = Queue()
        self._stopped = Event()
        # Lifecycle commands queued or running, for the PX4 reboot's refusal.
        self.lifecycle_lock = Lock()
        self._lifecycle: list[str] = []

    def lifecycle_commands(self) -> list[str]:
        return list(self._lifecycle)

    def dispatch(self, request: dict) -> dict:
        queued = _QueuedRequest(request=request, done=Event())
        if request.get("command") in LIFECYCLE_COMMANDS:
            with self.lifecycle_lock:
                self._lifecycle.append(str(request.get("command")))
        self._requests.put(queued)
        timeout_sec = float(
            request.get("daemon_timeout_sec")
            or os.environ.get("III_SYSTEM_DAEMON_REQUEST_TIMEOUT_SEC", "300")
        )
        if not queued.done.wait(timeout=timeout_sec):
            return {
                "ok": False,
                "error": f"Timed out waiting for system daemon command '{request.get('command')}' after {timeout_sec:.1f}s",
            }
        assert queued.response is not None
        return queued.response

    async def run(self) -> None:
        while not self._stopped.is_set():
            processed = False
            while True:
                try:
                    queued = self._requests.get_nowait()
                except Empty:
                    break

                try:
                    queued.response = await _handle_request(
                        self.manager, queued.request, self.flight_data, visualization=self.visualization
                    )
                finally:
                    command = queued.request.get("command")
                    if command in LIFECYCLE_COMMANDS:
                        with self.lifecycle_lock:
                            if command in self._lifecycle:
                                self._lifecycle.remove(command)
                queued.done.set()
                processed = True

            if not processed:
                await asyncio.sleep(0.05)

    def stop(self) -> None:
        self._stopped.set()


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


async def _handle_request(manager: SystemManager, request: dict, flight_data=None, *, visualization=None) -> dict:
    command = request["command"]
    refusal = _gate(flight_data, command)
    if refusal is not None:
        return refusal
    try:
        if command == "ping":
            return {"ok": True, "result": {"booted": manager.booted}}
        if command == "boot":
            return {
                "ok": True,
                "result": manager.boot(request["profile"], reason=_reason(request)),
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
            status = await asyncio.to_thread(manager.status)
            status["flight_data"] = _flight_data_status(flight_data)
            status["visualization"] = _visualization_status(visualization)
            return {"ok": True, "result": status}
        if command == "flight_data_status":
            return {"ok": True, "result": {"flight_data": _flight_data_status(flight_data)}}
        if command == "kill_session":
            return {"ok": True, "result": {"allowed": True}}
        if command == "flight_data_px4_download":
            return _px4_download(flight_data, request)
        if command == "px4_reboot":
            return _px4_reboot(manager, flight_data, request)
        if command == "px4_reboot_status":
            return _px4_reboot_status(flight_data)
        if command == "runtime_status":
            return {"ok": True, "result": _runtime_status(manager, flight_data)}
        if command == "cable_hold":
            return {"ok": True, "result": {"cable_hold": _cable_hold_status(flight_data)}}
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
    except Exception as exc:  # pragma: no cover - exercised in integration tests
        traceback.print_exc()
        return {"ok": False, "error": str(exc)}

    return {"ok": False, "error": f"Unknown command: {command}"}


def serve(socket_path: Path) -> None:
    with _daemon_lock(socket_path):
        if socket_path.exists():
            socket_path.unlink()

        manager = SystemManager()
        runtime = _DaemonRuntime(manager)
        flight_data = None
        try:
            flight_data = FlightDataController()
            manager.set_flight_data(flight_data)
            runtime.flight_data = flight_data
            flight_data.start()
        except Exception:  # flight data never keeps the daemon from serving
            traceback.print_exc()
        viz = None
        try:
            # Off until `iii viz start`; its output goes to the open flight.
            viz = visualization.VisualizationController(
                lambda text: manager._write_entity_log(visualization.SERVICE_ID, text)
            )
            runtime.visualization = viz
        except Exception:  # visualization never keeps the daemon from serving
            traceback.print_exc()
        server = _DaemonServer(str(socket_path), manager, flight_data, viz)
        server.dispatch = runtime.dispatch  # type: ignore[attr-defined]
        server.runtime = runtime  # type: ignore[attr-defined]
        server_thread = Thread(
            target=server.serve_forever, kwargs={"poll_interval": 0.5}, daemon=True
        )
        server_thread.start()

        def request_stop(signum, frame):
            del frame
            print(f"System daemon received signal {signum}; stopping.", flush=True)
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
            if flight_data is not None:
                # Its ROS node goes before rclpy shuts down with the manager.
                flight_data.stop_inputs()
            manager.close()
            if flight_data is not None:
                # The open flight ends with the daemon (a crash leaves it to
                # the next start, which closes it as cut off).
                flight_data.close("daemon_stop")
            if socket_path.exists():
                socket_path.unlink()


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
    serve(Path(args.socket))
    return 0


if __name__ == "__main__":
    sys.exit(main())
