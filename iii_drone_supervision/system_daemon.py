"""Background daemon exposing the III system manager over a Unix socket."""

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
from threading import Event, Thread
import traceback

from .system_manager import SystemManager
from .system_spec import resolve_runtime_dir
from .runtime_session import JOURNAL_EXPORT_PERIOD_SEC, JournalExporter, RuntimeSession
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

    def __init__(self, socket_path: str, manager: SystemManager):
        self.manager = manager
        super().__init__(socket_path, _DaemonHandler)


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
            response = {"ok": True, "result": self.server.manager.runtime_snapshot()}  # type: ignore[attr-defined]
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
    def __init__(self, manager: SystemManager):
        self.manager = manager
        self._requests: Queue[_QueuedRequest] = Queue()
        self._stopped = Event()

    def dispatch(self, request: dict) -> dict:
        queued = _QueuedRequest(request=request, done=Event())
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

                queued.response = await _handle_request(self.manager, queued.request)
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
    """The optional ``reason`` of a boot, stop or shutdown: the session's
    start or end reason (e.g. "auto stop: disarmed")."""
    reason = request.get("reason")
    if isinstance(reason, str) and reason.strip():
        return reason.strip()
    return None


class _SessionJournalCopier:
    """Copies the runtime units' journal into the active session every period.

    The copy is incremental, so a cut power loses at most one period. A
    session that ended or was replaced gets a last copy.
    """

    def __init__(
        self,
        manager: SystemManager,
        exporter: JournalExporter | None = None,
        period_sec: float = JOURNAL_EXPORT_PERIOD_SEC,
    ):
        self._manager = manager
        self._exporter = exporter if exporter is not None else JournalExporter()
        self._period_sec = period_sec
        self._stopped = Event()
        self._thread: Thread | None = None
        self._last: RuntimeSession | None = None

    def copy_once(self) -> None:
        active_session = getattr(self._manager, "active_session", None)
        session = active_session() if callable(active_session) else None
        if self._last is not None and self._last is not session:
            self._exporter.export(self._last)
        self._last = session
        self._exporter.export(session)

    def _run(self) -> None:
        while not self._stopped.wait(self._period_sec):
            self.copy_once()

    def start(self) -> None:
        if not self._exporter.available:
            return
        self._thread = Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop copying, after a last copy of the session's journal."""
        self._stopped.set()
        if self._thread is None:
            return
        # A copy in progress finishes first (journalctl has a timeout).
        self._thread.join(timeout=15.0)
        self.copy_once()


async def _handle_request(manager: SystemManager, request: dict) -> dict:
    command = request["command"]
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
            return {"ok": True, "result": await asyncio.to_thread(manager.status)}
        if command == "runtime_status":
            return {"ok": True, "result": manager.runtime_snapshot()}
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
        server = _DaemonServer(str(socket_path), manager)
        server.dispatch = runtime.dispatch  # type: ignore[attr-defined]
        server_thread = Thread(
            target=server.serve_forever, kwargs={"poll_interval": 0.5}, daemon=True
        )
        server_thread.start()
        journal_copier = _SessionJournalCopier(manager)
        journal_copier.start()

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
            manager.close()
            journal_copier.stop()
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
        # Under systemd: log to the journal, which the active session copies
        # into its journal/ folder.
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
