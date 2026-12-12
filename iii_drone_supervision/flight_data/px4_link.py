"""The system daemon's client of the PX4 link (docs/flight-data.md).

``mavsdk_server`` runs as its own unit, ``iii-px4-link.service``, on the
profile's MAVLink endpoint and serves gRPC on ``127.0.0.1:50051``
(``III_PX4_LINK_GRPC_PORT``). The daemon and the Runtime API are both its
clients and it keeps running through their restarts.

``Px4Link`` keeps one MAVSDK ``System`` connected to that server on its own
asyncio loop in a daemon thread. It follows the connection, armed, in air and
the landed state (``telemetry()``, ``on_telemetry`` on every change) and the
GPS fix (for the clock keeper), and runs MAVSDK work for the clock keeper and
the PX4 log downloader one at a time (``run``/``submit``, serialized by one
``asyncio.Lock``) so their MAVLink traffic never interleaves.

The connection is PX4's heartbeat, not ``core.connection_state()``: the
server never drops a connection-state subscription and calls every one it
ever had at each PX4 discovery and heartbeat timeout, which overflowed its
callback queue on a long-lived link (``mavsdk_streams``). ``telemetry.armed()``
streams once per heartbeat; no sample for ``heartbeat_timeout_s`` (3 s, the
server's own timeout) marks the link disconnected and the next one connects
it. In air comes from the landed state (MAVSDK derives it the same way), so
one stream less. Three streams in all: armed, landed state, GPS info.

``mavsdk_server`` serves gRPC only once it has discovered PX4, so the link
probes the port before creating a ``System`` and backs off between attempts.
A lost PX4 (no heartbeat) keeps the ``System`` and only marks the link
disconnected; a broken gRPC stream (the server restarted) reconnects. Nothing
here raises into the daemon: failures are recorded in ``status()``, which
carries the streams' timing (``streams``, ``mavsdk_streams.StreamMonitor``).
"""

from __future__ import annotations

import asyncio
import concurrent.futures
from dataclasses import asdict, dataclass, replace
import inspect
import os
import threading
import time
import warnings
from typing import Any, Awaitable, Callable, TypeVar

from ..log_setup import get_logger
from .mavsdk_streams import HEARTBEAT_STREAM, HEARTBEAT_TIMEOUT_S, StreamMonitor

DEFAULT_ADDRESS = "127.0.0.1"
DEFAULT_GRPC_PORT = 50051
GRPC_PORT_ENVIRONMENT = "III_PX4_LINK_GRPC_PORT"
CONNECT_TIMEOUT_SECONDS = 10.0
PROBE_TIMEOUT_SECONDS = 2.0
BACKOFF_INITIAL_SECONDS = 1.0
BACKOFF_MAX_SECONDS = 10.0
STOP_TIMEOUT_SECONDS = 5.0
CLIENT_NAME = "system_daemon"
# MAVSDK LandedState names in which PX4 counts as in the air.
_IN_AIR_STATES = frozenset({"IN_AIR", "TAKING_OFF", "LANDING"})

LOGGER = get_logger("iii.flight_data.px4_link")

T = TypeVar("T")
SystemFactory = Callable[[str, int], "Awaitable[Any] | Any"]


class Px4LinkUnavailable(RuntimeError):
    """The PX4 link is not connected (or stopped) for a MAVSDK operation."""


@dataclass(frozen=True)
class Px4Telemetry:
    connected: bool = False
    armed: bool | None = None
    in_air: bool | None = None
    # MAVSDK LandedState name: UNKNOWN, ON_GROUND, IN_AIR, TAKING_OFF, LANDING.
    landed_state: str = "UNKNOWN"
    updated_monotonic: float = 0.0

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def grpc_port_from_environment(environ: dict[str, str] | None = None) -> int:
    value = (environ if environ is not None else os.environ).get(GRPC_PORT_ENVIRONMENT, "")
    try:
        port = int(value)
    except ValueError:  # silent: not a valid value; the fallback stands in
        return DEFAULT_GRPC_PORT
    return port if 0 < port < 65536 else DEFAULT_GRPC_PORT


def _import_system() -> Any:
    """MAVSDK's gRPC ``System`` (``mavsdk_grpc`` is the package's new name).

    Importing it installs uvloop's event loop policy for the whole process.
    That policy has no child watcher, so ROS launch in the same daemon could
    no longer start any node; the daemon's own policy is put back.
    """
    policy = asyncio.get_event_loop_policy()
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", FutureWarning)
            try:
                from mavsdk_grpc import System  # type: ignore[import-not-found]
            except ImportError:
                from mavsdk import System  # type: ignore[import-not-found]
    finally:
        if asyncio.get_event_loop_policy() is not policy:
            asyncio.set_event_loop_policy(policy)
    return System


async def default_system_factory(address: str, port: int) -> Any:
    """A ``System`` on the running ``mavsdk_server``; it never starts one."""
    System = _import_system()
    system = System(mavsdk_server_address=address, port=port)
    await system.connect()
    return system


async def _port_open(address: str, port: int, timeout: float) -> bool:
    try:
        _reader, writer = await asyncio.wait_for(asyncio.open_connection(address, port), timeout)
    except (OSError, asyncio.TimeoutError):  # silent: absent or unreadable; the fallback stands in
        return False
    writer.close()
    try:
        await writer.wait_closed()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        pass
    return True


async def _close_system(system: Any) -> None:
    """Close a ``System`` that can be closed (best effort).

    MAVSDK's gRPC ``System`` has no close; its channel goes with the object,
    and the server it talks to is not ours to stop.
    """
    close = getattr(system, "close", None)
    if not callable(close):
        return
    try:
        result = close()
        if inspect.isawaitable(result):
            await asyncio.wait_for(result, 2.0)
    except Exception:  # silent: teardown or cleanup, best effort
        pass


def _rounded(value: float | None) -> float | None:
    return None if value is None else round(value, 2)


def _enum_name(value: Any) -> str:
    name = getattr(value, "name", None) or str(value)
    return name.rsplit(".", 1)[-1]


class Px4Link:
    """One MAVSDK client of ``iii-px4-link.service`` on its own loop thread."""

    def __init__(
        self,
        address: str = DEFAULT_ADDRESS,
        port: int | None = None,
        *,
        on_telemetry: Callable[[Px4Telemetry], None] | None = None,
        system_factory: SystemFactory | None = None,
        connect_timeout_s: float = CONNECT_TIMEOUT_SECONDS,
        backoff_initial_s: float = BACKOFF_INITIAL_SECONDS,
        backoff_max_s: float = BACKOFF_MAX_SECONDS,
        heartbeat_timeout_s: float = HEARTBEAT_TIMEOUT_S,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self.address = address
        self.port = int(port) if port is not None else grpc_port_from_environment()
        self._on_telemetry = on_telemetry
        self._custom_factory = system_factory is not None
        self._factory: SystemFactory = system_factory or default_system_factory
        self._connect_timeout = connect_timeout_s
        self._backoff_initial = backoff_initial_s
        self._backoff_max = backoff_max_s
        self._monotonic = monotonic
        self._streams = StreamMonitor(
            CLIENT_NAME, LOGGER, heartbeat_timeout_s=heartbeat_timeout_s, monotonic=monotonic
        )

        self._lock = threading.Lock()
        self._telemetry = Px4Telemetry()
        self._gps_fix: str | None = None
        self._attempts = 0
        self._last_error: str | None = None
        self._connected_since: float | None = None

        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._main_task: asyncio.Task | None = None
        self._system: Any = None
        self._exclusive: asyncio.Lock | None = None
        self._stopping = threading.Event()

    # -- lifecycle -----------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stopping.clear()
        ready = threading.Event()

        def run_loop() -> None:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self._loop = loop
            self._exclusive = asyncio.Lock()
            self._main_task = loop.create_task(self._main())
            ready.set()
            try:
                loop.run_until_complete(self._main_task)
            except BaseException:  # silent: a status read never fails; the fallback stands in
                pass
            finally:
                try:
                    pending = [task for task in asyncio.all_tasks(loop) if not task.done()]
                    for task in pending:
                        task.cancel()
                    if pending:
                        loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
                except Exception:  # silent: teardown or cleanup, best effort
                    pass
                loop.close()

        self._thread = threading.Thread(target=run_loop, name="px4-link", daemon=True)
        self._thread.start()
        ready.wait(5.0)

    def stop(self, timeout: float = STOP_TIMEOUT_SECONDS) -> None:
        self._stopping.set()
        loop, task, thread = self._loop, self._main_task, self._thread
        if loop is not None and task is not None and not loop.is_closed():
            try:
                loop.call_soon_threadsafe(task.cancel)
            except RuntimeError:  # silent: teardown or cleanup, best effort
                pass
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout)
        self._thread = None
        self._set_telemetry(connected=False, armed=None, in_air=None, landed_state="UNKNOWN")

    # -- readings ------------------------------------------------------------

    def telemetry(self) -> Px4Telemetry:
        with self._lock:
            return self._telemetry

    @property
    def connected(self) -> bool:
        return self.telemetry().connected and self._system is not None

    def gps_fix(self) -> str | None:
        """The last GPS fix type name (``NO_FIX``, ``FIX_3D``, ...), or None."""
        with self._lock:
            return self._gps_fix

    def connected_since(self) -> float | None:
        """Monotonic time PX4 last became connected; None while disconnected."""
        with self._lock:
            return self._connected_since

    def status(self) -> dict[str, Any]:
        with self._lock:
            telemetry = self._telemetry
            return {
                "address": f"{self.address}:{self.port}",
                "connected": telemetry.connected,
                "armed": telemetry.armed,
                "in_air": telemetry.in_air,
                "landed_state": telemetry.landed_state,
                "gps_fix": self._gps_fix,
                "connection_attempts": self._attempts,
                "last_error": self._last_error,
                "heartbeat_age_s": _rounded(self._streams.heartbeat_age()),
                "streams": self._streams.snapshot(),
            }

    # -- MAVSDK work -----------------------------------------------------------

    def submit(
        self,
        coro_factory: Callable[[Any], Awaitable[T]],
        timeout_s: float | None,
        *,
        lock_timeout_s: float | None = None,
    ) -> "concurrent.futures.Future[T]":
        """Run ``coro_factory(system)`` on the link's loop holding the shared lock.

        ``timeout_s`` bounds the work once the lock is held; ``lock_timeout_s``
        bounds the wait for the lock (None: wait for the current holder).
        """
        loop = self._loop
        if loop is None or loop.is_closed() or self._stopping.is_set():
            raise Px4LinkUnavailable("the PX4 link is not running")
        if not self.connected:
            raise Px4LinkUnavailable("the PX4 link is not connected")
        return asyncio.run_coroutine_threadsafe(
            self._exclusive_run(coro_factory, timeout_s, lock_timeout_s), loop
        )

    def run(
        self,
        coro_factory: Callable[[Any], Awaitable[T]],
        timeout_s: float | None,
        *,
        lock_timeout_s: float | None = None,
    ) -> T:
        """``submit`` and wait for the result; never call it from the link's loop."""
        if self._thread is not None and threading.current_thread() is self._thread:
            raise RuntimeError("Px4Link.run called from the link's own loop")
        future = self.submit(coro_factory, timeout_s, lock_timeout_s=lock_timeout_s)
        try:
            return future.result()
        except concurrent.futures.CancelledError as exc:
            raise Px4LinkUnavailable("the PX4 link stopped during the operation") from exc

    async def _exclusive_run(
        self,
        coro_factory: Callable[[Any], Awaitable[T]],
        timeout_s: float | None,
        lock_timeout_s: float | None,
    ) -> T:
        assert self._exclusive is not None
        if lock_timeout_s is None:
            await self._exclusive.acquire()
        else:
            await asyncio.wait_for(self._exclusive.acquire(), lock_timeout_s)
        try:
            system = self._system
            if system is None or not self.telemetry().connected:
                raise Px4LinkUnavailable("the PX4 link is not connected")
            if timeout_s is None:
                return await coro_factory(system)
            return await asyncio.wait_for(coro_factory(system), timeout_s)
        finally:
            self._exclusive.release()

    # -- the connection --------------------------------------------------------

    async def _main(self) -> None:
        backoff = self._backoff_initial
        while not self._stopping.is_set():
            system = None
            try:
                with self._lock:
                    self._attempts += 1
                system = await self._connect()
                if system is None:
                    raise ConnectionError(
                        f"mavsdk_server is not serving on {self.address}:{self.port} "
                        "(iii-px4-link.service down, or PX4 not discovered yet)"
                    )
                backoff = self._backoff_initial
                await self._follow(system)
                raise ConnectionError("the PX4 link's telemetry streams ended")
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                with self._lock:
                    self._last_error = str(exc) or type(exc).__name__
            finally:
                self._system = None
                self._set_telemetry(connected=False, armed=None, in_air=None, landed_state="UNKNOWN")
                if system is not None:
                    await _close_system(system)
            await asyncio.sleep(backoff)
            backoff = min(self._backoff_max, backoff * 2)

    async def _connect(self) -> Any:
        if not self._custom_factory and not await _port_open(
            self.address, self.port, PROBE_TIMEOUT_SECONDS
        ):
            return None
        created = self._factory(self.address, self.port)
        if inspect.isawaitable(created):
            created = await asyncio.wait_for(created, self._connect_timeout)
        return created

    async def _follow(self, system: Any) -> None:
        """Follow the streams until one ends or fails (the server went away)."""
        self._system = system
        telemetry = system.telemetry
        streams = [HEARTBEAT_STREAM, "landed_state"]
        tasks = [
            asyncio.create_task(self._watch_heartbeat(telemetry.armed())),
            asyncio.create_task(self._watch(telemetry.landed_state(), "landed_state")),
        ]
        gps_info = getattr(telemetry, "gps_info", None)
        if callable(gps_info):
            streams.append("gps_info")
            tasks.append(asyncio.create_task(self._watch_gps(gps_info())))
        LOGGER.info(
            "PX4 link client %s: following %s on %s:%s (PX4 heartbeat timeout %.1f s; no "
            "connection-state subscription)",
            CLIENT_NAME, ", ".join(streams), self.address, self.port, self._streams.heartbeat_timeout_s,
        )
        # Not part of the streams: neither ends the follow.
        guards = [
            asyncio.create_task(self._heartbeat_watchdog()),
            asyncio.create_task(self._streams.probe_loop()),
        ]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                if not task.cancelled() and task.exception() is not None:
                    raise task.exception()  # type: ignore[misc]
        finally:
            for task in tasks + guards:
                task.cancel()
            await asyncio.gather(*tasks, *guards, return_exceptions=True)

    async def _watch_heartbeat(self, stream: Any) -> None:
        """``armed`` arrives once per PX4 heartbeat: it is the connection."""
        async for value in stream:
            self._streams.sample(HEARTBEAT_STREAM)
            if not self.telemetry().connected:
                with self._lock:
                    if self._connected_since is None:
                        self._connected_since = self._monotonic()
                    self._last_error = None
                self._streams.heartbeat_back()
                self._set_telemetry(connected=True, armed=bool(value))
            else:
                self._set_telemetry(armed=bool(value))

    async def _heartbeat_watchdog(self) -> None:
        period = min(0.5, self._streams.heartbeat_timeout_s / 4.0)
        while True:
            await asyncio.sleep(period)
            if self.telemetry().connected and not self._streams.heartbeat_fresh():
                # PX4 went quiet; mavsdk_server keeps the System and the
                # streams, and the next heartbeat connects the link again.
                self._streams.heartbeat_lost("the system daemon's PX4 link is disconnected; armed, in air "
                                             "and landed state unknown until it returns")
                self._set_telemetry(connected=False, armed=None, in_air=None, landed_state="UNKNOWN")

    async def _watch(self, stream: Any, field: str) -> None:
        async for value in stream:
            self._streams.sample(field)
            if field == "landed_state":
                name = _enum_name(value)
                if name in _IN_AIR_STATES:
                    self._set_telemetry(landed_state=name, in_air=True)
                elif name == "ON_GROUND":
                    self._set_telemetry(landed_state=name, in_air=False)
                else:
                    # Undefined: in air keeps its last value (as MAVSDK's in_air does).
                    self._set_telemetry(landed_state=name)
            else:
                self._set_telemetry(**{field: bool(value)})

    async def _watch_gps(self, stream: Any) -> None:
        async for info in stream:
            self._streams.sample("gps_info")
            with self._lock:
                self._gps_fix = _enum_name(getattr(info, "fix_type", None))

    def _set_telemetry(self, **changes: Any) -> None:
        with self._lock:
            current = self._telemetry
            if changes.get("connected") is False:
                self._connected_since = None
            changed = any(getattr(current, key) != value for key, value in changes.items())
            self._telemetry = replace(current, updated_monotonic=self._monotonic(), **changes)
            telemetry = self._telemetry
        if changed and self._on_telemetry is not None:
            try:
                self._on_telemetry(telemetry)
            except Exception:  # silent: reporting never fails its caller
                pass
