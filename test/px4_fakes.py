"""A fake MAVSDK System for the PX4 link, clock keeper and log downloader tests."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import re
import threading
import time
from types import SimpleNamespace
from typing import Any


class FakeVehicle:
    """What PX4 reports; tests change it from their own thread."""

    def __init__(self):
        self.connected = True
        self.armed = False
        self.in_air = False
        self.landed_state = "ON_GROUND"
        self.gps_fix = "NO_FIX"
        # PX4's clock minus UTC, in seconds.
        self.clock_offset = 0.0
        self.entries: list[SimpleNamespace] = []
        # Bytes per chunk and seconds per chunk of a download.
        self.chunk = 4096
        self.chunk_seconds = 0.002
        self.shell_sent: list[str] = []
        self.downloads: list[tuple[int, str, float]] = []  # (id, path, start monotonic)
        self.background_done: list[float] = []  # when a cancelled transfer finished
        self.list_calls = 0
        self.fail_list = False
        # The next this many listings fail (PX4's logger still coming up).
        self.fail_list_times = 0
        # The next this many shell commands fail.
        self.fail_shell_times = 0
        self.lock = threading.Lock()
        # Action.reboot: PX4 goes quiet for reboot_down_s, then answers
        # heartbeats, then parameters after param_delay_s more.
        self.reboots = 0
        self.deny_reboot: str | None = None
        self.reboot_returns = True
        self.reboot_down_s = 0.2
        self.param_delay_s = 0.1
        self.params_ready = True

    def add_entry(self, id_: int, date: str, size: int) -> SimpleNamespace:
        entry = SimpleNamespace(id=id_, date=date, size_bytes=size)
        self.entries.append(entry)
        return entry


def _name(value: str) -> SimpleNamespace:
    return SimpleNamespace(name=value)


async def _follow(read, interval: float = 0.005):
    """Yield ``read()`` now and whenever it changes."""
    last = object()
    while True:
        value = read()
        if value != last:
            last = value
            yield value
        await asyncio.sleep(interval)


class _Core:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle

    async def connection_state(self):
        async for value in _follow(lambda: self._vehicle.connected):
            yield SimpleNamespace(is_connected=value)


class _Telemetry:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle

    async def armed(self):
        async for value in _follow(lambda: self._vehicle.armed):
            yield value

    async def in_air(self):
        async for value in _follow(lambda: self._vehicle.in_air):
            yield value

    async def landed_state(self):
        async for value in _follow(lambda: self._vehicle.landed_state):
            yield _name(value)

    async def gps_info(self):
        async for value in _follow(lambda: self._vehicle.gps_fix):
            yield SimpleNamespace(fix_type=_name(value), num_satellites=0)


_SET = re.compile(r'date -u -s "(\w{3}) (\d{2}) (\d{2}):(\d{2}):(\d{2}) (\d{4})"')
_MONTHS = ("Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec")


class _Shell:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle
        self._output: list[str] = []

    async def send(self, command: str) -> None:
        vehicle = self._vehicle
        vehicle.shell_sent.append(command)
        if vehicle.fail_shell_times > 0:
            vehicle.fail_shell_times -= 1
            raise RuntimeError("SERIAL_CONTROL timed out")
        match = _SET.match(command)
        if match:
            month, day, hour, minute, second, year = match.groups()
            target = datetime(int(year), _MONTHS.index(month) + 1, int(day), int(hour),
                              int(minute), int(second), tzinfo=timezone.utc)
            vehicle.clock_offset = target.timestamp() - time.time()
            self._output.append(f"{command}\n")
        elif command == "date -u":
            px4 = datetime.now(timezone.utc) + timedelta(seconds=vehicle.clock_offset)
            self._output.append("date -u\n" + px4.strftime("%a, %b %d %H:%M:%S %Y") + "\nnsh> ")

    async def receive(self):
        index = len(self._output)
        while True:
            while index < len(self._output):
                yield self._output[index]
                index += 1
            await asyncio.sleep(0.005)


class _LogFiles:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle

    async def get_entries(self):
        vehicle = self._vehicle
        with vehicle.lock:
            vehicle.list_calls += 1
            if vehicle.fail_list_times > 0:
                vehicle.fail_list_times -= 1
                raise RuntimeError("LOG_REQUEST_LIST timed out")
            if vehicle.fail_list:
                raise RuntimeError("LOG_REQUEST_LIST timed out")
            return [SimpleNamespace(**vars(entry)) for entry in vehicle.entries]

    async def download_log_file(self, entry, path):
        vehicle = self._vehicle
        size = int(entry.size_bytes)
        vehicle.downloads.append((int(entry.id), path, time.monotonic()))
        state = {"written": 0}

        def write_chunk(handle) -> None:
            count = min(vehicle.chunk, size - state["written"])
            handle.write(b"\0" * count)
            handle.flush()
            state["written"] += count

        handle = open(path, "wb")
        finished = False
        try:
            while state["written"] < size:
                write_chunk(handle)
                await asyncio.sleep(vehicle.chunk_seconds)
                yield SimpleNamespace(progress=state["written"] / size)
            finished = True
        finally:
            if finished:
                handle.close()
            else:
                # Like mavsdk_server: closing the stream does not stop the transfer.
                def keep_sending() -> None:
                    while state["written"] < size:
                        write_chunk(handle)
                        time.sleep(vehicle.chunk_seconds)
                    handle.close()
                    vehicle.background_done.append(time.monotonic())

                threading.Thread(target=keep_sending, daemon=True).start()


class _Action:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle

    async def reboot(self) -> None:
        vehicle = self._vehicle
        vehicle.reboots += 1
        if vehicle.deny_reboot:
            raise RuntimeError(vehicle.deny_reboot)

        def cycle() -> None:
            vehicle.params_ready = False
            vehicle.connected = False
            if not vehicle.reboot_returns:
                return
            time.sleep(vehicle.reboot_down_s)
            vehicle.connected = True
            time.sleep(vehicle.param_delay_s)
            vehicle.params_ready = True

        threading.Thread(target=cycle, daemon=True).start()


class _Param:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle
        self.reads: list[str] = []

    async def get_param_int(self, name: str) -> int:
        self.reads.append(name)
        if not self._vehicle.params_ready:
            raise RuntimeError("PARAM_REQUEST_READ timed out")
        return 4001


class FakeSystem:
    def __init__(self, vehicle: FakeVehicle | None = None):
        self.vehicle = vehicle or FakeVehicle()
        self.core = _Core(self.vehicle)
        self.telemetry = _Telemetry(self.vehicle)
        self.shell = _Shell(self.vehicle)
        self.log_files = _LogFiles(self.vehicle)
        self.action = _Action(self.vehicle)
        self.param = _Param(self.vehicle)
        self.closed = False

    async def close(self) -> None:
        self.closed = True


def wait_until(predicate, timeout: float = 5.0, interval: float = 0.01) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return bool(predicate())


@dataclass
class Flight:
    id: str
    path: Any
    started_at: Any
    ended_at: Any = None
