"""A fake MAVSDK System for the PX4 link, clock keeper and log downloader tests."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import re
import struct
import threading
import time
from types import SimpleNamespace
from typing import Any, Sequence


class FakeVehicle:
    """What PX4 reports; tests change it from their own thread."""

    def __init__(self):
        self.connected = True
        # PX4's heartbeat period (MAVSDK's telemetry.armed() streams once per heartbeat).
        self.heartbeat_s = 0.01
        self.armed = False
        self.in_air = False
        self.landed_state = "ON_GROUND"
        self.gps_fix = "NO_FIX"
        # PX4's clock minus UTC, in seconds.
        self.clock_offset = 0.0
        self.entries: list[SimpleNamespace] = []
        # Log id -> the bytes a download writes (zeros otherwise).
        self.contents: dict[int, bytes] = {}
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

    def add_entry(self, id_: int, date: str, size: int | None = None, content: bytes | None = None) -> SimpleNamespace:
        """A log PX4 lists; ``content`` (a ULog, ``make_ulog``) is what a download writes."""
        entry = SimpleNamespace(id=id_, date=date, size_bytes=len(content) if content is not None else size)
        self.entries.append(entry)
        if content is not None:
            self.contents[id_] = content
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
        # mavsdk_server never drops a connection-state subscription: the
        # III clients must never open one (mavsdk_streams).
        self.connection_state_calls = 0

    async def connection_state(self):
        self.connection_state_calls += 1
        async for value in _follow(lambda: self._vehicle.connected):
            yield SimpleNamespace(is_connected=value)


class _Telemetry:
    def __init__(self, vehicle: FakeVehicle):
        self._vehicle = vehicle

    async def armed(self):
        """Once per heartbeat while PX4 answers, nothing while it is silent."""
        while True:
            if self._vehicle.connected:
                yield self._vehicle.armed
            await asyncio.sleep(self._vehicle.heartbeat_s)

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

        content = vehicle.contents.get(int(entry.id))

        def write_chunk(handle) -> None:
            count = min(vehicle.chunk, size - state["written"])
            if content is not None and len(content) == size:
                handle.write(content[state["written"]:state["written"] + count])
            else:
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


# -- ULog files ----------------------------------------------------------------------------

_LAND_DETECTED = ("vehicle_land_detected:uint64_t timestamp;float alt_max;bool freefall;bool ground_contact;"
                  "bool maybe_landed;bool landed;bool in_ground_effect;bool in_descend;uint8_t[2] _padding0;")
# A nested type before takeoff_time, as a check of the offsets.
_STAMP = "stamp:uint32_t seconds;uint32_t nanoseconds;"
_VEHICLE_STATUS = ("vehicle_status:uint64_t timestamp;stamp armed_at;uint64_t takeoff_time;uint8_t arming_state;"
                   "uint8_t[7] _padding0;")


def _message(kind: bytes, payload: bytes) -> bytes:
    return struct.pack("<HB", len(payload), kind[0]) + payload


def make_ulog(*, landed: Sequence[int] = (1, 1), takeoff_times: Sequence[int] = (0,), padding: int = 0,
              topics: Sequence[str] = ("vehicle_land_detected", "vehicle_status")) -> bytes:
    """A small ULog file: ``landed`` samples of vehicle_land_detected, ``takeoff_times`` of vehicle_status.

    ``padding`` adds that many log messages ('L') between the samples (a larger file).
    """
    out = bytearray(b"ULog\x01\x12\x35" + bytes([1]) + struct.pack("<Q", 1_000_000))
    out += _message(b"B", bytes(40))
    for fmt in (_STAMP, _LAND_DETECTED, _VEHICLE_STATUS):
        out += _message(b"F", fmt.encode())
    out += _message(b"I", bytes([len("char[3] ver")]) + b"char[3] ver" + b"v16")
    ids = {"vehicle_land_detected": 3, "vehicle_status": 7}
    for name in topics:
        out += _message(b"A", bytes([0]) + struct.pack("<H", ids[name]) + name.encode())
    stamp = 1_000_000
    sync = b"\x2f\x73\x13\x20\x25\x0c\xbb\x12"
    for index in range(max(len(landed), len(takeoff_times))):
        stamp += 100_000
        if "vehicle_land_detected" in topics and index < len(landed):
            payload = struct.pack("<Qf6B2B", stamp, 0.0, 0, 1, 1, landed[index], 0, 0, 0, 0)
            out += _message(b"D", struct.pack("<H", 3) + payload)
        if "vehicle_status" in topics and index < len(takeoff_times):
            payload = struct.pack("<QIIQB7B", stamp, 1, 2, takeoff_times[index], 2, *([0] * 7))
            out += _message(b"D", struct.pack("<H", 7) + payload)
        for _ in range(padding):
            out += _message(b"L", bytes([ord("6")]) + struct.pack("<Q", stamp) + b"padding line" * 4)
        out += _message(b"S", sync)
    return bytes(out)
