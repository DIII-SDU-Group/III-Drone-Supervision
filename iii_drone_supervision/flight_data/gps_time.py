"""PX4's GPS time as a chrony reference clock (docs/flight-data.md "Time base").

The Pi has no battery-backed clock: after a power cycle its clock is stale
until chrony reaches a time source, and in the field there is no network.
PX4's GPS carries UTC. While the GPS has a 3D fix (or better), the system
daemon hands chrony one sample a second through chrony's shared-memory
reference clock (the NTP SHM protocol gpsd uses), provisioned by
``deployment/ansible/roles/time`` as::

    refclock SHM 2:perm=0666 refid PX4G poll 2 precision 1e-1 delay 0.2

A sample is the GPS's UTC at PX4's publication of ``vehicle_gps_position``
(``time_utc_usec`` plus the publication's delay after the measurement,
``timestamp - timestamp_sample``) and the Pi's clock when the middleware
received it (the subscription's ``received_timestamp``). The transport adds
milliseconds; chrony's ``precision`` and ``delay`` above leave room for it.
Without a 3D fix nothing is sent, so chrony never follows a GPS without a
position. Where chrony has no such segment (a workstation, a devcontainer)
the feeder stays ``unavailable`` and tries again every ``RETRY_ATTACH_S``.

API: ``gps_sample(fix_type, time_utc_usec, timestamp, timestamp_sample,
received_ns) -> (utc_ns, received_ns) | None``; ``ChronyShm.attach(unit)``
(None when chrony has no such segment), ``.write(utc_ns, received_ns)``;
``GpsTimeFeeder(attach=..., clock=...)``: ``.on_gps(...)`` (the RosInputs
callback; never raises), ``.status() -> dict``.
"""

from __future__ import annotations

import ctypes
import threading
import time
from typing import Any, Callable

# chrony's SHM reference clock unit: units 0 and 1 are root-only (gpsd's);
# 2 and up take a permission (``perm``), so the daemon's user can write.
SHM_UNIT = 2
SHM_KEY_BASE = 0x4E545030  # "NTP0"
# GPS fix types (px4_msgs SensorGps): 3 = 3D, 4 = DGPS, 5/6 = RTK.
MIN_FIX_TYPE = 3
# Nothing before 2024 is a GPS's UTC (an unset field, a simulator's epoch).
MIN_UTC_USEC = 1_704_067_200 * 1_000_000
# A sample older than this at publication is not used.
MAX_SAMPLE_AGE_USEC = 1_000_000
SAMPLE_PERIOD_S = 1.0
RETRY_ATTACH_S = 30.0
# log2 of the samples' precision in seconds (about 60 ms).
PRECISION = -4


def gps_sample(fix_type: int, time_utc_usec: int, timestamp: int, timestamp_sample: int,
               received_ns: int) -> tuple[int, int] | None:
    """(the GPS's UTC at publication, the Pi's clock at reception), both ns; None without a usable fix."""
    if int(fix_type) < MIN_FIX_TYPE or int(time_utc_usec) < MIN_UTC_USEC or int(received_ns) <= 0:
        return None
    age = int(timestamp) - int(timestamp_sample) if int(timestamp_sample) > 0 else 0
    if age < 0 or age > MAX_SAMPLE_AGE_USEC:
        return None
    return (int(time_utc_usec) + age) * 1000, int(received_ns)


class _ShmTime(ctypes.Structure):
    # struct shmTime of the NTP SHM protocol (ntpd's refclock_shm.c, chrony's refclock_shm.c).
    _fields_ = [
        ("mode", ctypes.c_int),
        ("count", ctypes.c_int),
        ("clockTimeStampSec", ctypes.c_long),
        ("clockTimeStampUSec", ctypes.c_int),
        ("receiveTimeStampSec", ctypes.c_long),
        ("receiveTimeStampUSec", ctypes.c_int),
        ("leap", ctypes.c_int),
        ("precision", ctypes.c_int),
        ("nsamples", ctypes.c_int),
        ("valid", ctypes.c_int),
        ("clockTimeStampNSec", ctypes.c_uint),
        ("receiveTimeStampNSec", ctypes.c_uint),
        ("dummy", ctypes.c_int * 8),
    ]


class ChronyShm:
    """chrony's SHM segment of one unit, attached (never created: chrony owns it)."""

    def __init__(self, segment: _ShmTime):
        self._segment = segment

    @classmethod
    def attach(cls, unit: int = SHM_UNIT) -> "ChronyShm | None":
        try:
            libc = ctypes.CDLL(None, use_errno=True)
            libc.shmget.restype = ctypes.c_int
            libc.shmget.argtypes = (ctypes.c_int, ctypes.c_size_t, ctypes.c_int)
            libc.shmat.restype = ctypes.c_void_p
            libc.shmat.argtypes = (ctypes.c_int, ctypes.c_void_p, ctypes.c_int)
        except (OSError, AttributeError):  # silent: no libc here; the feeder stays unavailable
            return None
        identifier = libc.shmget(SHM_KEY_BASE + int(unit), ctypes.sizeof(_ShmTime), 0)
        if identifier < 0:
            return None
        address = libc.shmat(identifier, None, 0)
        if address in (None, ctypes.c_void_p(-1).value):
            return None
        return cls(_ShmTime.from_address(address))

    def write(self, utc_ns: int, received_ns: int, *, precision: int = PRECISION) -> None:
        """One sample, by the protocol's mode 1 (the reader checks ``count`` around its read)."""
        segment = self._segment
        segment.mode = 1
        segment.count += 1
        segment.valid = 0
        segment.clockTimeStampSec, clock_ns = divmod(int(utc_ns), 1_000_000_000)
        segment.clockTimeStampUSec = clock_ns // 1000
        segment.clockTimeStampNSec = clock_ns
        segment.receiveTimeStampSec, receive_ns = divmod(int(received_ns), 1_000_000_000)
        segment.receiveTimeStampUSec = receive_ns // 1000
        segment.receiveTimeStampNSec = receive_ns
        segment.leap = 0
        segment.precision = int(precision)
        segment.nsamples = 0
        segment.count += 1
        segment.valid = 1


class GpsTimeFeeder:
    """Hands chrony PX4's GPS time while the GPS has a 3D fix (``on_gps``, about 1 Hz)."""

    def __init__(self, *, attach: Callable[[], Any] = ChronyShm.attach,
                 clock: Callable[[], float] = time.monotonic, enabled: Callable[[], bool] = lambda: True):
        self._attach = attach
        self._clock = clock
        self._enabled = enabled
        self._shm: Any = None
        self._next_attach = 0.0
        self._next_sample = 0.0
        self._lock = threading.Lock()
        self._state = "waiting"
        self._fix_type: int | None = None
        self._offset_s: float | None = None
        self._samples = 0
        self._detail = "no GPS sample yet"

    def on_gps(self, fix_type: int, time_utc_usec: int, timestamp: int, timestamp_sample: int,
               received_ns: int) -> None:
        try:
            self._on_gps(fix_type, time_utc_usec, timestamp, timestamp_sample, received_ns)
        except Exception as exc:  # the clock feed never disturbs the inputs
            self._state, self._detail = "error", f"{type(exc).__name__}: {exc}"

    def _on_gps(self, fix_type: int, time_utc_usec: int, timestamp: int, timestamp_sample: int,
                received_ns: int) -> None:
        with self._lock:
            self._fix_type = int(fix_type)
            if not self._enabled():
                self._state, self._detail = "off", "not fed on this profile"
                return
            sample = gps_sample(fix_type, time_utc_usec, timestamp, timestamp_sample, received_ns)
            if sample is None:
                self._state = "no_fix"
                self._detail = f"GPS fix type {int(fix_type)}: no UTC handed to chrony (needs a 3D fix)"
                return
            now = self._clock()
            if now < self._next_sample:
                return
            self._next_sample = now + SAMPLE_PERIOD_S
            if self._shm is None:
                if now < self._next_attach:
                    return
                self._next_attach = now + RETRY_ATTACH_S
                self._shm = self._attach()
                if self._shm is None:
                    self._state = "unavailable"
                    self._detail = (f"chrony has no SHM {SHM_UNIT} reference clock here "
                                    "(provisioned on the aircraft by deployment/ansible/roles/time)")
                    return
            utc_ns, local_ns = sample
            self._shm.write(utc_ns, local_ns)
            self._samples += 1
            self._offset_s = round((utc_ns - local_ns) / 1e9, 3)
            self._state, self._detail = "feeding", "PX4 GPS UTC handed to chrony"

    def status(self) -> dict[str, Any]:
        with self._lock:
            return {"state": self._state, "fix_type": self._fix_type, "offset_s": self._offset_s,
                    "samples": self._samples, "detail": self._detail}
