"""The runtime host's resources at 1 Hz beside each flight (docs/flight-data.md "Resources").

The system daemon samples, once a second, into the open flight's
``resources.jsonl`` (one JSON object per line, switched at each cut):

- ``cpu``: ``total`` and per core (``cores``), percent busy since the last
  sample; ``load``: the 1, 5 and 15 minute load averages;
- ``mem``: total and available MB;
- ``temp_c``: the SoC temperature; ``throttled_now``: the firmware's current
  throttling and under-voltage bits (sysfs ``get_throttled``, every sample);
  ``throttled``: ``vcgencmd get_throttled`` with the bits since boot (every
  ``VCGENCMD_PERIOD_S``), so that a short event between two samples shows;
- ``disk``: free GB and used percent of the flight data disk;
- ``procs``: per III process (each managed entity and boot-level service
  with all its descendants, the system daemon, the recorder, the PX4 link,
  the Runtime API) its CPU percent of one core, resident MB and threads
  (``mavsdk_server``'s thread count grows with every gRPC stream it never
  released: the PX4 link's leaks show there);
- ``monitor_ms``: the CPU time this sample cost the monitor itself.

Everything comes from ``/proc`` and ``/sys`` (no subprocess except the
occasional ``vcgencmd``); the process tree is rebuilt every
``RESCAN_PERIOD_S`` from ``/proc/<pid>/stat``, and between rescans only the
known processes are read. Without ``/sys`` sources (SIM on a workstation)
the fields are null.

API: ``ResourceMonitor(roots, *, proc_root, sys_root, ...)``; ``roots()`` ->
``{name: pid}``; ``.start()``, ``.stop()``, ``.switch(path | None)``,
``.sample() -> dict`` (one sample, for tests), ``.status()``.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time
from typing import Any, Callable, Mapping, TextIO

from . import layout

RESOURCES_FILE = "resources.jsonl"
PERIOD_S = 1.0
RESCAN_PERIOD_S = 10.0
VCGENCMD_PERIOD_S = 30.0
FSYNC_PERIOD_S = 10.0
THROTTLED_SYSFS = "devices/platform/soc/soc:firmware/get_throttled"
THERMAL_ZONE = "class/thermal/thermal_zone0/temp"
# Processes outside the daemon's tree, found by their command line.
NAMED_PROCESSES = {
    "px4_link": "mavsdk_server",
    "runtime_api": "iii_drone_runtime",
}


def _read(path: Path) -> str | None:
    try:
        return path.read_text(encoding="ascii", errors="replace")
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None


def _stat_fields(text: str) -> list[str]:
    """Fields of /proc/<pid>/stat after the command name (field 3 on)."""
    return text[text.rfind(")") + 2:].split()


class ResourceMonitor:
    def __init__(
        self,
        roots: Callable[[], Mapping[str, int]],
        *,
        disk_path: Callable[[], Path] | None = None,
        proc_root: Path = Path("/proc"),
        sys_root: Path = Path("/sys"),
        now: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
        monotonic: Callable[[], float] = time.monotonic,
        vcgencmd: str | None = None,
        period_s: float = PERIOD_S,
        self_pid: int | None = None,
    ):
        self._roots = roots
        self._disk_path = disk_path or layout.flight_data_root
        self._proc = Path(proc_root)
        self._sys = Path(sys_root)
        self._now = now
        self._monotonic = monotonic
        self._vcgencmd = vcgencmd if vcgencmd is not None else shutil.which("vcgencmd")
        self._period_s = period_s
        self._self_pid = self_pid if self_pid is not None else os.getpid()
        self._tick = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
        self._page_mb = (os.sysconf("SC_PAGE_SIZE") if hasattr(os, "sysconf") else 4096) / 1e6
        self._lock = threading.Lock()
        self._stream: TextIO | None = None
        self._path: Path | None = None
        self._last_fsync = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # The previous CPU reading: totals, per core, per process (pid -> jiffies).
        self._cpu_prev: list[tuple[int, int]] | None = None
        self._proc_prev: dict[int, int] = {}
        self._prev_at: float | None = None
        self._members: dict[int, str] = {}
        self._next_rescan = 0.0
        self._next_vcgencmd = 0.0
        self._throttled: str | None = None
        self._samples = 0
        self._last_error: str | None = None
        self._monitor_ms: float | None = None

    # -- lifecycle ---------------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="flight-data-resources", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3.0)
        self._thread = None
        self.switch(None)

    def switch(self, flight_path: Path | None) -> None:
        """Write into ``flight_path/resources.jsonl`` from now on (None: nowhere)."""
        with self._lock:
            self._close_stream()
            self._path = Path(flight_path) / RESOURCES_FILE if flight_path is not None else None

    def _close_stream(self) -> None:
        if self._stream is not None:
            try:
                self._stream.flush()
                os.fsync(self._stream.fileno())
                self._stream.close()
            except OSError:  # silent: teardown or cleanup, best effort
                pass
        self._stream = None

    def _run(self) -> None:
        next_at = self._monotonic()
        while not self._stop.is_set():
            next_at += self._period_s
            try:
                self._write(self.sample())
            except Exception as exc:  # never let the thread die
                self._last_error = f"resource sample failed: {type(exc).__name__}: {exc}"
            delay = next_at - self._monotonic()
            if delay < 0:
                next_at = self._monotonic()
                delay = 0
            self._stop.wait(delay)

    def _write(self, sample: Mapping[str, Any]) -> None:
        line = json.dumps(sample, separators=(",", ":")) + "\n"
        with self._lock:
            if self._path is None:
                return
            if self._stream is None:
                if not self._path.parent.is_dir():
                    return  # the flight folder was renamed or deleted
                self._stream = self._path.open("a", encoding="utf-8")
            self._stream.write(line)
            self._stream.flush()
            now = self._monotonic()
            if now - self._last_fsync >= FSYNC_PERIOD_S:
                os.fsync(self._stream.fileno())
                self._last_fsync = now
        self._samples += 1

    # -- sampling ----------------------------------------------------------------

    def _cpu_times(self) -> list[tuple[int, int]]:
        """(busy, total) jiffies of all CPUs, then of each core."""
        text = _read(self._proc / "stat") or ""
        out = []
        for line in text.splitlines():
            if not line.startswith("cpu"):
                break
            values = [int(value) for value in line.split()[1:]]
            idle = values[3] + (values[4] if len(values) > 4 else 0)
            total = sum(values[:8])
            out.append((total - idle, total))
        return out

    def _rescan(self) -> None:
        """Map every process of the III trees to its entity name."""
        parents: dict[int, int] = {}
        unmatched = []
        for entry in self._proc.iterdir():
            if not entry.name.isdigit():
                continue
            text = _read(entry / "stat")
            if not text:
                continue
            try:
                parents[int(entry.name)] = int(_stat_fields(text)[1])
            except (IndexError, ValueError):
                continue
            unmatched.append(int(entry.name))
        roots = {int(pid): name for name, pid in (self._roots() or {}).items() if pid}
        members: dict[int, str] = {}
        for pid in parents:
            walk, seen = pid, 0
            while walk and walk not in roots and seen < 64:
                if walk == self._self_pid:
                    walk = 0
                    break
                walk = parents.get(walk, 0)
                seen += 1
            if walk in roots:
                members[pid] = roots[walk]
        members[self._self_pid] = "system_daemon"
        for pid in unmatched:
            if pid in members:
                continue
            raw = _read(self._proc / str(pid) / "cmdline")
            if not raw:
                continue
            for name, needle in NAMED_PROCESSES.items():
                if needle in raw:
                    members[pid] = name
                    break
        self._members = members

    def _throttled_now(self) -> str | None:
        text = _read(self._sys / THROTTLED_SYSFS)
        if text is None:
            return None
        try:
            return hex(int(text.strip() or "0", 16))
        except ValueError:  # silent: not a valid value; the fallback stands in
            return None

    def _throttled_since_boot(self) -> str | None:
        if not self._vcgencmd:
            return None
        try:
            result = subprocess.run([self._vcgencmd, "get_throttled"], capture_output=True, text=True,
                                    timeout=2.0, check=False)
        except (OSError, subprocess.SubprocessError):  # silent: absent or unreadable; the fallback stands in
            return None
        text = result.stdout.strip()
        return text.split("=", 1)[1] if "=" in text else None

    def sample(self) -> dict[str, Any]:
        started = time.thread_time()
        moment = self._monotonic()
        if moment >= self._next_rescan:
            self._next_rescan = moment + RESCAN_PERIOD_S
            self._rescan()
        if moment >= self._next_vcgencmd:
            self._next_vcgencmd = moment + VCGENCMD_PERIOD_S
            self._throttled = self._throttled_since_boot()
        cpu = self._cpu_times()
        sample: dict[str, Any] = {"t": _iso(self._now())}
        if self._cpu_prev is not None and cpu and len(cpu) == len(self._cpu_prev):
            usage = []
            for (busy, total), (busy0, total0) in zip(cpu, self._cpu_prev):
                span = total - total0
                usage.append(round(100.0 * (busy - busy0) / span, 1) if span > 0 else 0.0)
            sample["cpu"] = {"total": usage[0], "cores": usage[1:]}
        else:
            sample["cpu"] = {"total": None, "cores": []}
        self._cpu_prev = cpu
        load = (_read(self._proc / "loadavg") or "").split()
        sample["load"] = [float(value) for value in load[:3]] if len(load) >= 3 else None
        meminfo = {}
        for line in (_read(self._proc / "meminfo") or "").splitlines():
            key, _, rest = line.partition(":")
            if key in ("MemTotal", "MemAvailable"):
                meminfo[key] = int(rest.split()[0]) / 1024
        sample["mem"] = {"total_mb": round(meminfo.get("MemTotal", 0)), "available_mb": round(meminfo.get("MemAvailable", 0))} if meminfo else None
        temp = _read(self._sys / THERMAL_ZONE)
        try:
            sample["temp_c"] = round(int(temp.strip()) / 1000.0, 1) if temp else None
        except ValueError:
            sample["temp_c"] = None
        sample["throttled_now"] = self._throttled_now()
        sample["throttled"] = self._throttled
        try:
            usage = os.statvfs(str(self._disk_path()))
            total = usage.f_blocks * usage.f_frsize
            free = usage.f_bavail * usage.f_frsize
            sample["disk"] = {"free_gb": round(free / 1e9, 2), "used_pct": round(100.0 * (1 - free / total), 1) if total else None}
        except OSError:
            sample["disk"] = None
        elapsed = moment - self._prev_at if self._prev_at is not None else None
        procs: dict[str, dict[str, float]] = {}
        current: dict[int, int] = {}
        for pid, name in list(self._members.items()):
            text = _read(self._proc / str(pid) / "stat")
            if not text:
                continue
            fields = _stat_fields(text)
            try:
                jiffies = int(fields[11]) + int(fields[12])
                threads = int(fields[17])
                rss = int(fields[21]) * self._page_mb
            except (IndexError, ValueError):
                continue
            current[pid] = jiffies
            entry = procs.setdefault(name, {"cpu": 0.0, "rss_mb": 0.0, "n": 0, "threads": 0})
            entry["rss_mb"] += rss
            entry["n"] += 1
            entry["threads"] += threads
            if elapsed and pid in self._proc_prev:
                entry["cpu"] += 100.0 * (jiffies - self._proc_prev[pid]) / self._tick / elapsed
        self._proc_prev = current
        self._prev_at = moment
        sample["procs"] = {
            name: {"cpu": round(entry["cpu"], 1) if elapsed else None, "rss_mb": round(entry["rss_mb"], 1),
                   "n": int(entry["n"]), "threads": int(entry["threads"])}
            for name, entry in sorted(procs.items())
        }
        self._monitor_ms = round((time.thread_time() - started) * 1000.0, 2)
        sample["monitor_ms"] = self._monitor_ms
        return sample

    def status(self) -> dict[str, Any]:
        return {
            "running": self._thread is not None and self._thread.is_alive(),
            "file": str(self._path) if self._path is not None else None,
            "samples": self._samples,
            "monitor_ms": self._monitor_ms,
            "processes": len(self._members),
            "error": self._last_error,
        }


def _iso(moment: datetime) -> str:
    moment = layout.utc(moment)
    return moment.strftime("%Y-%m-%dT%H:%M:%S.") + f"{moment.microsecond // 1000:03d}Z"
