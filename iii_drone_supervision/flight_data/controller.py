"""The system daemon's flight data module (docs/flight-data.md).

``FlightDataController`` wires the building blocks of this package to the
system daemon:

- the open flight (``FlightRecord``) from III boot (``iii_boot``), from a
  daemon start that finds the previous daemon booted (``daemon_start``) or
  from the previous cut (``cut``), to the next cut, the shutdown
  (``shutdown``) or the daemon's stop (``daemon_stop``);
- the cut decision (``CutPolicy``), fed about 5 times a second from the PX4
  link's telemetry and the ROS inputs (``RosInputs``);
- at a cut: the journal copied into the closing flight, the old flight closed,
  the next one opened (``previous``/``next`` linked), the boot's recording
  split (``BagRecorder.split``: the recorder's split service closes the bag
  file, which moves into the closing flight; one recorder per boot), the node logs switched (``FlightLogRouter.switch``) and PX4's logs
  listed (``Px4LogDownloader.request_listing``): the flight that ended notes
  its PX4 log(s) as ``on_px4``. III keeps running;
- the PX4 link (``Px4Link``), clock (``Px4ClockKeeper``) and PX4 logs
  (``Px4LogDownloader``) for the daemon's whole life. PX4 logs are downloaded
  only on request (``request_px4_download``, ``iii flight-data pull``):
  refused unless the aircraft is disarmed and landed, the onboard clock is
  trusted and III's arming authority confirms PX4 denies arming for the
  download's hold (``DownloadArmingLock`` over the daemon's ``ArmingHolds``);
  arming cancels a download all the same. The request may also name PX4 logs
  (``px4_logs``: latest, latest-flown, an id, a time), also logs of no flight
  (``<profile>/px4-only``), or only list PX4's logs (``list_logs``, ``iii
  flight-data px4-logs``). Without III booted the system daemon still runs
  and lists PX4's logs, but the arming authority (a boot service) does not
  run, so every download is refused at once with how to proceed;
- refusals (``command_gate``): while a PX4 log downloads (or PX4 still sends
  a cancelled one), ``restart``, ``shutdown``, ``kill_session``,
  ``service_stop`` and ``service_restart`` are refused
  (``PX4_LOG_DOWNLOAD_IN_PROGRESS``): they could stop the arming authority or
  the DDS agent that keep the aircraft on the ground meanwhile (``start`` and
  ``stop`` touch neither); while the flight controller reboots, ``boot``,
  ``start`` and ``restart`` are refused (``PX4_REBOOT_IN_PROGRESS``);
- the flight controller reboot (``request_px4_reboot``, ``iii px4 reboot``,
  ``px4_reboot.Px4Rebooter``): refused unless PX4 reports disarmed and
  landed, no mission or custom operation is active, no PX4 log downloads, no
  lifecycle command runs and III's flight stack is stopped; sent through the
  PX4 link and followed until PX4's parameters answer again, with
  ``px4_reboot`` events in the open flight, then PX4's logs listed (unless
  the listing when the link returned succeeded) and a clock check. While it
  runs the daemon holds arming (``system_daemon/px4_reboot``);
- the onboard clock: a flight opened while chrony has not synchronized the
  clock (no RTC on the Pi: after a power cycle the clock is stale until NTP)
  is marked ``clock_synchronized: false`` with its ``clock_reference`` (the
  boot id and wall minus monotonic time); when the clock steps, every such
  flight's times are shifted by the step and its folder renamed to its true
  start (``_redate``). The reference is on disk, so a daemon restarted in the
  same boot re-dates the flights its predecessor left; PX4 log downloads wait
  until the clock is trusted and no flight is left to re-date, so no log is
  assigned by a wrong time;
- the journal copy (every 30 s and at cuts), retention (at each flight open
  and every few minutes; on the aircraft profiles never an unpulled flight),
  the storage figures and warning, the recording's hard floor (below
  ``retention.hard_floor_bytes()`` free no bag records; it resumes in the open
  flight above the floor plus ``FLOOR_RESUME_MARGIN_BYTES``) and recovery at
  daemon start (flights left open closed as cut off; bags without metadata
  reindexed);
- ``status()``: the daemon's ``flight_data`` object (Runtime API, CLI, GUI).

Nothing here may break the system's boot, start or stop: every failure is
caught, printed, written to the open flight's timeline as ``error`` and kept
in ``status()['error']``.
"""

from __future__ import annotations

from collections import OrderedDict
import contextlib
from dataclasses import replace
from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import queue
import shutil
import socket
import subprocess
import threading
import time
from typing import Any, Callable, Iterable, Mapping, Sequence

from . import layout, retention
from .cut_policy import CutInputs, CutPolicy
from .arming_lock import DownloadArmingLock
from .journal import COPY_PERIOD_S, JournalCopier
from .node_logs import FlightLogRouter
from . import definitions as bag_definitions
from . import missions as mission_content
from .parameters import ParameterRecorder
from .resources import RESOURCES_FILE, ResourceMonitor, _iso as resource_time
from . import runtime_record
from .ros_inputs import nav_state_name
from .runtime_events import COPY_PERIOD_S as EVENTS_COPY_PERIOD_S, RuntimeEventCopier
from .software import software_version
from . import px4_reboot
from .record import CUT_OFF_REASON, FlightRecord, close_stale_open_flights
from .recorder import (
    BagRecorder,
    RecorderEvent,
    bag_directories,
    bags_needing_reindex,
    bags_size,
    load_manifest_or_fallback,
    recover_live_recordings,
    reindex_bag,
    repair_mcap,
    storage_files_in_order,
)
from .gps_time import GpsTimeFeeder
from ..log_retention import DEFAULT_ENTITY_LOG_MAX_BYTES, configured_max_bytes
from ..log_setup import get_logger

LOGGER = get_logger("iii.flight_data")


PX4_LOG_DOWNLOAD_IN_PROGRESS = "PX4_LOG_DOWNLOAD_IN_PROGRESS"
PX4_LOG_DOWNLOAD_REFUSED = "PX4_LOG_DOWNLOAD_REFUSED"
# Daemon commands refused while a PX4 log downloads: they could stop the
# arming authority or the DDS agent (boot services) that keep the aircraft on
# the ground meanwhile. A (cold) restart may shut III down and boot it again.
GATED_COMMANDS = ("restart", "shutdown", "kill_session", "service_stop", "service_restart")
# The daemon's arming hold while the flight controller reboots.
PX4_REBOOT_HOLD = "px4_reboot"
PX4_REBOOT_HOLD_REASON = "flight controller reboot running"

PROFILE_ENVIRONMENT = "III_SYSTEM_PROFILE"
# The pre-arm recording gate (docs/flight-data.md "Recording health"): on
# these profiles an unhealthy recording holds arming at III's arming authority.
RECORDING_GATE_PROFILES = ("real", "opti_track")
RECORDING_HOLD = "recording"
RECORDING_GATE_PERIOD_S = 1.0
# A flight open this long is split while idle (disarmed, not in the air, no
# mission or custom operation, for IDLE_QUIET_S): III left booted for days
# must not grow one record without bound (an 86 GB idle SIM flight filled a
# workstation's disk). The recording is split there as at every cut, so
# nothing is lost; never while armed or held. III_FLIGHT_DATA_IDLE_SPLIT_S
# overrides it (0: never).
IDLE_SPLIT_S = 1800.0
IDLE_QUIET_S = 120.0
IDLE_SPLIT_ENVIRONMENT = "III_FLIGHT_DATA_IDLE_SPLIT_S"

TICK_S = 0.2
# A change of the wall clock against the monotonic clock this large is a step.
CLOCK_STEP_S = 1.0
CLOCK_UNTRUSTED_DETAIL = "waiting for the onboard clock to synchronize"
CLOCK_REFERENCE = "clock_reference"
# Timeline events of a flight in which nothing ran yet (no node, no arm):
# its bag from before a clock step is dropped.
QUIET_EVENTS = frozenset({
    "flight_opened", "flight_renamed", "recording_started", "recording_stopped", "error",
    "clock_unsynchronized", "clock_synchronized", "px4_clock_set", "px4_log_listing", "px4_sd_card",
    "storage_warning", "storage_recovered",
    "processes_running", "parameters_recorded", "parameters_pending_at_boot", "px4_mode",
})
# The PX4 log downloader's events about PX4 rather than one log: noted in the
# open flight.
OPEN_FLIGHT_PX4_EVENTS = frozenset({"px4_log_listing", "px4_sd_card"})
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
# An operator's cut (``iii flight-data cut``, the GUI's "Cut flight"):
# the end reason of the closed flight and the start reason of the next.
OPERATOR_CUT = "operator_cut"
# The cut's reply waits this long for the closed flight's bag metadata.
OPERATOR_CUT_REINDEX_S = 30.0
# The profiles whose chrony takes PX4's GPS time (gps_time).
GPS_TIME_PROFILES = ("real", "opti_track")
# At the daemon's stop the closed flight's bag is reindexed within this long
# (systemd's stop timeout is 20 s); else the next daemon start does it.
STOP_REINDEX_S = 6.0
# <profile>/current: a link to the open flight, for followers across cuts.
CURRENT_LINK = "current"
RECORDER_POLL_S = 1.0
LOG_SYNC_S = 1.0
RETENTION_PERIOD_S = 300.0
# While storage is short, retention runs this often (a pull frees space soon).
RETENTION_SHORT_PERIOD_S = 60.0
STORAGE_PERIOD_S = 60.0
# The free space is checked against the hard floor this often.
FLOOR_CHECK_PERIOD_S = 5.0
# Recording resumes once the free space is this far above the hard floor.
FLOOR_RESUME_MARGIN_BYTES = 500_000_000
ROSBAG_INFO_PERIOD_S = 60.0
# The same error is written to the timeline at most this often.
ERROR_REPEAT_S = 60.0
RECORD_CACHE_SIZE = 16
# A started process's command line and environment are read this long after
# its start, once its launch has started its nodes.
PROCESS_SNAPSHOT_DELAY_S = 5.0
# A Mission Exit this close to the mission's end is its cause.
MISSION_EXIT_WINDOW_S = 10.0


def read_boot_id() -> str:
    """This boot's id: the monotonic clock is only comparable within one boot."""
    try:
        return BOOT_ID_PATH.read_text(encoding="ascii").strip()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return ""


def workspace_source() -> str:
    """``git describe`` of the workspace when cheaply available, else ""."""
    root = layout._workspace_root()
    if root is None or not (root / ".git").exists() or shutil.which("git") is None:
        return ""
    try:
        result = subprocess.run(
            ["git", "-C", str(root), "describe", "--always", "--dirty", "--tags"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):  # silent: absent or unreadable; the fallback stands in
        return ""
    return result.stdout.strip() if result.returncode == 0 else ""


def last_timeline_time(flight_dir: Path) -> datetime | None:
    """When a cut-off flight really ended: its last event before the
    recovery marked it cut off (reads the timeline's tail only)."""
    path = Path(flight_dir) / layout.TIMELINE_FILE
    try:
        with path.open("rb") as stream:
            size = stream.seek(0, os.SEEK_END)
            stream.seek(max(0, size - 8192))
            tail = stream.read()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None
    for line in reversed(tail.splitlines()):
        try:
            event = json.loads(line)
        except ValueError:
            continue
        if isinstance(event, dict):
            if event.get("event") == "flight_closed" and event.get("reason") == CUT_OFF_REASON:
                continue
            if event.get("event") == "error" and "cut off" in str(event.get("detail", "")):
                continue
            if event.get("event") in ("flight_ended_by_power_off", "recording_recovered", "rosbag_repaired"):
                continue
            moment = layout.parse_iso8601(event.get("t"))
            if moment is not None:
                return moment
    return None


def px4_log_download_message(px4_log: Mapping[str, Any]) -> str:
    """'PX4 log still downloading: <file>, 40 % of 16.0 MB, about 42 s left; ...'."""
    parts = []
    if px4_log.get("file"):
        parts.append(str(px4_log["file"]))
    progress = px4_log.get("progress")
    if isinstance(progress, (int, float)):
        text = f"{progress * 100:.0f} %"
        size = px4_log.get("size_bytes")
        if isinstance(size, (int, float)) and size > 0:
            text += f" of {size / 1e6:.1f} MB"
        parts.append(text)
    eta = px4_log.get("eta_seconds")
    if isinstance(eta, (int, float)) and eta >= 0:
        parts.append(f"about {int(round(eta))} s left")
    elif px4_log.get("detail"):
        parts.append(str(px4_log["detail"]))
    detail = "PX4 log still downloading"
    if parts:
        detail += ": " + ", ".join(parts)
    return detail + "; try again once it is done ('iii flight-data status')"


# An announced daemon stop this recent names its requester in ``flight_closed``.
DAEMON_STOP_ANNOUNCEMENT_S = 120.0


class FlightDataController:
    def __init__(
        self,
        *,
        root: Path | None = None,
        environ: Mapping[str, str] | None = None,
        link: Any = None,
        link_factory: Callable[[], Any] | None = None,
        clock_keeper_factory: Callable[..., Any] | None = None,
        downloader_factory: Callable[..., Any] | None = None,
        recorder_factory: Callable[[Any], Any] = BagRecorder,
        manifest_loader: Callable[[str], tuple[Any, str | None]] = load_manifest_or_fallback,
        ros_inputs: Any = None,
        journal: Any = None,
        fallback_logs_dir: Path | None = None,
        now: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
        monotonic: Callable[[], float] = time.monotonic,
        source: Callable[[], str] = workspace_source,
        host: str | None = None,
        reindex: Callable[[Path], bool] = reindex_bag,
        disk_usage: Callable[[str], Any] = shutil.disk_usage,
        threads: bool = True,
        tick_s: float = TICK_S,
        spawn: Callable[..., None] | None = None,
        clock_state: Callable[[], Any] | None = None,
        boot_id: Callable[[], str] = read_boot_id,
        rebooter_factory: Callable[..., Any] | None = None,
        arming_holds: Any = None,
        processes: Callable[[], Mapping[str, int]] | None = None,
        software: Callable[[], dict] | None = None,
        resource_monitor: Any = None,
        runtime_events: Any = None,
        mission_catalogs: Callable[[], Sequence[Path]] | None = None,
        setup_state: Callable[[], Mapping[str, Any]] | None = None,
        proc_root: Path = Path("/proc"),
    ):
        self._environ = environ if environ is not None else os.environ
        self.root = Path(root) if root is not None else layout.flight_data_root()
        self._link = link
        self._link_factory = link_factory
        self._clock_keeper_factory = clock_keeper_factory
        self._downloader_factory = downloader_factory
        self._recorder_factory = recorder_factory
        self._manifest_loader = manifest_loader
        self._ros_inputs = ros_inputs
        self._journal = journal if journal is not None else JournalCopier()
        self._now = now
        self._monotonic = monotonic
        self._source_fn = source
        self._source: str | None = None
        self._host = host if host is not None else socket.gethostname()
        self._reindex = reindex
        self._disk_usage = disk_usage
        self._threads_enabled = threads
        self._tick_s = tick_s
        self._spawn = spawn or (lambda target, *args: threading.Thread(target=target, args=args, daemon=True).start())
        if clock_state is None:
            from .px4_clock import ChronyClockMonitor

            clock_state = ChronyClockMonitor(missing_chrony_settled=True)
        self._clock_state = clock_state
        self._boot_id = boot_id
        # The processes III runs ({name: pid}, the system manager's), for the
        # flight's process logs and resource telemetry.
        self._processes = processes or (lambda: {})
        self._software_fn = software or software_version
        self._software: dict | None = None
        self.parameters = ParameterRecorder(now)
        self._resources = resource_monitor if resource_monitor is not None else ResourceMonitor(
            self._resource_roots, disk_path=lambda: self.root
        )
        self._runtime_events = runtime_events if runtime_events is not None else RuntimeEventCopier(
            boot_id=lambda: self._boot_id())
        # PX4's GPS time into chrony while the GPS has a 3D fix (gps_time).
        self.gps_time = GpsTimeFeeder(enabled=lambda: (self._profile or "") in GPS_TIME_PROFILES)
        # SIGTERM: the daemon stops (begin_daemon_stop); no cut, no new bag.
        self._stopping = False
        # Bag folders being reindexed (one reindex per folder; others wait for it).
        self._reindex_lock = threading.Lock()
        self._reindexing: dict[Path, threading.Event] = {}
        self._next_events = 0.0
        self._mission_catalogs = mission_catalogs
        # How the processes ran (runtime_record): the daemon's setup drift,
        # /proc for command lines and environments, and the process starts
        # whose snapshot is due once their children have started.
        self._setup_state = setup_state
        self._proc_root = Path(proc_root)
        self._pending_snapshots: list[tuple[float, str, int, str]] = []
        self._pending_lock = threading.Lock()
        # The PX4 mode and failsafe last written to the open flight's timeline.
        self._px4_mode_noted: tuple[int, bool] | None = None
        # The stamp of the last cancelled mission start seen (noted once).
        self._start_cancelled_seen: float | None = None
        self._opened_mono: float | None = None
        self._active_mono: float | None = None
        try:
            self._idle_split_s = float(self._environ.get(IDLE_SPLIT_ENVIRONMENT) or IDLE_SPLIT_S)
        except ValueError:
            self._idle_split_s = IDLE_SPLIT_S
        self._recording_reasons: list[str] = []
        self._recording_held: str | None = None
        self._next_recording_gate = 0.0

        if fallback_logs_dir is None:
            from ..system_spec import resolve_runtime_dir

            fallback_logs_dir = resolve_runtime_dir() / "logs"
        self._fallback_logs_dir = Path(fallback_logs_dir)
        self.router = FlightLogRouter(
            self._fallback_logs_dir,
            max_bytes_per_file=configured_max_bytes(
                "III_SYSTEM_ENTITY_LOG_MAX_BYTES", DEFAULT_ENTITY_LOG_MAX_BYTES
            ),
        )

        self._lock = threading.RLock()
        self._records_lock = threading.Lock()
        self._records: OrderedDict[str, FlightRecord] = OrderedDict()
        self._record: FlightRecord | None = None
        # The daemon request running now and an announced daemon stop: the
        # cause a closing flight names (docs/flight-data.md "Requests").
        self._request_context: dict[str, Any] | None = None
        self.daemon_stop_announcement: dict[str, Any] | None = None
        self._policy = CutPolicy()
        self._profile: str | None = (self._environ.get(PROFILE_ENVIRONMENT) or "").strip().lower() or None
        self._booted_profile: str | None = None

        self._recorder: Any = None
        self._recorder_profile: str | None = None
        self._keeper: Any = None
        self._keeper_profile: str | None = None
        self._downloader: Any = None
        self._rebooter_factory = rebooter_factory
        self._rebooter: Any = None

        self._last_armed: bool | None = None
        # The daemon's holds at III's arming authority (arming_holds.ArmingHolds).
        self._arming_holds = arming_holds
        self.arming_lock = DownloadArmingLock(lambda: self._arming_holds)
        self._reboot_held = False
        self._last_error: str | None = None
        self._error_times: dict[str, float] = {}
        self._storage_used: int | None = None
        # The last retention pass and the recording's hard-floor stop (its detail).
        self._retention: retention.Retention | None = None
        self._recording_blocked: str | None = None
        self._storage_warning_kind: str | None = None
        self._flight_ends: dict[str, datetime | None] = {}
        self._last_closed: FlightRecord | None = None
        self._last_closed_read = False

        # The onboard clock: chrony's verdict and the flights opened while it
        # was not trusted (by this daemon or an earlier one in this boot).
        self._clock_trusted: bool | None = None
        self._clock_detail = ""
        self._untrusted: list[FlightRecord] = []

        self._jobs: "queue.Queue[Callable[[], None]]" = queue.Queue()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._next_recorder_poll = 0.0
        self._next_log_sync = 0.0
        self._next_journal = 0.0
        self._next_retention = 0.0
        self._next_storage = 0.0
        self._next_floor_check = 0.0
        self._next_rosbag_info = 0.0
        self._closed = False

    # -- configuration --------------------------------------------------------------

    def set_setup_state(self, setup_state: Callable[[], Mapping[str, Any]]) -> None:
        """The daemon's setup drift snapshot (``setup_drift.snapshot_of``), for each flight's ``runtime``."""
        self._setup_state = setup_state

    def set_processes(self, processes: Callable[[], Mapping[str, int]]) -> None:
        """The live processes III runs (``{name: pid}``), from the system manager."""
        self._processes = processes

    def _process_roots(self) -> dict[str, int]:
        try:
            return {str(name): int(pid) for name, pid in (self._processes() or {}).items() if pid}
        except Exception:  # silent: a status read never fails; the fallback stands in
            return {}

    def _resource_roots(self) -> dict[str, int]:
        roots = self._process_roots()
        recorder = self._recorder
        pid = (recorder.status() or {}).get("pid") if recorder is not None else None
        if pid:
            roots[layout.ROS2_BAG_LOG_ENTITY] = int(pid)
        return roots

    def software(self) -> dict:
        """The software this daemon's flights record (read at each flight open)."""
        if self._software is None:
            self._software = self._guard("reading the software version", self._software_fn) or {
                "source": "none", "summary": "unknown"}
        return self._software

    @property
    def profile(self) -> str | None:
        return self._profile

    def profile_root(self) -> Path:
        return layout.profile_root(self._profile or "", self.root)

    def _source_text(self) -> str:
        if self._source is None:
            try:
                self._source = self._source_fn() or ""
            except Exception:
                self._source = ""
        return self._source

    # -- errors -----------------------------------------------------------------------

    def _error(self, detail: str) -> None:
        self._last_error = detail
        now = self._monotonic()
        last = self._error_times.get(detail)
        if last is not None and now - last < ERROR_REPEAT_S:
            return
        self._error_times[detail] = now
        LOGGER.warning(detail)
        record = self._record
        if record is not None:
            try:
                record.event("error", at=self._now(), detail=detail)
            except Exception:  # silent: reporting never fails its caller
                pass

    def _guard(self, what: str, function: Callable[..., Any], *args: Any, **kwargs: Any) -> Any:
        try:
            return function(*args, **kwargs)
        except Exception as exc:
            self._error(f"{what} failed: {type(exc).__name__}: {exc}")
            return None

    # -- records ------------------------------------------------------------------------

    def _cache(self, record: FlightRecord) -> FlightRecord:
        with self._records_lock:
            self._records[record.id] = record
            self._records.move_to_end(record.id)
            while len(self._records) > RECORD_CACHE_SIZE:
                oldest = next(iter(self._records))
                if self._record is not None and oldest == self._record.id:
                    self._records.move_to_end(oldest)
                    continue
                del self._records[oldest]
        return record

    def _record_by_id(self, flight_id: str | None) -> FlightRecord | None:
        if not flight_id:
            return None
        record = self._record
        if record is not None and record.id == flight_id:
            return record
        with self._records_lock:
            cached = self._records.get(flight_id)
        if cached is not None:
            return cached
        path = layout.find_flight(self.profile_root(), flight_id)
        if path is None:
            return None
        return self._cache(FlightRecord.attach(path))

    def _record_by_path(self, path: Path) -> FlightRecord | None:
        path = Path(path)
        record = self._record
        if record is not None and record.path == path:
            return record
        with self._records_lock:
            for cached in self._records.values():
                if cached.path == path:
                    return cached
        if not (path / layout.FLIGHT_FILE).exists():
            return None
        return self._cache(FlightRecord.attach(path))

    def _write_recorder_events(self, events: Iterable[RecorderEvent]) -> None:
        for event in events or ():
            record = self._record_by_path(event.bag_dir.parent)
            if record is None:
                continue
            self._guard(f"writing {event.name} into {record.id}", record.event, event.name, at=self._now(), **event.fields)
            if event.name == "recording_stopped" and event.fields.get("files"):
                # The flight's bag segment(s) of the boot's recording, and its own metadata.yaml.
                self._guard("noting the bag segment", self._note_segment, record, event.bag_dir.name, event.fields)
                if not self._closed:
                    self._spawn(self._reindex_job, event.bag_dir)
            if event.name == "recording_stopped":
                # The bag is finalized: its final size, its types' definitions.
                self._guard("noting the rosbag", self._note_rosbag, record)
                self._jobs.put(lambda record=record: self._write_definitions(record))
                if event.fields.get("error"):
                    self._last_error = str(event.fields["error"])

    def event(self, name: str, **fields: Any) -> None:
        """A timeline event in the open flight (node starts and stops, ...)."""
        record = self._record
        if record is None:
            return
        self._guard(f"writing {name}", record.event, name, at=self._now(), **fields)
        if name in ("process_started", "node_started") and fields.get("node"):
            # Its command line and environment, once its launch has started
            # its children (docs/flight-data.md "Runtime"). A service start
            # names no pid: it is looked up among III's processes then.
            reason = "process started" if name == "process_started" else str(fields.get("reason") or "restarted")
            with self._pending_lock:
                self._pending_snapshots.append((self._monotonic() + PROCESS_SNAPSHOT_DELAY_S, str(fields["node"]),
                                                int(fields.get("pid") or 0), reason))

    def request_event(self, name: str, *, at: datetime | None = None, **fields: Any) -> str | None:
        """A request's event (``system_request``, ``system_request_result``) in the open
        flight: the flight's id, or None when no flight is open (docs/flight-data.md "Requests")."""
        record = self._record
        if record is None:
            return None
        self._guard(f"writing {name}", record.event, name, at=at or self._now(), **fields)
        return record.id

    def set_request_context(self, context: Mapping[str, Any] | None) -> None:
        """The daemon request running now (None: none): a flight it closes names it."""
        self._request_context = dict(context) if context else None

    def _closing_fields(self, reason: str) -> dict[str, Any]:
        """``flight_closed``'s cause: the running request (a shutdown), else an announced daemon stop."""
        context = getattr(self, "_request_context", None)
        if context:
            return {"operation_id": context.get("operation_id"), "requested_by": context.get("requested_by")}
        announced = getattr(self, "daemon_stop_announcement", None)
        # systemd stops the daemon right after the announcement (system_daemon).
        if (reason == "daemon_stop" and announced
                and time.monotonic() - float(announced.get("mono") or 0.0)
                <= float(announced.get("window_s") or DAEMON_STOP_ANNOUNCEMENT_S)):
            return {"operation_id": announced.get("operation_id"), "requested_by": announced.get("requested_by")}
        return {}

    # -- logs ---------------------------------------------------------------------------

    def write_log(self, entity_id: str, text: str | bytes) -> None:
        try:
            self.router.write(entity_id, text)
        except Exception:  # silent: reporting never fails its caller
            pass

    def log_dir(self, entity_id: str) -> str:
        # Through the profile's ``current`` link while a flight is open, so a
        # follower (``tail -F``) moves to the next flight at each cut.
        if self._record is not None:
            return str(self.profile_root() / CURRENT_LINK / layout.LOGS_DIRECTORY / entity_id)
        return str(self.router.log_path(entity_id).parent)

    def _point_current(self, record: FlightRecord | None) -> None:
        """Point ``<profile>/current`` at the open flight (or remove it)."""
        link = self.profile_root() / CURRENT_LINK
        if record is None:
            link.unlink(missing_ok=True)
            return
        staging = self.profile_root() / f".{CURRENT_LINK}.tmp"
        staging.unlink(missing_ok=True)
        os.symlink(os.path.relpath(record.path, self.profile_root()), staging)
        os.replace(staging, link)

    def logs_dir(self) -> str:
        return str(self.router.logs_dir)

    # -- what every flight records -----------------------------------------------------

    def _flight_opened(self, record: FlightRecord, reason: str) -> None:
        """A flight opened: name its processes, start its parameters and resources,
        and note the software (docs/flight-data.md "What a flight records")."""
        self._opened_mono = self._active_mono = self._monotonic()
        roots = self._process_roots()
        stamp = layout.iso8601(self._now())
        for name, pid in sorted(roots.items()):
            # Every process gets its log in every flight, also one that prints
            # nothing during it (its earlier output is in the previous flight).
            self.write_log(
                name,
                f"[flight_data] flight {record.id} opened ({reason}) at {stamp}: {name} running, pid {pid}"
                + (f"; its earlier output is in flight {record.data.get('previous')}\n"
                   if reason != "iii_boot" and record.data.get("previous") else "\n"),
            )
        self._guard("writing processes_running", record.event, "processes_running", at=self._now(),
                    reason=reason, processes=[{"name": name, "pid": pid} for name, pid in sorted(roots.items())])
        self._guard("recording the parameters", self.parameters.attach, record)
        self._guard("switching the resource telemetry", self._resources.switch, record.path)
        self._px4_mode_noted = None
        self._jobs.put(lambda record=record: self._note_software(record))
        self._jobs.put(lambda record=record, roots=dict(roots), reason=reason: self._note_runtime(record, roots, reason))

    def _flight_closed(self) -> None:
        self._guard("closing the parameters", self.parameters.attach, None)
        self._guard("switching the resource telemetry", self._resources.switch, None)

    def _note_software(self, record: FlightRecord) -> None:
        """flight.yaml ``software`` (and ``source``, its summary), read anew for each flight.

        Read first, then swapped in: status readers keep the previous one
        meanwhile and never read it themselves (a git workspace's read takes
        seconds; ``runtime_status`` timed out behind it during a boot).
        """
        software = self._guard("reading the software version", self._software_fn) or {
            "source": "none", "summary": "unknown"}
        self._software = software
        self._guard("noting the software", record.update, source=software.get("summary") or "", software=software)

    def _note_runtime(self, record: FlightRecord, roots: Mapping[str, int], reason: str) -> None:
        """flight.yaml ``runtime`` and ``boot_id``, and a ``processes.jsonl`` line per process
        (docs/flight-data.md "Runtime"): how every process of the flight was started."""
        setup = self._guard("reading the setup drift", self._setup_state) if self._setup_state is not None else None
        runtime = self._guard("reading the daemon's runtime", runtime_record.daemon_runtime, dict(self._environ),
                              setup_drift=setup if isinstance(setup, Mapping) else None)
        fields: dict[str, Any] = {}
        if runtime:
            fields["runtime"] = runtime
        boot_id = self._guard("reading the boot id", self._boot_id)
        if boot_id:
            fields["boot_id"] = boot_id
        if fields:
            self._guard("noting the runtime", record.update, **fields)
        children = self._guard("scanning the processes", runtime_record.parent_map, self._proc_root) or {}
        for name, pid in sorted(roots.items()):
            self._write_process_snapshot(record, name, pid, f"flight opened ({reason})", children)

    def _write_process_snapshot(self, record: FlightRecord, name: str, pid: int, reason: str,
                                children: Mapping[int, list[int]] | None = None) -> None:
        snapshot = self._guard(f"reading process {name}", runtime_record.process_snapshot, name, int(pid),
                               reason=reason, proc_root=self._proc_root, children=children, now=self._now())
        if not snapshot:
            return
        line = json.dumps(snapshot, separators=(", ", ": ")) + "\n"

        def append() -> None:
            if not record.path.is_dir():
                return  # renamed or deleted meanwhile: never recreate it
            with (record.path / runtime_record.PROCESSES_FILE).open("a", encoding="utf-8") as stream:
                stream.write(line)
                stream.flush()
                os.fsync(stream.fileno())

        self._guard(f"writing the process snapshot of {name}", append)

    def _snapshot_due(self) -> None:
        """The process starts whose snapshot is due (their launch has started its children)."""
        now = self._monotonic()
        with self._pending_lock:
            due = [entry for entry in self._pending_snapshots if entry[0] <= now]
            self._pending_snapshots = [entry for entry in self._pending_snapshots if entry[0] > now]
        record = self._record
        if not due or record is None:
            return
        roots = self._process_roots() if any(not entry[2] for entry in due) else {}
        snapped: set[tuple[str, int]] = set()
        for _, name, pid, reason in due:
            pid = pid or roots.get(name, 0)
            if not pid or (name, pid) in snapped:
                continue  # a node of a process already read, or one that is not a process of its own
            snapped.add((name, pid))
            self._jobs.put(lambda record=record, name=name, pid=pid, reason=reason:
                           self._write_process_snapshot(record, name, pid, reason))

    def _write_definitions(self, record: FlightRecord) -> None:
        result = self._guard(f"writing the message definitions of {record.id}", bag_definitions.write_definitions,
                             record.path)
        if result and result.get("missing"):
            self._error(f"flight {record.id}: no message definition for " + "; ".join(result["missing"][:3]))

    def _note_mission(self, record: FlightRecord, mission_id: str, content: Mapping[str, Any]) -> None:
        """Copy the mission's specification and behaviour trees into the flight (once)."""
        run = mission_content.MissionRun(
            catalog_id=mission_id,
            entry_hash=str(content.get("entry_hash") or ""),
            catalog_hash=str(content.get("catalog_hash") or ""),
            specification_asset_id=str(content.get("specification_asset_id") or ""),
            behavior_tree_asset_ids=tuple(content.get("behavior_tree_asset_ids") or ()),
        )
        catalogs = self._mission_catalogs() if self._mission_catalogs is not None else None
        try:
            folder, files = mission_content.copy_mission(record.path, run, catalogs,
                                                         copied_at=layout.iso8601(self._now()))
        except Exception as exc:
            self._error(f"copying mission {mission_id} into flight {record.id} failed: {exc}")
            return
        if files:
            self._guard("writing mission_content_recorded", record.event, "mission_content_recorded",
                        at=self._now(), mission_id=mission_id, entry_hash=run.entry_hash,
                        folder=str(folder.relative_to(record.path)), files=files)

    def open_flight(self) -> tuple[str, str] | None:
        """(id, logs dir) of the open flight, or None."""
        record = self._record
        if record is None:
            return None
        return record.id, str(record.logs_dir)

    # -- lifecycle ----------------------------------------------------------------------

    def start(self) -> None:
        """Daemon start: PX4 link, ROS inputs, recovery, maybe a daemon_start flight."""
        if self._link is None:
            self._link = self._guard("starting the PX4 link", self._make_link)
        if self._link is not None:
            self._guard("starting the PX4 link", self._link.start)
        if self._ros_inputs is None:
            self._ros_inputs = self._guard("creating the ROS inputs", self._make_ros_inputs)
        if self._ros_inputs is not None:
            self._guard("starting the ROS inputs", self._ros_inputs.start)
        self._guard("recovering the flight data tree", self._recover)
        if self._profile:
            self._guard("starting the PX4 log download and clock", self._ensure_px4)
        if self._threads_enabled:
            self._guard("starting the resource monitor", self._resources.start)
            for name, target in (("flight-data-tick", self._tick_loop), ("flight-data-housekeeping", self._housekeeping_loop)):
                thread = threading.Thread(target=target, name=name, daemon=True)
                thread.start()
                self._threads.append(thread)

    def _make_link(self) -> Any:
        if self._link_factory is not None:
            return self._link_factory()
        from .px4_link import Px4Link

        return Px4Link()

    def _make_ros_inputs(self) -> Any:
        from .ros_inputs import RosInputs

        return RosInputs(
            on_active_set=self.parameters.on_active_set,
            on_parameter_update=self.parameters.on_update,
            on_gps=self.gps_time.on_gps,
        )

    def stop_inputs(self) -> None:
        """Stop the ROS inputs (before the daemon shuts rclpy down)."""
        inputs = self._ros_inputs
        if inputs is not None:
            self._guard("stopping the ROS inputs", inputs.stop)

    def begin_daemon_stop(self, signal_name: str = "SIGTERM", announced: Mapping[str, Any] | None = None) -> None:
        """SIGTERM: the daemon stops. No cut, no new bag, no recorder restart from now on;
        the open flight notes it (``daemon_stopping``) and ``close`` ends it."""
        self._stopping = True
        self._stop.set()
        recorder = self._recorder
        if recorder is not None and hasattr(recorder, "hold"):
            self._guard("holding the recording", recorder.hold)
        fields: dict[str, Any] = {"signal": signal_name}
        if announced:
            fields.update({key: announced.get(key) for key in ("operation", "operation_id", "requested_by")
                           if announced.get(key)})
        self.event("daemon_stopping", **fields)

    def close(self, reason: str = "daemon_stop") -> None:
        """Daemon stop: close the open flight and stop every thread."""
        if self._closed:
            return
        self._closed = True
        self._stopping = True
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=5.0)
        self._threads = []
        with self._lock:
            closing = self._record
            self._close_flight(reason)
        if closing is not None:
            # Its bag's metadata now, within the stop timeout; else the next start.
            self._reindex_now(closing, STOP_REINDEX_S)
        self.stop_inputs()
        for component, what in ((self._downloader, "PX4 log downloads"), (self._keeper, "PX4 clock")):
            if component is not None:
                self._guard(f"stopping the {what}", component.stop)
        if self._link is not None:
            self._guard("stopping the PX4 link", self._link.stop)
        self._guard("stopping the resource monitor", self._resources.stop)
        self._guard("closing the node logs", self.router.close)

    def _reindex_now(self, record: FlightRecord, timeout_s: float) -> None:
        """Reindex the flight's bags without metadata, waiting at most ``timeout_s``."""
        bags = self._guard("finding the bags to reindex", bags_needing_reindex, record.path) or []
        if not bags:
            return
        worker = threading.Thread(target=lambda: [self._reindex_job(bag) for bag in bags], daemon=True)
        worker.start()
        worker.join(timeout_s)
        if worker.is_alive():
            LOGGER.info(f"flight {record.id}: its bag metadata is still being written; the next daemon start "
                        "completes it if this one stops first")

    def _recover_live(self, profile_root: Path) -> None:
        """What the previous boot's (or crashed daemon's) recording left: into its flight, repaired."""
        def newest_cut_off() -> Path | None:
            flights = layout.list_flights(profile_root)
            return flights[-1].path if flights else None

        for item in recover_live_recordings(profile_root, fallback=newest_cut_off) or []:
            record = self._record_by_path(item["flight_dir"])
            if record is None:
                continue
            at = self._guard("reading the last event", last_timeline_time, record.path) or self._now()
            self._guard("noting the recovered recording", record.event, "recording_recovered", at=at,
                        bag=Path(item["bag_dir"]).name, recording=item["recording"], files=item["files"])
            for repaired in item["repaired"]:
                self._guard("noting the repaired bag file", record.event, "rosbag_repaired", at=at,
                            bag=Path(item["bag_dir"]).name, **repaired)
            if item["repaired"]:
                self._guard("marking the repair", record.update, cut_off_repaired=True)

    def _repair_footerless(self, flight_dir: Path) -> None:
        """A bag without metadata whose last MCAP file has no footer (power loss): repaired first."""
        for bag in bags_needing_reindex(flight_dir):
            for entry in storage_files_in_order(bag):
                result = repair_mcap(entry) if entry.suffix == ".mcap" else None
                if result is None:
                    continue
                record = self._record_by_path(flight_dir)
                if record is not None:
                    at = last_timeline_time(record.path) or self._now()
                    self._guard("noting the repaired bag file", record.event, "rosbag_repaired", at=at,
                                bag=bag.name, file=entry.name, **result)
                    self._guard("marking the repair", record.update, cut_off_repaired=True)

    def _recover(self) -> None:
        """Close flights left open (crash, power loss), move a recording's live
        files into their flight, repair footerless bag files and reindex bags
        without metadata (left open, or the metadata lost to a power loss right
        after a cut), copy the rest of the previous boot's Runtime API events
        into its cut-off flight, and reopen a flight when the previous daemon
        had the system booted."""
        now = self._now()
        booted_before: str | None = None
        previous_id: str | None = None
        if self._profile:
            flights = layout.list_flights(self.profile_root())
            if flights:
                last = flights[-1]
                previous_id = last.id
                if last.open or last.cut_off or last.end_reason == "daemon_stop":
                    booted_before = last.id
        try:
            profiles = [entry for entry in self.root.iterdir() if entry.is_dir() and not entry.name.startswith(".")]
        except OSError:
            profiles = []
        for profile_root in profiles:
            # Closed at its last recorded event (never this boot's stale clock).
            closed_now = set(close_stale_open_flights(profile_root, now, at_last_event=True))
            self._guard(f"recovering the live recording of {profile_root.name}", self._recover_live, profile_root)
            for span in layout.list_flights(profile_root):
                if span.id in closed_now:
                    record = self._record_by_path(span.path)
                    copy_rest = getattr(self._runtime_events, "copy_rest_of_boot", None)
                    if record is not None and copy_rest is not None:
                        # The rest of that boot's operator commands (docs/flight-data.md "Operator commands").
                        self._guard(f"copying the rest of the Runtime API's events into {span.id}",
                                    copy_rest, record, record.data.get("boot_id"))
                self._guard(f"repairing the bags of {span.id}", self._repair_footerless, span.path)
                self._guard(f"summarizing the bags of {span.id}", self._resummarize, span.path)
                reindex = bags_needing_reindex(span.path)
                for bag in reindex:
                    self._spawn(self._reindex_job, bag)
                if span.id in closed_now and not reindex:
                    # Cut off (power loss): its bag is finalized now.
                    self._jobs.put(lambda path=span.path: self._definitions_job(path))
                if span.id in closed_now:
                    # Cut off: the journal its last copy did not reach (the
                    # seconds before a power loss, a crashed daemon's traceback).
                    self._jobs.put(lambda path=span.path: self._journal_tail_job(path))
        if self._profile:
            self._adopt_unsynchronized()
        if booted_before is not None:
            with self._lock:
                self._open_flight("daemon_start", previous_id=previous_id)

    def _journal_tail_job(self, path: Path) -> None:
        copy_tail = getattr(self._journal, "copy_tail", None)
        if copy_tail is None:
            return
        data = self._guard(f"reading {Path(path).name}", layout.read_flight_yaml, Path(path)) or {}
        started = layout.parse_iso8601(data.get("started_at"))
        boot_id = data.get("boot_id") or (data.get(CLOCK_REFERENCE) or {}).get("boot_id")
        copied = self._guard(f"copying the journal tail of {Path(path).name}", copy_tail,
                             Path(path) / layout.LOGS_DIRECTORY, started or self._now(), boot_id)
        if copied:
            LOGGER.info(f"flight {Path(path).name}: the journal after its last copy (boot {boot_id or 'of its cursor'}) "
                        f"copied for {copied} unit(s)")

    def _reindex_job(self, bag: Path) -> None:
        bag = Path(bag)
        with self._reindex_lock:
            running = self._reindexing.get(bag)
            owner = running is None
            if owner:
                running = self._reindexing[bag] = threading.Event()
        if not owner:
            running.wait()  # the same folder's reindex in progress: its result stands
            return
        try:
            if bag not in bags_needing_reindex(bag.parent):
                return
            if not self._guard(f"reindexing {bag}", self._reindex, bag):
                self._error(f"bag {bag} has no usable metadata.yaml and could not be reindexed")
                return
            self._guard(f"summarizing the bags of {bag.parent.name}", self._resummarize, bag.parent)
            self._jobs.put(lambda path=bag.parent: self._definitions_job(path))
        finally:
            with self._reindex_lock:
                self._reindexing.pop(bag, None)
            running.set()

    def _definitions_job(self, path: Path) -> None:
        record = self._record_by_path(path)
        if record is not None:
            self._write_definitions(record)

    def _resummarize(self, path: Path) -> None:
        """A closed flight's rosbag summary from its bag folders on disk.

        Older daemons noted only ``rosbag`` (``directory``), measured while
        the bag was still being written (the size at the cut, before ros2
        bag's last flush).
        """
        if self._record is not None and self._record.path == Path(path):
            return
        directories = [bag.name for bag in bag_directories(path)]
        size = bags_size(path)

        def summarized(rosbag: dict) -> bool:
            return ("directory" not in rosbag and rosbag.get("directories") == directories
                    and rosbag.get("size_bytes") == size)

        # Every daemon start checks every flight: read only the head of a
        # record that needs nothing (most of them).
        if summarized(dict(layout.read_flight_head(path).get("rosbag") or {})):
            return
        record = self._record_by_path(path)
        if record is None or record is self._record:
            return
        rosbag = dict(record.data.get("rosbag") or {})
        if summarized(rosbag):
            return
        record.set_rosbag(directories=directories, size_bytes=size)

    def on_boot(self, profile: str) -> None:
        """III boot: open a flight unless one is open for this profile."""
        profile = (profile or "").strip().lower()
        with self._lock:
            self._booted_profile = profile
            if self._record is not None and self._profile == profile:
                return
            if self._record is not None:
                self._error(
                    f"booting profile {profile} while flight {self._record.id} of profile "
                    f"{self._profile} is open; closing it"
                )
                self._close_flight("shutdown")
            self._profile = profile
            previous = layout.list_flights(self.profile_root()) if self.profile_root().exists() else []
            self._open_flight("iii_boot", previous_id=previous[-1].id if previous else None)
        self._guard("starting the PX4 log download and clock", self._ensure_px4)

    def on_shutdown(self) -> None:
        """III shutdown: close the open flight."""
        with self._lock:
            self._booted_profile = None
            self._close_flight("shutdown")

    # -- flights ------------------------------------------------------------------------

    def _open_flight(self, reason: str, *, previous_id: str | None) -> FlightRecord | None:
        profile = self._profile
        if not profile:
            self._error("no runtime profile: no flight opened")
            return None
        now = self._now()
        try:
            record = FlightRecord.open(
                self.profile_root(),
                profile=profile,
                reason=reason,
                previous_id=previous_id,
                source=self._source_text(),
                host=self._host,
                now=now,
            )
        except Exception as exc:
            self._error(f"cannot open a flight in {self.profile_root()}: {exc}")
            return None
        self._cache(record)
        if previous_id:
            previous = self._guard("reading the previous flight", self._record_by_id, previous_id)
            if previous is not None:
                self._guard(f"linking {previous_id} to {record.id}", previous.set_next, record.id)
        self._record = record
        self._policy = CutPolicy()
        self._note_clock(record)
        self._guard("switching the node logs", self.router.switch, record.logs_dir)
        self._guard("pointing current at the flight", self._point_current, record)
        self._start_recording(record)
        self._flight_opened(record, reason)
        self._next_journal = 0.0
        self._jobs.put(self._retention_job)
        LOGGER.info(f"flight {record.id} opened ({reason}): {record.path}")
        return record

    def _ensure_recorder(self) -> Any:
        profile = self._profile or ""
        if self._recorder is not None and self._recorder_profile == profile:
            return self._recorder
        manifest, error = self._manifest_loader(profile)
        if error:
            self._error(error)
        self._recorder = self._recorder_factory(manifest)
        self._recorder_profile = profile
        if hasattr(self._recorder, "reindex_on_finish"):
            self._recorder.reindex_on_finish = False  # the flight's reindex job does it (_reindex_job)
        inputs = self._ros_inputs
        if hasattr(self._recorder, "set_split_call") and inputs is not None and hasattr(inputs, "call_split"):
            # A cut splits the boot's recording through its split service.
            self._recorder.set_split_call(inputs.call_split)
        required = dict(getattr(manifest, "required_topics", ()) or ())
        inputs = self._ros_inputs
        if required and inputs is not None and hasattr(inputs, "watch_topics"):
            self._guard("watching the required topics", inputs.watch_topics, required)
        return self._recorder

    def _output_log(self, record: FlightRecord) -> Path:
        return record.logs_dir / layout.ROS2_BAG_LOG_ENTITY / layout.OUTPUT_LOG

    def _start_recording(self, record: FlightRecord) -> None:
        try:
            recorder = self._ensure_recorder()
            record.set_rosbag(directories=[], size_bytes=0, topic_count=0, manifest=self._profile)
            if self._below_floor():
                self._error(f"not recording flight {record.id}: {self._recording_blocked}")
                return
            self._write_recorder_events(recorder.start(record.rosbag_dir, self._output_log(record)))
        except Exception as exc:
            self._error(f"cannot start recording flight {record.id}: {exc}")

    def _note_segment(self, record: FlightRecord, bag: str, fields: Mapping[str, Any]) -> None:
        """flight.yaml ``rosbag.segments``: which files of which recording this flight holds."""
        segments = list((record.data.get("rosbag") or {}).get("segments") or [])
        segment = {"bag": bag, "recording": fields.get("recording"), "files": list(fields.get("files") or [])}
        if fields.get("split"):
            segment["split"] = True
        segments.append(segment)
        record.set_rosbag(segments=segments)

    def _note_rosbag(self, record: FlightRecord) -> None:
        """Every bag folder of the flight (a recorder restart adds ``rosbag_2``, ...)."""
        info: dict[str, Any] = {
            "directories": [bag.name for bag in bag_directories(record.path)],
            "size_bytes": bags_size(record.path),
        }
        recorder = self._recorder
        status = recorder.status() if recorder is not None else {}
        if status.get("bag_dir") and Path(status["bag_dir"]).parent == record.path:
            noted = int((record.data.get("rosbag") or {}).get("topic_count") or 0)
            info["topic_count"] = max(noted, int(status.get("topic_count") or 0))
        record.set_rosbag(**info)

    def _close_flight(self, reason: str) -> None:
        record = self._record
        if record is None:
            return
        self._guard("noting the rosbag", self._note_rosbag, record)
        if self._recorder is not None:
            # The bag is finalized inside the flight it belongs to.
            events = self._guard("stopping the recording", self._recorder.stop)
            self._write_recorder_events(events or ())
        now = self._now()
        self._guard("closing the flight", record.close, reason, now, **self._closing_fields(reason))
        self._guard("copying the journal", self._journal.copy_into, record.logs_dir, record.started_at or now)
        self._guard("copying the Runtime API's events", self._runtime_events.copy_into, record)
        self._record = None
        self._flight_closed()
        self._last_closed = record
        self._guard("switching the node logs", self.router.switch, self._fallback_logs_dir)
        self._guard("removing the current link", self._point_current, None)
        LOGGER.info(f"flight {record.id} closed ({reason})")

    def _cut(self, now: datetime, fields: dict, *, reason: str = "cut", closing: Mapping[str, Any] | None = None) -> None:
        old = self._record
        if old is None or self._stopping:
            return
        self._guard("noting the rosbag", self._note_rosbag, old)
        self._guard("closing the flight", old.close, reason, now, **dict(closing or {}))
        self._last_closed = old
        self._jobs.put(lambda: self._journal.copy_into(old.logs_dir, old.started_at or now))
        self._guard("copying the Runtime API's events", self._runtime_events.copy_into, old)
        try:
            new = FlightRecord.open(
                self.profile_root(),
                profile=self._profile or "",
                reason=reason,
                previous_id=old.id,
                source=self._source_text(),
                host=self._host,
                now=now,
            )
        except Exception as exc:
            self._error(f"cannot open the flight after {old.id}: {exc}")
            new = None
        if new is not None:
            self._cache(new)
            self._guard(f"linking {old.id} to {new.id}", old.set_next, new.id)
            self._record = new
            self._note_clock(new)
            try:
                recorder = self._ensure_recorder()
                new.set_rosbag(directories=[], size_bytes=0, topic_count=0, manifest=self._profile)
                if self._below_floor():
                    self._write_recorder_events(recorder.stop())
                    self._error(f"not recording flight {new.id}: {self._recording_blocked}")
                else:
                    # One recorder per boot: its split service closes the bag file into the old flight.
                    self._write_recorder_events(recorder.split(new.rosbag_dir, self._output_log(new)))
            except Exception as exc:
                self._error(f"cannot split the recording into flight {new.id}: {exc}")
            self._guard("switching the node logs", self.router.switch, new.logs_dir)
            self._guard("pointing current at the flight", self._point_current, new)
            self._flight_opened(new, reason)
            self._next_journal = self._monotonic() + COPY_PERIOD_S
            self._jobs.put(self._retention_job)
        else:
            self._record = None
            self._flight_closed()
            if self._recorder is not None:
                self._write_recorder_events(self._guard("stopping the recording", self._recorder.stop) or ())
            self._guard("switching the node logs", self.router.switch, self._fallback_logs_dir)
            self._guard("removing the current link", self._point_current, None)
        LOGGER.info(f"cut ({fields.get('reason', 'disarmed')}): flight {old.id} closed"
                    + (f", flight {new.id} opened" if new is not None else ""))
        downloader = self._downloader
        if downloader is not None:
            # Only a listing: the flight notes its PX4 log(s) as on PX4.
            self._guard("listing PX4's logs", downloader.request_listing, f"flight {old.id} ended")

    def request_cut(self, *, note: str | None = None, requested_by: Any = None,
                    operation_id: str | None = None) -> dict:
        """An operator's cut (``iii flight-data cut``, the GUI's "Cut flight", docs/flight-data.md "Flights").

        Closes the open flight cleanly (the bag split and its metadata written,
        PX4's logs listed, the journal and the Runtime API's events copied)
        and opens the next, as before switching the aircraft off or swapping
        its battery. Refused while PX4 reports the aircraft armed or in the
        air, or a mission or custom operation is active.
        """
        if self._stopping or self._closed:
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "the system daemon is stopping"}
        telemetry = self._guard("reading the PX4 link", self._telemetry)
        connected = bool(getattr(telemetry, "connected", False))
        armed = getattr(telemetry, "armed", None) if connected else None
        in_air = getattr(telemetry, "in_air", None) if connected else None
        if armed is True:
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "the aircraft is armed: disarm first"}
        if in_air is True:
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "PX4 reports the aircraft in the air"}
        inputs = self._ros_inputs
        snapshot = self._guard("reading the ROS inputs", inputs.snapshot) if inputs is not None else None
        if getattr(snapshot, "mission_active", False):
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED",
                    "error": f"mission {getattr(snapshot, 'mission_id', '') or ''} is active".replace("  ", " ")}
        if getattr(snapshot, "custom_operation_active", False):
            return {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "a custom operation is active"}
        now = self._now()
        with self._lock:
            old = self._record
            if old is None:
                return {"ok": False, "code": "FLIGHT_CUT_NO_FLIGHT", "error": "no flight is open (III is not booted)"}
            closing = {"requested_by": requested_by, "operation_id": operation_id,
                       "note": (str(note).strip()[:500] or None) if note else None}
            self._cut(now, {"reason": "operator"}, reason=OPERATOR_CUT, closing=closing)
            new = self._record
        # The closed flight complete before the answer: a pull right after finds it finished.
        self._reindex_now(old, OPERATOR_CUT_REINDEX_S)
        self._guard("copying the journal", self._journal.copy_into, old.logs_dir, old.started_at or now)
        self._guard("noting the rosbag", self._note_rosbag, old)
        reply: dict[str, Any] = {"ok": True, "closed": old.id, "opened": new.id if new is not None else None,
                                 "bags_needing_reindex": [bag.name for bag in bags_needing_reindex(old.path)]}
        if not connected:
            reply["note"] = "PX4's link is down: its arming state is unknown"
        LOGGER.info(f"operator cut{(' (' + str(note).strip() + ')') if note else ''}: flight {old.id} closed"
                    + (f", flight {new.id} opened" if new is not None else ""))
        return reply

    # -- PX4 -------------------------------------------------------------------------------

    def _ensure_px4(self) -> None:
        link = self._link
        if link is None or not self._profile:
            return
        if self._downloader is None:
            options = dict(
                profile_root=self.profile_root,
                flights=self._flights,
                on_event=self._on_px4_log_event,
                gate=self._gate,
                vehicle_refusal=self.vehicle_refusal,
                arming_lock=self.arming_lock,
            )
            if self._downloader_factory is not None:
                downloader = self._downloader_factory(link, **options)
            else:
                from .px4_logs import Px4LogDownloader

                downloader = Px4LogDownloader(link, **options)
            self._downloader = downloader
            downloader.start()
        if self._keeper is None or self._keeper_profile != self._profile:
            if self._keeper is not None:
                self._guard("stopping the PX4 clock", self._keeper.stop)
            if self._clock_keeper_factory is not None:
                keeper = self._clock_keeper_factory(link, self._profile, on_event=self._on_clock_event)
            else:
                from .px4_clock import Px4ClockKeeper

                keeper = Px4ClockKeeper(link, self._profile, on_event=self._on_clock_event)
            self._keeper = keeper
            self._keeper_profile = self._profile
            keeper.start()

    def _gate(self) -> bool | str:
        """PX4's logs may be listed and downloaded (called on the downloader's thread)."""
        link = self._link
        if link is None:
            return False
        if self._clock_trusted is None:
            self._guard("reading the onboard clock", self._read_clock)
        if self._clock_trusted is not True or self._untrusted:
            # Flights and PX4 logs are matched by time: wait for a true clock.
            return f"{CLOCK_UNTRUSTED_DETAIL} ({self._clock_detail})" if self._clock_detail else CLOCK_UNTRUSTED_DETAIL
        telemetry = link.telemetry()
        return bool(telemetry.connected and telemetry.armed is False)

    def vehicle_refusal(self) -> str | None:
        """Why no PX4 log may be downloaded now: the aircraft must be disarmed and landed."""
        link = self._link
        if link is None:
            return "the system daemon has no PX4 link"
        telemetry = link.telemetry()
        if not telemetry.connected:
            return "the PX4 link is not connected"
        if telemetry.armed is not False:
            return "the aircraft is armed" if telemetry.armed else "the aircraft's arming state is unknown"
        landed = str(getattr(telemetry, "landed_state", "") or "UNKNOWN").upper()
        if telemetry.in_air is not False or landed not in ("ON_GROUND", "UNKNOWN"):
            return f"the aircraft is not landed ({landed.lower().replace('_', ' ')})"
        return None

    def request_px4_download(
        self,
        flights: Sequence[str] | None = None,
        *,
        all_flights: bool = False,
        px4_logs: Sequence[Any] | None = None,
        list_logs: bool = False,
    ) -> dict:
        """Download the PX4 logs still on PX4 of ``flights`` (or of every flight) and those ``px4_logs`` names.

        The daemon's ``flight_data_px4_download`` command. ``px4_logs``:
        selectors (``px4_logs.parse_selectors``) naming PX4 logs, also logs
        of no flight. ``list_logs``: only list PX4's logs (``request['listed']``).
        The reply comes at once; ``status()['px4_log']['request']`` follows it.

        A flight this daemon cannot serve (one of another profile, no such
        flight, the open flight) is skipped with its reason in the reply's
        ``skipped`` (``[{"flight_id", "reason", "detail", ("profile")}]``) and
        the rest is downloaded. Only request-level reasons refuse the whole
        request: the gate (link, disarmed and landed, clock), the arming lock
        and a named PX4 log that matches none.
        """
        downloader = self._downloader
        if downloader is None:
            return {"ok": False, "code": PX4_LOG_DOWNLOAD_REFUSED,
                    "error": "PX4 log downloads are not running (no runtime profile or no PX4 link)"}
        if list_logs:
            return downloader.request_download([], list_logs=True)
        from .px4_logs import PX4_LOG_SELECTION_FAILED, parse_selectors

        try:
            selectors = parse_selectors(px4_logs)
        except ValueError as exc:
            return {"ok": False, "code": PX4_LOG_SELECTION_FAILED, "error": str(exc)}
        known = {span.id: span for span in layout.list_flights(self.profile_root())}
        open_id = self._record.id if self._record is not None else None
        skipped: list[dict] = []
        if all_flights:
            wanted = [span.id for span in known.values()]
        else:
            wanted = []
            for flight_id in dict.fromkeys(flights or []):
                if flight_id in known:
                    wanted.append(flight_id)
                else:
                    skipped.append(self._unservable_flight(flight_id))
        if open_id in wanted and not all_flights:
            skipped.append({"flight_id": open_id, "reason": "open",
                            "detail": "it is the open flight; its PX4 log is pulled once it has closed"})
        from .px4_logs import flight_px4_logs, waiting_logs

        last_listed = self._last_listed_at(downloader)

        def wants(span: Any) -> bool:
            if waiting_logs(span.path):
                return True
            # Cut moments ago: the disarm closed a PX4 log the listing has not
            # noted yet; the download lists PX4 first and takes it. A flight
            # that ended before the last listing has no log to wait for.
            if span.end_reason != "cut" or flight_px4_logs(span.path):
                return False
            return last_listed is None or span.ended_at is None or span.ended_at >= last_listed

        chosen = [flight_id for flight_id in wanted if flight_id != open_id and wants(known[flight_id])]
        if selectors:
            reply = downloader.request_download(chosen, px4_logs=selectors)
        elif not chosen:
            reply = {"ok": True, "request": None, "detail": (
                "no PX4 log of these flights is still on PX4" if not skipped else
                "no PX4 log of the flights this host can serve is still on PX4")}
        else:
            reply = downloader.request_download(chosen)
        if skipped and isinstance(reply, dict):
            reply = {**reply, "skipped": skipped}
            if reply.get("ok"):
                LOGGER.info("PX4 log download: skipped "
                            + "; ".join(f"{item['flight_id']} ({item['detail']})" for item in skipped))
        return reply

    def _unservable_flight(self, flight_id: str) -> dict:
        """Why this daemon cannot download a flight's PX4 logs: another profile's, or no such flight."""
        try:
            others = sorted(entry for entry in self.root.iterdir()
                            if entry.is_dir() and not entry.name.startswith(".") and entry.name != self._profile)
        except OSError:
            others = []
        for other in others:
            if layout.find_flight(other, flight_id) is not None:
                return {"flight_id": flight_id, "reason": "other_profile", "profile": other.name,
                        "detail": f"a flight of the {other.name} profile; this host runs {self._profile} and "
                                  f"downloads only {self._profile} flights' PX4 logs"}
        return {"flight_id": flight_id, "reason": "unknown",
                "detail": f"no flight {flight_id} on this host"}

    @staticmethod
    def _last_listed_at(downloader: Any) -> datetime | None:
        """When the downloader last listed PX4's logs (None: not since the daemon started)."""
        try:
            value = (downloader.status() or {}).get("last_listed_at")
            if not value:
                return None
            parsed = datetime.fromisoformat(str(value).replace("Z", "+00:00"))
        except Exception:  # silent: a status read never fails; the fallback stands in
            return None
        return parsed if parsed.tzinfo else parsed.replace(tzinfo=timezone.utc)

    def _flights(self) -> list[Any]:
        """The profile's flights for the downloader; a cut-off flight ends at its last event."""
        spans = []
        for span in layout.list_flights(self.profile_root()):
            if span.cut_off and span.ended_at is None:
                if span.id not in self._flight_ends:
                    self._flight_ends[span.id] = last_timeline_time(span.path)
                end = self._flight_ends[span.id]
                if end is not None:
                    span = replace(span, ended_at=end)
            spans.append(span)
        return spans

    def _on_px4_log_event(self, name: str, flight_id: str | None, fields: dict) -> None:
        try:
            # A listing's or SD card read's outcome goes to the open flight.
            record = self._record if flight_id is None and name in OPEN_FLIGHT_PX4_EVENTS else (
                self._record_by_id(flight_id))
        except Exception:
            record = None
        if record is None:
            if name == "px4_log_download_failed":
                self._last_error = f"PX4 log {fields.get('file')}: {fields.get('error')}"
            return
        file = str(fields.get("file") or "")
        size = int(fields.get("size") or 0)
        self._guard(f"writing {name}", record.event, name, at=self._now(), **fields)
        state = {
            "px4_log_listed": "on_px4",
            "px4_log_missing": "missing",
            "px4_log_download_started": "downloading",
            "px4_log_pulled": "pulled",
            "px4_log_download_failed": "on_px4",
            "px4_log_renamed": "pulled",
        }.get(name)
        if name == "px4_log_torn" and file:
            # Deleted after a power loss tore it: on PX4 again under its listed name.
            self._guard("noting the PX4 log", record.set_px4_log, str(fields.get("listed_as") or file), size,
                        "on_px4", replaces=file, **({"listed": fields["listed"]} if fields.get("listed") else {}))
        elif state and file:
            extra = {"listed": fields["listed"]} if fields.get("listed") else {}
            self._guard("noting the PX4 log", record.set_px4_log, file, size, state,
                        replaces=fields.get("downloaded_as") or fields.get("renamed_from"), **extra)
        if name == "px4_log_pulled" and file:
            log_start = layout.flight_id_start(Path(file).name.split(".", 1)[0])
            started = record.started_at
            if log_start is not None and started is not None and log_start < started:
                self._guard(
                    "writing px4_log_started_before_flight",
                    record.event,
                    "px4_log_started_before_flight",
                    at=self._now(),
                    log_start=layout.iso8601(log_start),
                    file=file,
                )

    def _on_clock_event(self, name: str, fields: dict) -> None:
        record = self._record
        if record is None:
            return
        fields = dict(fields)
        stamp = layout.parse_iso8601(fields.pop("at", None))
        if stamp is not None:
            fields["set_at"] = layout.iso8601(stamp)
        self._guard(f"writing {name}", record.event, name, at=self._now(), **fields)

    # -- the onboard clock ----------------------------------------------------------------

    def _wall_offset(self) -> float:
        return self._now().timestamp() - self._monotonic()

    def _read_clock(self) -> bool:
        """Ask chrony (cached) whether the clock is trusted."""
        state = self._clock_state()
        trusted = (not state.applicable) or bool(state.settled)
        self._clock_trusted = trusted
        self._clock_detail = str(state.detail or "")
        return trusted

    def _note_clock(self, record: FlightRecord) -> None:
        """Mark a flight opened before the clock is trusted, to re-date it later."""
        if self._guard("reading the onboard clock", self._read_clock) is not False:
            return
        reference = {"boot_id": self._boot_id(), "offset": round(self._wall_offset(), 3)}
        self._guard("marking the clock", record.update, clock_synchronized=False, **{CLOCK_REFERENCE: reference})
        self._guard("writing clock_unsynchronized", record.event, "clock_unsynchronized",
                    at=self._now(), detail=self._clock_detail)
        self._untrusted.append(record)
        LOGGER.info(f"flight {record.id} opened before the clock is synchronized "
                    f"({self._clock_detail}); it is re-dated once it is")

    def _adopt_unsynchronized(self) -> None:
        """Daemon start: take over the flights an earlier daemon of this boot left to re-date.

        Flights of an earlier boot keep ``clock_synchronized: false``: the
        monotonic clock they were referenced to is gone.
        """
        boot = self._boot_id()
        for span in layout.list_flights(self.profile_root()):
            data = layout.read_flight_yaml(span.path)
            if data.get("clock_synchronized") is not False:
                continue
            reference = data.get(CLOCK_REFERENCE) or {}
            if not boot or not isinstance(reference, dict) or reference.get("boot_id") != boot:
                continue
            record = self._record_by_path(span.path)
            if record is not None and record not in self._untrusted:
                self._untrusted.append(record)
                LOGGER.info(f"flight {record.id} is re-dated once the clock is synchronized")

    def _follow_clock(self) -> None:
        """Re-date flights at a clock step; release them once chrony trusts the clock."""
        if self._clock_trusted is True and not self._untrusted:
            return
        trusted = self._guard("reading the onboard clock", self._read_clock)
        if not self._untrusted:
            return
        offset = self._wall_offset()
        with self._lock:
            steps = []
            for record in self._untrusted:
                reference = record.data.get(CLOCK_REFERENCE) or {}
                try:
                    step = offset - float(reference.get("offset"))
                except (AttributeError, TypeError, ValueError):
                    continue
                if abs(step) >= CLOCK_STEP_S:
                    steps.append((record, step))
            if steps:
                self._guard("re-dating the flights", self._redate, steps, offset)
            if trusted:
                self._clock_settled()

    def _redate(self, steps: Sequence[tuple[FlightRecord, float]], offset: float) -> None:
        """The clock stepped since each flight's reference: correct the flights.

        A time is moved when it is closer to the old clock than to the new one,
        so events written after the step keep their time; the same for each
        flight's ``resources.jsonl``. A flight whose start moves to another
        second is renamed to its true id. The boot's recording keeps running:
        it records into its live folder, so a rename only retargets it, and a
        split at the step puts the bag recorded before it (its message stamps
        on the stale clock) into a bag folder of its own, noted in
        ``rosbag.clock_offsets`` (seconds to add to its stamps), or dropped
        when nothing ran yet (``_drop_presync_bags``). Every bag of a closed
        flight re-dated here was recorded before the step: noted the same way.
        """
        new_now = self._now()
        open_record = self._record
        for record, step in steps:
            delta = timedelta(seconds=step)
            old_now = new_now - delta

            def shift(moment: datetime, delta: timedelta = delta, old_now: datetime = old_now) -> datetime:
                return moment + delta if abs(moment - old_now) < abs(moment - new_now) else moment

            record.shift_times(shift)
            self._guard(f"re-dating the resources of {record.id}", self._shift_resources, record, shift,
                        record is open_record)
            reference = dict(record.data.get(CLOCK_REFERENCE) or {})
            reference["offset"] = round(offset, 3)
            record.update(
                clock_corrected_seconds=round(float(record.data.get("clock_corrected_seconds") or 0.0) + step, 3),
                **{CLOCK_REFERENCE: reference},
            )
            if record is not open_record:
                for bag in bag_directories(record.path):
                    self._guard("noting the bag's clock offset", self._note_clock_offset, record, bag.name, step)
            LOGGER.info(f"the clock stepped by {step:+.1f} s; corrected {record.id}")
        moving = [
            record for record, _ in steps
            if record.started_at is not None and layout.flight_id_at(record.started_at) != record.id.split("Z")[0] + "Z"
        ]
        recorder = self._recorder
        renamed: dict[str, str] = {}
        if moving:
            # A journal copy in progress would write into (and recreate) the old
            # folder: rename only between copies.
            with getattr(self._journal, "lock", None) or contextlib.nullcontext():
                for record in moving:
                    old_id = record.id
                    if record is self._record:
                        # Node log writes are held over the rename.
                        self._guard(f"renaming flight {old_id}", self.router.move,
                                    lambda record=record: (self._rename_flight(record), record.logs_dir)[1])
                    else:
                        self._guard(f"renaming flight {old_id}", self._rename_flight, record)
                    if record.id != old_id:
                        renamed[old_id] = record.id
            self._relink(renamed)
        record = self._record
        if record is not None and record in moving:
            self._guard("pointing current at the flight", self._point_current, record)
            self._guard("switching the resource telemetry", self._resources.switch, record.path)
        if recorder is not None and record is not None:
            status = self._guard("reading the recording", recorder.status) or {}
            if status.get("active") and status.get("bag_dir") and hasattr(recorder, "retarget"):
                # Renamed or not: its live files go into the (renamed) open flight.
                self._guard("retargeting the recording", recorder.retarget,
                            record.path / Path(status["bag_dir"]).name, self._output_log(record))
            step = next((step for stepped, step in steps if stepped is record), None)
            if step is not None:
                self._guard("splitting the recording at the clock step", self._split_at_step, record, step)
        for old_id, new_id in renamed.items():
            moved = self._record_by_id(new_id)
            if moved is not None and moved is not record:
                for bag in bags_needing_reindex(moved.path):
                    self._spawn(self._reindex_job, bag)

    def _split_at_step(self, record: FlightRecord, step: float) -> None:
        """The bag recorded before the clock step: its own folder (kept, its offset noted) or dropped."""
        recorder = self._recorder
        status = recorder.status() if recorder is not None else {}
        if not status.get("active") or not status.get("bag_dir"):
            return
        before = Path(status["bag_dir"]).name
        self._write_recorder_events(recorder.split(record.rosbag_dir, self._output_log(record)))
        if self._drop_presync_bags(record, before):
            after = Path((recorder.status() or {}).get("bag_dir") or "")
            if after.name and after.parent == record.path and after.is_dir() and not any(after.iterdir()):
                after.rmdir()
                # The recording takes the dropped folder's name.
                (record.path / before).mkdir(exist_ok=True)
                recorder.retarget(record.path / before, self._output_log(record))
            segments = [segment for segment in (record.data.get("rosbag") or {}).get("segments") or []
                        if segment.get("bag") != before]
            record.set_rosbag(segments=segments)
        else:
            self._note_clock_offset(record, before, step)
        self._note_rosbag(record)

    @staticmethod
    def _note_clock_offset(record: FlightRecord, bag: str, step: float) -> None:
        """flight.yaml ``rosbag.clock_offsets``: seconds to add to a bag's stamps (recorded on a stale clock)."""
        offsets = dict((record.data.get("rosbag") or {}).get("clock_offsets") or {})
        offsets[bag] = round(float(offsets.get(bag) or 0.0) + step, 3)
        record.set_rosbag(clock_offsets=offsets)

    def _shift_resources(self, record: FlightRecord, shift: Callable[[datetime], datetime], is_open: bool) -> None:
        """``resources.jsonl``'s times through ``shift`` (written while the clock was stale)."""
        path = record.path / RESOURCES_FILE
        if not path.is_file():
            return
        if is_open:
            self._resources.switch(None)
        try:
            lines = []
            for raw in path.read_text(encoding="utf-8").splitlines():
                try:
                    sample = json.loads(raw)
                    moment = layout.parse_iso8601(sample.get("t"))
                except (ValueError, AttributeError):
                    lines.append(raw + "\n")
                    continue
                if moment is not None:
                    sample["t"] = resource_time(shift(moment))
                lines.append(json.dumps(sample) + "\n")
            layout.write_atomically(path, "".join(lines))
        finally:
            if is_open:
                self._resources.switch(record.path)

    def _drop_presync_bags(self, record: FlightRecord, bag_name: str | None = None) -> bool:
        """The bag recorded before the clock step, while nothing ran yet: dropped (True).

        It holds only a few seconds of the daemon's own messages, stamped
        with the stale clock; the recording continues in ``rosbag`` instead
        of leaving a near-empty ``rosbag`` beside ``rosbag_2``. Once anything
        ran (a node started, armed, ...) the bag is kept (False).
        """
        if any(entry.get("event") not in QUIET_EVENTS
               or (entry.get("event") == "processes_running" and entry.get("processes"))
               for entry in record.timeline()):
            return False
        bags = [record.path / bag_name] if bag_name else bag_directories(record.path)
        for bag in bags:
            if not bag.exists():
                continue
            shutil.rmtree(bag)
            layout.fsync_directory(record.path)
            record.event("recording_dropped", at=self._now(), bag=bag.name,
                         reason="recorded before the clock step, while nothing ran")
        return True

    def _rename_flight(self, record: FlightRecord) -> str:
        old_path, old_id = record.path, record.id
        _, new_path = layout.new_flight_dir(self.profile_root(), record.started_at)
        os.rename(old_path, new_path)  # replaces the empty folder just claimed
        layout.fsync_directory(new_path.parent)
        layout.fsync_directory(old_path.parent)
        try:
            old_path.parent.rmdir()  # the stale date folder, when now empty
        except OSError:  # silent: teardown or cleanup, best effort
            pass
        record.relocate(new_path)
        record.event("flight_renamed", at=self._now(), previous_id=old_id)
        with self._records_lock:
            self._records.pop(old_id, None)
            self._records[record.id] = record
        LOGGER.info(f"flight {old_id} renamed to {record.id}")
        return record.id

    def _relink(self, renamed: Mapping[str, str]) -> None:
        """Point ``previous``/``next`` of the neighbours at the renamed ids."""
        if not renamed:
            return
        for span in layout.list_flights(self.profile_root()):
            data = layout.read_flight_yaml(span.path)
            changes = {key: renamed[data[key]] for key in ("previous", "next") if data.get(key) in renamed}
            if changes:
                record = self._record_by_path(span.path)
                if record is not None:
                    self._guard(f"relinking {record.id}", record.update, **changes)

    def _clock_settled(self) -> None:
        for record in self._untrusted:
            self._guard("marking the clock", record.update, clock_synchronized=True)
            self._guard("writing clock_synchronized", record.event, "clock_synchronized", at=self._now(),
                        detail=self._clock_detail,
                        corrected_seconds=record.data.get("clock_corrected_seconds", 0.0))
        LOGGER.info(f"the clock is synchronized ({self._clock_detail})")
        self._untrusted = []

    # -- refusals -----------------------------------------------------------------------

    def command_gate(self, command: str) -> dict | None:
        """A refusal while a PX4 log downloads (III's arming authority and the DDS
        agent must keep running) or while the flight controller reboots (no PX4
        to start III against)."""
        rebooter = self._rebooter
        if command in px4_reboot.GATED_COMMANDS and rebooter is not None and rebooter.active:
            status = rebooter.status()
            return {
                "ok": False,
                "code": px4_reboot.PX4_REBOOT_IN_PROGRESS,
                "error": f"the flight controller is rebooting ({status.get('detail') or status.get('state')}); "
                         "try again once it is back ('iii px4 reboot' reports it)",
                "px4_reboot": status,
            }
        if command not in GATED_COMMANDS:
            return None
        downloader = self._downloader
        if downloader is None:
            return None
        try:
            status = downloader.status()
        except Exception as exc:
            self._error(f"reading the PX4 log download state failed: {exc}")
            return None
        if status.get("blocking"):
            return {
                "ok": False,
                "code": PX4_LOG_DOWNLOAD_IN_PROGRESS,
                "error": px4_log_download_message(status),
                "px4_log": status,
            }
        return None

    # -- the flight controller reboot -----------------------------------------------------

    def _ensure_rebooter(self) -> Any:
        if self._rebooter is None and self._link is not None:
            options = dict(on_event=self._on_reboot_event, after_return=self._after_reboot)
            factory = self._rebooter_factory or px4_reboot.Px4Rebooter
            self._rebooter = factory(self._link, **options)
        return self._rebooter

    def _on_reboot_event(self, name: str, fields: dict) -> None:
        self.event(name, **fields)

    def _after_reboot(self) -> dict | None:
        """PX4 is back: its logs are listed (unless already) and its clock checked at once."""
        downloader = self._downloader
        if downloader is not None:
            # The listing when the link returned may have failed while PX4's
            # logger came up; its tries may be used up by now.
            self._guard("listing PX4's logs after the reboot", downloader.list_unless_listed,
                        "the flight controller rebooted")
        keeper = self._keeper
        if keeper is None or not getattr(keeper, "enabled", False):
            return {"source": "not managed", "detail": "this profile's PX4 keeps its own clock"}
        keeper.check_now()
        state = keeper.status()
        return {key: state.get(key) for key in ("source", "detail", "offset_seconds", "last_set_at", "last_error")}

    def px4_reboot_status(self) -> dict:
        rebooter = self._rebooter
        if rebooter is None:
            return {"active": False, "state": "idle", "id": None}
        return rebooter.status()

    def vehicle_telemetry(self) -> tuple[Any, str | None]:
        """PX4's armed and landed state from the PX4 link, and the link's last error.

        Read by the flight controller reboot's and the lifecycle commands'
        refusals (``lifecycle_gate``) right before they decide.
        """
        link = self._link
        telemetry = self._guard("reading the PX4 link", self._telemetry)
        if link is None:
            return telemetry, "the system daemon has no PX4 link"
        status = self._guard("reading the PX4 link", link.status) or {}
        return telemetry, status.get("last_error")

    def px4_reboot_refusals(
        self, *, lifecycle: Sequence[str] = (), running: Sequence[str] = ()
    ) -> list[px4_reboot.Refusal]:
        """Why the flight controller must not reboot now (read right before sending)."""
        telemetry, link_error = self.vehicle_telemetry()
        inputs = self._ros_inputs
        snapshot = self._guard("reading the ROS inputs", inputs.snapshot) if inputs is not None else None
        downloader = self._downloader
        px4_log = self._guard("reading the PX4 log download", downloader.status) if downloader is not None else None
        return px4_reboot.refusals(
            telemetry=telemetry,
            link_error=link_error,
            inputs=snapshot,
            px4_log=px4_log,
            px4_log_message=px4_log_download_message,
            lifecycle=lifecycle,
            running=running,
            reboot=self.px4_reboot_status(),
        )

    def request_px4_reboot(
        self,
        *,
        force: bool = False,
        check: bool = False,
        lifecycle: Sequence[str] = (),
        running: Sequence[str] = (),
    ) -> dict:
        """The daemon's ``px4_reboot`` command, answered at once.

        ``check``: only the refusals (``iii px4 reboot --dry-run`` and the
        CLI's look before it stops III). Otherwise the reboot starts unless a
        refusal ``force`` does not override remains; ``px4_reboot_status()``
        follows it.
        """
        found = self.px4_reboot_refusals(lifecycle=lifecycle, running=running)
        remaining = px4_reboot.blocking(found, force=force)
        reply: dict[str, Any] = {
            "refusals": [refusal.as_dict() for refusal in found],
            "blocking": [refusal.code for refusal in remaining],
            "iii_running": sorted(running),
            "px4_reboot": self.px4_reboot_status(),
        }
        if check:
            return {"ok": True, "allowed": not remaining, **reply}
        if remaining:
            return {"ok": False, "code": px4_reboot.PX4_REBOOT_REFUSED,
                    "error": px4_reboot.describe(remaining), **reply}
        rebooter = self._ensure_rebooter()
        if rebooter is None:
            return {"ok": False, "code": px4_reboot.PX4_REBOOT_REFUSED,
                    "error": "the system daemon has no PX4 link", **reply}
        overridden = [refusal.code for refusal in found if refusal not in remaining]
        try:
            status = rebooter.start(forced=bool(overridden), overridden=overridden)
        except RuntimeError as exc:
            return {"ok": False, "code": px4_reboot.PX4_REBOOT_REFUSED, "error": str(exc), **reply}
        LOGGER.info("flight controller reboot requested" + (f" (--force: {', '.join(overridden)})" if overridden else ""))
        self._hold_for_reboot(True)
        return {"ok": True, "allowed": True, **reply, "px4_reboot": status}

    # -- the tick -----------------------------------------------------------------------

    def _telemetry(self) -> Any:
        link = self._link
        if link is None:
            from .px4_link import Px4Telemetry

            return Px4Telemetry()
        return link.telemetry()

    def _hold_for_reboot(self, rebooting: bool) -> None:
        """Hold arming while the flight controller reboots (best effort: PX4 drops
        every registration as it reboots, and the arming authority registers
        again with the hold kept once PX4 is back)."""
        holds = self._arming_holds
        if holds is None or rebooting == self._reboot_held:
            return
        self._reboot_held = rebooting
        if rebooting:
            self._guard("holding arming for the reboot", holds.hold, PX4_REBOOT_HOLD, PX4_REBOOT_HOLD_REASON)
        else:
            self._guard("releasing the reboot's arming hold", holds.release, PX4_REBOOT_HOLD)

    def tick(self) -> None:
        """One step: clock, cut decisions, arming, recorder, node logs."""
        self._follow_clock()
        rebooter = self._rebooter
        self._hold_for_reboot(bool(rebooter is not None and getattr(rebooter, "active", False)))
        now = self._now()
        telemetry = self._guard("reading the PX4 link", self._telemetry)
        connected = bool(getattr(telemetry, "connected", False))
        armed = getattr(telemetry, "armed", None) if connected else None
        in_air = getattr(telemetry, "in_air", None) if connected else None
        if armed is True and self._last_armed is not True and self._downloader is not None:
            self._guard("cancelling the PX4 log download", self._downloader.cancel, "armed")
        self._last_armed = armed

        inputs = self._ros_inputs
        snapshot = self._guard("reading the ROS inputs", inputs.snapshot) if inputs is not None else None
        with self._lock:
            record = self._record
            if record is not None:
                cut_inputs = CutInputs(
                    armed=armed,
                    in_air=in_air,
                    mission_active=getattr(snapshot, "mission_active", None),
                    mission_id=getattr(snapshot, "mission_id", "") or "",
                    custom_operation_active=getattr(snapshot, "custom_operation_active", None),
                    gripper_closed=getattr(snapshot, "gripper_closed", None),
                    link_connected=connected,
                    custom_operation_id=getattr(snapshot, "custom_operation_id", "") or "",
                )
                decisions = self._guard("deciding the cut", self._policy.update, cut_inputs, now) or []
                for decision in decisions:
                    if decision.kind in ("event", "hold"):
                        fields = dict(decision.fields)
                        if decision.name == "mission_started":
                            content = dict(getattr(snapshot, "mission_content", ()) or ())
                            fields.update({key: content[key] for key in ("entry_hash", "catalog_hash") if content.get(key)})
                            mission_id = str(fields.get("mission_id") or "")
                            self._jobs.put(lambda record=record, mission_id=mission_id, content=content:
                                           self._note_mission(record, mission_id, content))
                        elif decision.name == "mission_ended":
                            fields.update(self._mission_exit_fields(snapshot, now))
                        self._guard(f"writing {decision.name}", record.observe, decision.name, at=now, **fields)
                    elif decision.kind == "cut":
                        self._guard("cutting the flight", self._cut, now, dict(decision.fields))
                        record = self._record
                        if record is None:
                            break

            monotonic = self._monotonic()
            record = self._record
            if record is not None:
                busy = (armed is True or in_air is True or self._policy.hold_reason
                        or getattr(snapshot, "mission_active", False) or getattr(snapshot, "custom_operation_active", False))
                if busy or self._active_mono is None:
                    self._active_mono = monotonic
                elif (self._idle_split_s > 0 and self._opened_mono is not None
                      and monotonic - self._opened_mono >= self._idle_split_s
                      and monotonic - self._active_mono >= IDLE_QUIET_S):
                    LOGGER.info(f"flight {record.id} open {int(monotonic - self._opened_mono)} s while idle: "
                                "split")
                    self._guard("splitting the idle flight", self._cut, now, {"reason": "idle"}, reason="idle_split")
            if self._recorder is not None and monotonic >= self._next_recorder_poll:
                self._next_recorder_poll = monotonic + RECORDER_POLL_S
                self._write_recorder_events(self._guard("polling the recording", self._recorder.poll) or ())
        self._guard("noting the PX4 mode", self._note_px4_mode, snapshot, now)
        self._guard("noting a cancelled mission start", self._note_start_cancelled, snapshot, now)
        self._guard("reading the started processes", self._snapshot_due)
        monotonic = self._monotonic()
        if monotonic >= self._next_log_sync:
            self._next_log_sync = monotonic + LOG_SYNC_S
            self._guard("syncing the node logs", self.router.sync)

    def _mission_exit_fields(self, snapshot: Any, now: datetime) -> dict[str, Any]:
        """``mission_ended``'s cause: the executor's Mission Exit (operator mode change, stick
        override, PX4 failsafe, latch lost) when it happened within ``MISSION_EXIT_WINDOW_S``."""
        exit_info = tuple(getattr(snapshot, "mission_exit", ()) or ())
        if len(exit_info) < 3:
            return {}
        reason, nav_state, stamp = exit_info[0], exit_info[1], exit_info[2]
        try:
            age = layout.utc(now).timestamp() - float(stamp)
        except (TypeError, ValueError):
            return {}  # silent: an unreadable exit stamp names no cause
        if age > MISSION_EXIT_WINDOW_S or age < -MISSION_EXIT_WINDOW_S:
            return {}  # an earlier run's exit: this run ended by itself
        names = dict(getattr(snapshot, "mode_names", ()) or ())
        return {"exit_reason": str(reason), "px4_nav_state": int(nav_state),
                "px4_mode": nav_state_name(int(nav_state), names)}

    def _note_start_cancelled(self, snapshot: Any, now: datetime) -> None:
        """A ``mission_start_cancelled`` event in the open flight when the executor reports a new
        cancelled mission start (PX4 left III Mission during its hold; no mission started)."""
        cancelled = tuple(getattr(snapshot, "start_cancelled", ()) or ())
        if len(cancelled) < 4 or cancelled[3] == self._start_cancelled_seen:
            return
        self._start_cancelled_seen = cancelled[3]
        record = self._record
        if record is None:
            return
        try:
            age = layout.utc(now).timestamp() - float(cancelled[3])
        except (TypeError, ValueError):
            return  # silent: an unreadable stamp names no time
        if abs(age) > MISSION_EXIT_WINDOW_S:
            return  # an earlier one (the executor keeps its last), not of this flight
        names = dict(getattr(snapshot, "mode_names", ()) or ())
        nav_state = int(cancelled[2])
        fields: dict[str, Any] = {"mission_id": str(cancelled[0]), "elapsed_s": float(cancelled[1]),
                                  "px4_nav_state": nav_state,
                                  "px4_mode": "unknown" if nav_state == 255 else nav_state_name(nav_state, names)}
        self._guard("writing mission_start_cancelled", record.event, "mission_start_cancelled", at=now, **fields)

    def _note_px4_mode(self, snapshot: Any, now: datetime) -> None:
        """A ``px4_mode`` event at every change of PX4's mode or failsafe flag in the open flight."""
        record = self._record
        nav_state = getattr(snapshot, "px4_nav_state", None)
        if record is None or nav_state is None:
            return
        failsafe = bool(getattr(snapshot, "px4_failsafe", False))
        current = (int(nav_state), failsafe)
        previous = self._px4_mode_noted
        if previous == current:
            return
        self._px4_mode_noted = current
        names = dict(getattr(snapshot, "mode_names", ()) or ())
        fields: dict[str, Any] = {"nav_state": current[0], "mode": nav_state_name(current[0], names),
                                  "failsafe": failsafe}
        if previous is not None:
            fields["previous"] = nav_state_name(previous[0], names)
            if previous[1] != failsafe:
                fields["failsafe_changed"] = True
        else:
            fields["initial"] = True
        self._guard("writing px4_mode", record.event, "px4_mode", at=now, **fields)

    def _tick_loop(self) -> None:
        while not self._stop.wait(self._tick_s):
            try:
                self.tick()
            except Exception as exc:  # never let the thread die
                self._error(f"flight data tick failed: {exc}")

    # -- housekeeping ---------------------------------------------------------------------

    def _retention_job(self) -> None:
        if not self._profile:
            return
        record = self._record
        keep_unpulled, free_space_floor = retention.policy(self._profile)
        result = retention.enforce(
            self.profile_root(),
            open_flight_id=record.id if record is not None else None,
            keep_unpulled=keep_unpulled,
            free_space_floor=free_space_floor,
            disk_usage=self._disk_usage,
        )
        if result.deleted:
            with self._records_lock:
                for flight_id in result.deleted:
                    self._records.pop(flight_id, None)
            LOGGER.info(f"retention deleted: {', '.join(result.deleted)}")
        if result.kept_unpulled:
            LOGGER.info(f"retention kept {len(result.kept_unpulled)} unpulled flight(s) "
                        f"({result.kept_unpulled_bytes / 1e9:.1f} GB): {', '.join(result.kept_unpulled)}")
        self._retention = result
        self._storage_used = retention.profile_usage(self.profile_root())
        self._note_storage_warning()

    # -- recording health ---------------------------------------------------------------

    def recording_health_state(self) -> dict:
        """The input of ``iii_drone_contracts.flight_record.recording_health``."""
        recorder = self._recorder
        status = recorder.status() if recorder is not None else {}
        subscribed = None
        if recorder is not None and hasattr(recorder, "subscribed_topics"):
            subscribed = sorted(recorder.subscribed_topics())
        inputs = self._ros_inputs
        ages = inputs.topic_ages() if inputs is not None and hasattr(inputs, "topic_ages") else {}
        manifest = getattr(recorder, "manifest", None)
        required = {topic for topic, _ in (getattr(manifest, "required_topics", ()) or ())}
        return {
            "booted": self._booted_profile is not None or self._record is not None,
            "flight": self._record.id if self._record is not None else None,
            "recording": {
                "active": bool(status.get("active")),
                "blocked": self._recording_blocked is not None,
                "error": self._recording_blocked or status.get("error"),
                "subscribed": subscribed,
            },
            "free_bytes": self._free_bytes(),
            "required_topics": {topic: ages.get(topic) for topic in sorted(required)},
        }

    def _recording_gate(self) -> None:
        """Hold arming while the recording is not healthy (``real``, ``opti_track``).

        Never while a mission or custom operation is active: a disarm on the
        cable (charging, perched) must be followed by an arm to leave it.
        """
        try:
            from iii_drone_contracts.flight_record import recording_health
        except Exception as exc:  # pragma: no cover - contracts are installed beside us
            self._recording_reasons = [f"recording health unavailable: {exc}"]
            return
        state = self.recording_health_state()
        reasons = recording_health(state)
        self._recording_reasons = reasons
        holds = self._arming_holds
        if holds is None:
            return
        inputs = self._ros_inputs
        snapshot = inputs.snapshot() if inputs is not None else None
        busy = bool(getattr(snapshot, "mission_active", False) or getattr(snapshot, "custom_operation_active", False)
                    or self._policy.hold_reason)
        wanted = (reasons and not busy and self._profile in RECORDING_GATE_PROFILES and state["booted"])
        if wanted:
            reason = "flight recording not healthy: " + "; ".join(reasons)
            if reason != self._recording_held:
                if self._recording_held is None:
                    self.event("recording_unhealthy", reasons=reasons, arming_held=True)
                    LOGGER.warning(f"holding arming: {reason}")
                holds.hold(RECORDING_HOLD, reason[:200])
                self._recording_held = reason
        elif self._recording_held is not None:
            holds.release(RECORDING_HOLD)
            self._recording_held = None
            self.event("recording_healthy", arming_held=False)
            LOGGER.info("recording healthy again: arming hold released")

    def _recording_health_status(self) -> dict:
        return {
            "healthy": not self._recording_reasons,
            "reasons": list(self._recording_reasons),
            "arming_held": self._recording_held is not None,
            "gate": self._profile in RECORDING_GATE_PROFILES,
        }

    # -- storage ----------------------------------------------------------------------------

    def _free_bytes(self) -> int | None:
        probe = self.root
        while not probe.exists() and probe != probe.parent:
            probe = probe.parent
        try:
            return int(self._disk_usage(str(probe)).free)
        except Exception:  # silent: a status read never fails; the fallback stands in
            return None

    def _below_floor(self) -> bool:
        """Free space below the hard floor (with hysteresis): no bag records."""
        free = self._free_bytes()
        if free is None:
            return self._recording_blocked is not None
        floor = retention.hard_floor_bytes()
        if self._recording_blocked is not None:
            if free < floor + FLOOR_RESUME_MARGIN_BYTES:
                self._recording_blocked = self._floor_detail(free, floor)
                return True
            self._recording_blocked = None
            return False
        if free < floor:
            self._recording_blocked = self._floor_detail(free, floor)
            return True
        return False

    def _floor_detail(self, free: int, floor: int) -> str:
        keep_unpulled, _ = retention.policy(self._profile)
        return (f"recording stopped: {free / 1e9:.2f} GB free on the flight data disk, below the hard floor of "
                f"{floor / 1e9:.1f} GB" + ("; no unpulled flight is deleted: pull the flights "
                                           "(iii flight-data pull --all) or free space" if keep_unpulled
                                           else "; free space on this computer")
                + f"; recording resumes above {(floor + FLOOR_RESUME_MARGIN_BYTES) / 1e9:.1f} GB free")

    def _check_floor(self) -> None:
        """Stop the bag below the hard floor; record again in the open flight above it."""
        with self._lock:  # not across a cut's handover
            self._check_floor_locked()

    def _check_floor_locked(self) -> None:
        was_blocked = self._recording_blocked is not None
        blocked = self._below_floor()
        recorder = self._recorder
        if blocked and not was_blocked:
            if recorder is not None and recorder.status().get("active"):
                self._write_recorder_events(recorder.stop())
            self._error(self._recording_blocked or "recording stopped: free space below the hard floor")
            self._note_storage_warning()
        elif was_blocked and not blocked:
            LOGGER.info("free space is above the hard floor again: recording resumes")
            record = self._record
            if record is not None:
                try:
                    recorder = self._ensure_recorder()
                    if not recorder.status().get("active"):
                        self._write_recorder_events(recorder.start(record.rosbag_dir, self._output_log(record)))
                except Exception as exc:
                    self._error(f"cannot resume recording flight {record.id}: {exc}")
            self._note_storage_warning()

    def _storage_warning(self) -> tuple[str | None, str | None]:
        """``(kind, text)`` of the storage warning: ``floor``, ``unpulled``, ``low_space`` or none."""
        if self._recording_blocked is not None:
            return "floor", self._recording_blocked[0].upper() + self._recording_blocked[1:]
        if not self._profile:
            return None, None
        budget, min_free = retention.retention_limits()
        floor = retention.hard_floor_bytes()
        keep_unpulled, free_space_floor = retention.policy(self._profile)
        free = self._free_bytes()
        result = self._retention
        if keep_unpulled and result is not None and result.kept_unpulled and (result.over_budget or result.low_space):
            reasons = []
            if result.low_space:
                reasons.append(f"{(free if free is not None else result.free_bytes or 0) / 1e9:.1f} GB free, "
                               f"below the {min_free / 1e9:.1f} GB kept free")
            if result.over_budget:
                reasons.append(f"{result.total_bytes / 1e9:.1f} GB of flight data, over the "
                               f"{budget / 1e9:.1f} GB budget")
            count = len(result.kept_unpulled)
            return "unpulled", (
                f"Flight data storage is short ({'; '.join(reasons)}) and the {count} oldest "
                f"flight{'s' if count != 1 else ''} ({result.kept_unpulled_bytes / 1e9:.1f} GB) "
                f"{'are' if count != 1 else 'is'} not pulled, so nothing is deleted. Pull them "
                f"(iii flight-data pull --all); recording continues down to {floor / 1e9:.1f} GB free, then stops")
        if not free_space_floor and free is not None and free < min_free:
            return "low_space", (
                f"{free / 1e9:.1f} GB free on this computer, below {min_free / 1e9:.1f} GB; {self._profile} "
                f"flight data is not deleted for free space; recording stops below {floor / 1e9:.1f} GB free")
        return None, None

    def _note_storage_warning(self) -> None:
        """A timeline event when the storage warning starts, changes kind or ends."""
        kind, text = self._storage_warning()
        if kind == self._storage_warning_kind:
            return
        previous, self._storage_warning_kind = self._storage_warning_kind, kind
        if kind is not None:
            LOGGER.warning(f"storage warning: {text}")
            self.event("storage_warning", kind=kind, detail=text)
        elif previous is not None:
            LOGGER.info("storage warning cleared")
            self.event("storage_recovered", previous=previous)

    def housekeeping(self) -> None:
        """Queued jobs, the journal copy, retention, storage, rosbag size."""
        while True:
            try:
                job = self._jobs.get_nowait()
            except queue.Empty:
                break
            self._guard("flight data housekeeping", job)
        now = self._monotonic()
        record = self._record
        if record is not None and now >= self._next_journal:
            self._next_journal = now + COPY_PERIOD_S
            self._guard("copying the journal", self._journal.copy_into, record.logs_dir, record.started_at or self._now())
        if record is not None and now >= self._next_events:
            self._next_events = now + EVENTS_COPY_PERIOD_S
            self._guard("copying the Runtime API's events", self._runtime_events.copy_into, record)
        if now >= self._next_recording_gate:
            self._next_recording_gate = now + RECORDING_GATE_PERIOD_S
            self._guard("judging the recording's health", self._recording_gate)
        if now >= self._next_floor_check:
            self._next_floor_check = now + FLOOR_CHECK_PERIOD_S
            if self._profile:
                self._guard("checking the free space", self._check_floor)
        if now >= self._next_retention:
            short = self._storage_warning_kind is not None
            self._next_retention = now + (RETENTION_SHORT_PERIOD_S if short else RETENTION_PERIOD_S)
            self._guard("enforcing retention", self._retention_job)
        if now >= self._next_storage:
            self._next_storage = now + STORAGE_PERIOD_S
            if self._profile:
                self._storage_used = self._guard("measuring the flight data", retention.profile_usage, self.profile_root())
        if record is not None and now >= self._next_rosbag_info:
            self._next_rosbag_info = now + ROSBAG_INFO_PERIOD_S
            self._guard("noting the rosbag", self._note_rosbag, record)

    def _housekeeping_loop(self) -> None:
        while not self._stop.wait(1.0):
            try:
                self.housekeeping()
            except Exception as exc:
                self._error(f"flight data housekeeping failed: {exc}")

    # -- status -------------------------------------------------------------------------

    def _flight_status(self) -> dict | None:
        record = self._record
        if record is None:
            return None
        data = record.data
        state = self._policy.state()
        return {
            "id": record.id,
            "dir": str(record.path),
            "started_at": data.get("started_at"),
            "start_reason": data.get("start_reason"),
            "armed": state.get("armed"),
            "in_air": state.get("in_air"),
            "takeoffs": int(data.get("takeoffs") or 0),
            "airborne_seconds": float(data.get("airborne_seconds") or 0.0),
            "missions": list(data.get("missions") or []),
            "mission_active": state.get("mission_active"),
            "mission_id": state.get("mission_id") or None,
            "custom_operation_active": state.get("custom_operation_active"),
            "gripper_closed": state.get("gripper_closed"),
            "cut_hold": self._policy.hold_reason,
            "flown": data.get("flown"),
            "clock_synchronized": data.get("clock_synchronized", True) is not False,
        }

    def _last_flight_status(self) -> dict | None:
        """The last closed flight, so a status right after a cut shows what was flown."""
        record = self._last_closed
        if record is None and not self._last_closed_read and self._profile:
            self._last_closed_read = True
            closed = [span for span in layout.list_flights(self.profile_root()) if not span.open]
            if closed:
                record = self._last_closed = FlightRecord.load(closed[-1].path)
        if record is None:
            return None
        data = record.data
        return {
            "id": record.id,
            "started_at": data.get("started_at"),
            "ended_at": data.get("ended_at"),
            "end_reason": data.get("end_reason") or ("cut off" if data.get("cut_off") else None),
            "flown": data.get("flown"),
            "takeoffs": int(data.get("takeoffs") or 0),
            "airborne_seconds": float(data.get("airborne_seconds") or 0.0),
            "missions": list(data.get("missions") or []),
            "px4_logs": [dict(entry) for entry in (data.get("px4_logs") or [])],
        }

    def _recording_status(self) -> dict:
        recorder = self._recorder
        status = recorder.status() if recorder is not None else {}
        return {
            "active": bool(status.get("active", False)),
            "pid": status.get("pid"),
            "bag_dir": status.get("bag_dir"),
            "size_bytes": status.get("size_bytes", 0),
            "topic_count": status.get("topic_count", 0),
            "started_at": status.get("started_at"),
            "error": self._recording_blocked or status.get("error"),
            "blocked": self._recording_blocked is not None,
            # flight_recorder, or ros2 bag record where it is not installed.
            "recorder": status.get("recorder"),
        }

    def _px4_link_status(self) -> dict:
        link = self._link
        if link is None:
            return {"connected": False, "armed": None, "in_air": None, "landed_state": None, "error": "no PX4 link"}
        status = link.status()
        return {
            "connected": bool(status.get("connected")),
            "armed": status.get("armed"),
            "in_air": status.get("in_air"),
            "landed_state": status.get("landed_state"),
            "error": status.get("last_error"),
        }

    def _px4_log_status(self) -> dict:
        downloader = self._downloader
        if downloader is None:
            return {
                "state": "disabled",
                "blocking": False,
                "file": None,
                "flight_id": None,
                "size_bytes": None,
                "progress": None,
                "eta_seconds": None,
                "pending_count": None,
                "pending_bytes": None,
                "missing_count": None,
                "unattributed_count": None,
                "request": None,
                "sd_card": None,
                "at_risk": [],
                "warning": None,
                "last_listed_at": None,
                "last_pulled": None,
                "last_error": None,
                "detail": "no runtime profile yet" if not self._profile else "PX4 log downloads are not running",
            }
        return downloader.status()

    def _storage_status(self) -> dict:
        budget, min_free = retention.retention_limits()
        keep_unpulled, free_space_floor = retention.policy(self._profile)
        result = self._retention
        kind, warning = self._storage_warning()
        return {
            "used_bytes": self._storage_used,
            "budget_bytes": budget,
            "min_free_bytes": min_free if free_space_floor else None,
            "free_bytes": self._free_bytes(),
            "hard_floor_bytes": retention.hard_floor_bytes(),
            "keeps_unpulled": keep_unpulled,
            "unpulled_kept_count": len(result.kept_unpulled) if result is not None else 0,
            "unpulled_kept_bytes": result.kept_unpulled_bytes if result is not None else 0,
            "recording_blocked": self._recording_blocked is not None,
            "warning_kind": kind,
            "warning": warning,
        }

    def status_software(self) -> dict:
        return self._software_status()

    def _software_status(self) -> dict:
        """For status replies: never reads the software itself (it can take seconds)."""
        software = self._software
        if software is None:
            if not getattr(self, "_software_read_queued", False):
                self._software_read_queued = True
                self._jobs.put(self.software)
            return {"source": "pending", "summary": "being read"}
        return {key: software.get(key) for key in ("source", "summary", "deployed_at", "deployed_from")} | (
            {"build": (software.get("build") or {}).get("summary")} if software.get("build") else {})

    def status(self) -> dict:
        def part(what: str, function: Callable[[], Any], fallback: Any) -> Any:
            try:
                return function()
            except Exception as exc:
                self._last_error = f"{what}: {exc}"
                return fallback

        return {
            "root": str(self.root),
            "profile": self._profile,
            "flight": part("flight status", self._flight_status, None),
            "last_flight": part("last flight status", self._last_flight_status, None),
            "recording": part("recording status", self._recording_status, {"active": False, "error": "unavailable"}),
            "px4_link": part("PX4 link status", self._px4_link_status, {"connected": False}),
            "px4_log": part("PX4 log status", self._px4_log_status, {"state": "unknown", "blocking": False}),
            "storage": part("storage status", self._storage_status, {}),
            "px4_reboot": part("PX4 reboot status", self.px4_reboot_status, {"active": False, "state": "unknown"}),
            "parameters": part("parameter recording status", self.parameters.status, {}),
            "resources": part("resource telemetry status", self._resources.status, {}),
            "software": part("software status", self._software_status, {}),
            "recording_health": part("recording health", self._recording_health_status, {}),
            "gps_time": part("GPS time status", self.gps_time.status, {}),
            "error": self._last_error,
        }
