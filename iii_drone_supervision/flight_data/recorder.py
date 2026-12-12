"""The per-flight bag recorder (docs/flight-data.md "Recording").

One recording per flight, with the runtime profile's topic selection
(``config/recording/<profile>.yaml`` of iii_drone_supervision). At a cut the
new bag starts first and the old one keeps recording ``HANDOVER_OVERLAP_S``
longer (a new ``ros2 bag record`` needs seconds to subscribe), so the bags
overlap and nothing goes unrecorded. An
unexpected exit restarts the recording after a back-off (1, 2, 4, 8, 10 s)
into a new sibling bag folder of the same flight (``rosbag_2``, ...).

The recorder is iii_drone_core's ``flight_recorder``: rosbag2's own recorder
(``rosbag2_transport::Recorder``) on rclcpp's events executor, configured by a
parameter file (``recorder_parameters_yaml``, written beside the recorder's
output log as ``recorder_parameters.yaml``). ``ros2 bag record`` runs the
same recorder on a single-threaded executor that waits over every
subscription for every message, which took about three times the CPU with
every topic recorded. Where ``flight_recorder`` is not installed (or
``III_FLIGHT_RECORDER=ros2`` says so) ``ros2 bag record`` records with the
same settings.

Recording settings (ported from the retired iii_drone_mission
rosbag_recorder_node): MCAP storage with the ``zstd_fast`` preset, topic
discovery every ``TOPIC_POLLING_INTERVAL_MS``, hourly
files (``--max-bag-duration 3600``; a closed file is complete even if the
recorder dies), a QoS overrides file making PX4 input topics (``/fmu/in/*``,
mixed reliable/best-effort publishers) best-effort volatile subscriptions,
and, for all-topics manifests, image types and transport topics excluded.
Each recording runs in its own process group, stopped with SIGINT (ros2 bag
finalizes the bag), then SIGTERM, then SIGKILL.

The Pi is powered off at the battery, so what ros2 bag wrote must reach the
card: the active bag is fsynced every ``SYNC_PERIOD_S`` and a stopped bag
(its ``metadata.yaml`` included) at once. A ``metadata.yaml`` left empty by a
power loss counts as missing: the bag is reindexed.

Manifest schema (``config/recording/<profile>.yaml``)::

    topics: [/abs/topic, ...]   # explicit list (optional)
    regex: "^/mission/modes/[^/]+/status$"   # extra topics (optional)
    all_topics: false           # true: every topic (topics/regex ignored)
    include_hidden_topics: false
    exclude_regex: ""           # with all_topics or regex only

``ros2 bag record`` (Jazzy) ignores ``--regex`` when ``--topics`` is given, so
a manifest with both is recorded as one ``--regex``
``^(<topic>|<topic>...)$|<regex>``, which also keeps discovering topics that
appear later.

API:

- ``RecordingManifest`` (frozen dataclass), ``ManifestError``.
- ``parse_manifest(document, profile="") -> RecordingManifest``.
- ``manifest_path(profile) -> Path | None``: installed share first, then the
  source tree.
- ``load_manifest(profile) -> RecordingManifest`` (raises ``ManifestError``);
  ``fallback_manifest(profile)`` (every topic but images);
  ``load_manifest_or_fallback(profile) -> (manifest, error | None)``.
- ``topic_selection_arguments(manifest)``, ``qos_overrides_yaml(manifest)``,
  ``build_record_command(manifest, bag_dir, qos_overrides_path=None) -> list[str]``
  (``ros2 bag record``).
- ``flight_recorder_executable(environ=os.environ) -> str | None``;
  ``recorder_parameters_yaml(manifest, bag_dir, qos_overrides_path=None) -> str``;
  ``build_flight_recorder_command(executable, parameters_path) -> list[str]``.
- ``restart_backoff_s(failures) -> float``.
- ``bag_directories(flight_dir)``, ``bags_size(flight_dir) -> int``.
- ``reindex_bag(bag_dir, *, run=subprocess.run) -> bool``,
  ``bags_needing_reindex(flight_dir) -> list[Path]`` (recorded data but no
  usable ``metadata.yaml``), ``sync_bag(bag_dir)``.
- ``RecorderEvent(name, bag_dir, fields)``: a timeline event (``recording_started``
  / ``recording_stopped``, ``fields`` has ``bag`` = the bag folder name and
  maybe ``error``) for the flight that owns ``bag_dir`` (``bag_dir.parent``).
- ``BagRecorder(manifest, *, clock=time.monotonic, popen=subprocess.Popen,
  recorder_executable=flight_recorder_executable, ...)``:
  ``start(bag_dir, output_log)``, ``handover(new_bag_dir, new_output_log, *,
  wait=True)``, ``stop(timeout_s=None)``, ``poll()`` each return the
  ``RecorderEvent`` list that happened (``poll`` also returns events of
  background stops); ``status() -> dict``; ``reindex(bag_dir) -> bool``.
  ``poll`` must be called periodically (about 1 Hz) to detect a dead recorder
  and restart it.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import os
from pathlib import Path
import re
import signal
import subprocess
from threading import Event, Lock, Thread
import time
from typing import Any, Callable

import yaml

from . import layout


PACKAGE_NAME = "iii_drone_supervision"
MANIFEST_DIRECTORY = ("config", "recording")

STORAGE = "mcap"
# Chunk compression at zstd's fastest level halves the bag for next to no
# CPU: measured against "fastwrite" (no chunks, no compression) and "none"
# (chunks with CRCs) on a replay of a 12-08 flight (docs/flight-data.md
# "Recorder cost"), the recorder's CPU is per message, not per byte.
STORAGE_PRESET_PROFILE = "zstd_fast"
MAX_BAG_DURATION_S = 3600
# How often the recorder looks for new topics: ros2 bag record's default.
# flight_recorder must be told (rosbag2's node parameter defaults to 1 ms).
# A slower look saved no measurable CPU on the events executor, and a topic
# that appears later (/mission/behavior_tree/powerline_waypoints sends one
# volatile message per mission) must be subscribed before it publishes.
TOPIC_POLLING_INTERVAL_MS = 100
DEFAULT_EXCLUDE_TOPIC_TYPES = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")
DEFAULT_EXCLUDE_REGEX = "(/compressed|/compressedDepth|/theora|/zstd)$"
QOS_OVERRIDES_FILE = "qos_overrides.yaml"
RECORDER_PARAMETERS_FILE = "recorder_parameters.yaml"
# iii_drone_core's recorder (lib/iii_drone_core/flight_recorder) and its node.
FLIGHT_RECORDER_PACKAGE = "iii_drone_core"
FLIGHT_RECORDER_EXECUTABLE = "flight_recorder"
FLIGHT_RECORDER_NODE = "/rosbag2_recorder"
# "ros2": record with ``ros2 bag record`` even where flight_recorder exists.
FLIGHT_RECORDER_ENV = "III_FLIGHT_RECORDER"

# PX4 input topics have publishers with mixed QoS (reliable/transient-local
# mode executors and tools next to best-effort/volatile nodes). ros2 bag
# adapts to the first publisher and refuses the incompatible ones; a
# best-effort, volatile subscription is compatible with all of them.
PX4_INPUT_TOPICS = (
    "/fmu/in/vehicle_command",
    "/fmu/in/vehicle_command_mode_executor",
    "/fmu/in/trajectory_setpoint",
    "/fmu/in/offboard_control_mode",
    "/fmu/in/config_overrides_request",
    "/fmu/in/mode_completed",
)

DEFAULT_STOP_TIMEOUT_S = 10.0
TERM_TIMEOUT_S = 2.0
# A recording that ran this long resets the restart back-off.
HEALTHY_RECORDING_S = 60.0
# How often the active bag is fsynced (what a power loss can cost).
SYNC_PERIOD_S = 5.0
# At a cut the old bag keeps recording this long after the new one started:
# a new ``ros2 bag record`` needs 1.6-2.6 s to discover and subscribe, and the
# seconds after a disarm (gripper, land state) must be in a bag (the 12-08
# flight review, R-8). The bags overlap instead of leaving a gap.
HANDOVER_OVERLAP_S = 5.0
# The overlap counts from the new recorder's first subscription, not from its
# launch: under load its start can take longer than the overlap, and the old
# bag must not stop before the new one records. Bounded, for a new recorder
# that never gets there (it is restarted on its own).
HANDOVER_START_TIMEOUT_S = 30.0

_SUBSCRIBED = re.compile(r"Subscribed to topic '([^']+)'")


class ManifestError(ValueError):
    pass


@dataclass(frozen=True)
class RecordingManifest:
    profile: str = ""
    topics: tuple[str, ...] = ()
    regex: str = ""
    all_topics: bool = False
    include_hidden_topics: bool = False
    exclude_regex: str = ""
    exclude_topic_types: tuple[str, ...] = DEFAULT_EXCLUDE_TOPIC_TYPES
    path: Path | None = None
    # {topic: type} that must flow and be recorded before the aircraft may arm
    # (the pre-arm recording gate, docs/flight-data.md "Recording health").
    required_topics: tuple[tuple[str, str], ...] = ()


def parse_manifest(document: Any, profile: str = "", path: Path | None = None) -> RecordingManifest:
    if not isinstance(document, dict):
        raise ManifestError("recording manifest must be a YAML mapping")
    topics_value = document.get("topics") or []
    if not isinstance(topics_value, list):
        raise ManifestError("recording manifest topics must be a list")
    topics: list[str] = []
    for topic in topics_value:
        name = str(topic)
        if not name.startswith("/"):
            raise ManifestError(f"recording manifest topic is not absolute: {name}")
        if name not in topics:
            topics.append(name)
    regex = str(document.get("regex") or "")
    exclude_regex = str(document.get("exclude_regex") or "")
    for label, pattern in (("regex", regex), ("exclude_regex", exclude_regex)):
        if pattern:
            try:
                re.compile(pattern)
            except re.error as error:
                raise ManifestError(f"recording manifest {label} is invalid: {error}") from error
    all_topics = bool(document.get("all_topics", False))
    if not all_topics and not topics and not regex:
        raise ManifestError("recording manifest records nothing: no topics, no regex and all_topics is false")
    if exclude_regex and not (all_topics or regex):
        # ros2 bag exits at once on exclusions of an explicit topic list.
        raise ManifestError("recording manifest exclude_regex needs all_topics or regex")
    required_value = document.get("required_topics") or {}
    if not isinstance(required_value, dict):
        raise ManifestError("recording manifest required_topics must map topics to their types")
    required = []
    for topic, type_name in required_value.items():
        if not str(topic).startswith("/") or str(type_name).count("/") != 2:
            raise ManifestError(f"recording manifest required topic is malformed: {topic}: {type_name}")
        required.append((str(topic), str(type_name)))
    return RecordingManifest(
        profile=profile,
        topics=tuple(topics),
        regex=regex,
        all_topics=all_topics,
        include_hidden_topics=bool(document.get("include_hidden_topics", False)),
        exclude_regex=exclude_regex,
        path=path,
        required_topics=tuple(required),
    )


# What every aircraft profile's bag must hold for a flight to be diagnosable
# from its record alone (docs/flight-record-diagnosability-audit-2026-12-12.md):
# the vehicle's state and PX4's mode, arming, failsafe and battery; the
# controller's reference, setpoint and maneuver state; the mission and Custom
# Operation status; arming holds; process and system health; parameters; and
# every log line. The ``all_topics`` manifests (real, hil, sim) record them all;
# ``opti_track`` lists them. tests/test_flight_data_recorder.py holds every
# manifest to it. High-rate PX4 internals (sensor_combined, actuator outputs)
# are in the ULog.
DIAGNOSTIC_TOPICS = (
    "/fmu/out/vehicle_odometry",
    "/fmu/out/vehicle_local_position",
    "/fmu/out/vehicle_status_v1",
    "/fmu/out/vehicle_land_detected",
    "/fmu/out/vehicle_control_mode",
    "/fmu/out/failsafe_flags",
    "/fmu/out/battery_status",
    "/fmu/out/estimator_status_flags",
    "/fmu/out/vehicle_command_ack",
    "/fmu/in/vehicle_command",
    "/fmu/in/trajectory_setpoint",
    "/control/maneuver_controller/reference",
    "/control/maneuver_controller/current_maneuver",
    "/control/maneuver_controller/maneuver_queue",
    "/control/maneuver_controller/combined_drone_awareness",
    "/control/maneuver_controller/fly_to_position/_action/status",
    "/mission/status",
    "/mission/custom_operation/mode_status",
    "/arming_authority/status",
    "/supervision/system_health",
    "/configuration/configuration_server/active_set",
    "/configuration/configuration_server/parameter_updates",
    "/parameter_events",
    "/rosout",
)


def records_topic(manifest: RecordingManifest, topic: str, topic_type: str = "") -> bool:
    """Whether a recording with this manifest records the topic (ros2 bag's selection rules)."""
    hidden = any(part.startswith("_") for part in topic.split("/") if part)
    if hidden and not manifest.include_hidden_topics:
        return False
    if topic_type and topic_type in manifest.exclude_topic_types:
        return False
    if manifest.all_topics:
        return not (manifest.exclude_regex and re.search(manifest.exclude_regex, topic))
    if manifest.regex:
        pattern = manifest.regex
        if manifest.topics:
            pattern = "^(" + "|".join(re.escape(name) for name in manifest.topics) + ")$|" + manifest.regex
        if not re.search(pattern, topic):
            return False
        return not (manifest.exclude_regex and re.search(manifest.exclude_regex, topic))
    return topic in manifest.topics


def _source_manifest_directory() -> Path:
    # <package>/iii_drone_supervision/flight_data/recorder.py -> <package>/config/recording
    return Path(__file__).resolve().parents[2].joinpath(*MANIFEST_DIRECTORY)


def _installed_manifest_directory() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory(PACKAGE_NAME)).joinpath(*MANIFEST_DIRECTORY)
    except Exception:  # silent: not installed in this environment; the fallback stands in
        return None


def manifest_path(profile: str) -> Path | None:
    if not profile or "/" in profile or profile in (".", ".."):
        return None
    for directory in (_installed_manifest_directory(), _source_manifest_directory()):
        if directory is None:
            continue
        candidate = directory / f"{profile}.yaml"
        if candidate.is_file():
            return candidate
    return None


def load_manifest(profile: str) -> RecordingManifest:
    path = manifest_path(profile)
    if path is None:
        raise ManifestError(f"no recording manifest for profile '{profile}'")
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ManifestError(f"cannot read recording manifest {path}: {error}") from error
    try:
        return parse_manifest(document, profile, path)
    except ManifestError as error:
        raise ManifestError(f"{path}: {error}") from error


def fallback_manifest(profile: str = "") -> RecordingManifest:
    """Record rather than not at all: every topic but images."""
    return RecordingManifest(
        profile=profile,
        all_topics=True,
        include_hidden_topics=True,
        exclude_regex=DEFAULT_EXCLUDE_REGEX,
    )


def load_manifest_or_fallback(profile: str) -> tuple[RecordingManifest, str | None]:
    try:
        return load_manifest(profile), None
    except ManifestError as error:
        return fallback_manifest(profile), f"{error}; recording every topic but images"


def topic_selection_arguments(manifest: RecordingManifest) -> list[str]:
    if manifest.all_topics:
        arguments = ["--all-topics"]
        if manifest.exclude_topic_types:
            arguments += ["--exclude-topic-types", *manifest.exclude_topic_types]
        if manifest.exclude_regex:
            arguments += ["--exclude-regex", manifest.exclude_regex]
        return arguments
    if manifest.regex:
        pattern = manifest.regex
        if manifest.topics:
            listed = "|".join(re.escape(topic) for topic in manifest.topics)
            pattern = f"^({listed})$|{manifest.regex}"
        arguments = ["--regex", pattern]
        if manifest.exclude_regex:
            arguments += ["--exclude-regex", manifest.exclude_regex]
        return arguments
    return ["--topics", *manifest.topics]


def qos_overrides_yaml(manifest: RecordingManifest) -> str:
    """YAML for ``--qos-profile-overrides-path``; "" when nothing needs one."""
    if manifest.all_topics or manifest.regex:
        candidates = list(PX4_INPUT_TOPICS)
        candidates += [topic for topic in manifest.topics if topic not in candidates]
    else:
        candidates = list(manifest.topics)
    text = ""
    for topic in candidates:
        if not topic.startswith("/fmu/in/") or f"{topic}:\n" in text:
            continue
        # Every key of a profile: flight_recorder (rosbag2's parameter path)
        # refuses a profile with one missing; ros2 bag record reads them too.
        # A zero duration is the middleware default (no deadline, lifespan or
        # lease).
        text += (
            f"{topic}:\n"
            "  history: keep_last\n"
            "  depth: 100\n"
            "  reliability: best_effort\n"
            "  durability: volatile\n"
            "  deadline: {sec: 0, nsec: 0}\n"
            "  lifespan: {sec: 0, nsec: 0}\n"
            "  liveliness: automatic\n"
            "  liveliness_lease_duration: {sec: 0, nsec: 0}\n"
            "  avoid_ros_namespace_conventions: false\n"
        )
    return text


def build_record_command(
    manifest: RecordingManifest,
    bag_dir: Path,
    qos_overrides_path: Path | None = None,
) -> list[str]:
    command = [
        "ros2", "bag", "record",
        "--storage", STORAGE,
        "--storage-preset-profile", STORAGE_PRESET_PROFILE,
        "--max-bag-duration", str(MAX_BAG_DURATION_S),
        "--polling-interval", str(TOPIC_POLLING_INTERVAL_MS),
        *topic_selection_arguments(manifest),
    ]
    if manifest.include_hidden_topics:
        command.append("--include-hidden-topics")
    if qos_overrides_path is not None:
        command += ["--qos-profile-overrides-path", str(qos_overrides_path)]
    command += ["--output", str(bag_dir)]
    return command


def flight_recorder_executable(environ: dict[str, str] | None = None) -> str | None:
    """iii_drone_core's installed ``flight_recorder``; None: use ``ros2 bag record``."""
    environ = os.environ if environ is None else environ
    if environ.get(FLIGHT_RECORDER_ENV, "").strip().lower() == "ros2":
        return None
    try:
        from ament_index_python.packages import get_package_prefix

        prefix = Path(get_package_prefix(FLIGHT_RECORDER_PACKAGE))
    except Exception:  # silent: not installed in this environment; the fallback stands in
        return None
    candidate = prefix / "lib" / FLIGHT_RECORDER_PACKAGE / FLIGHT_RECORDER_EXECUTABLE
    if candidate.is_file() and os.access(candidate, os.X_OK):
        return str(candidate)
    return None


def recorder_parameters_yaml(
    manifest: RecordingManifest,
    bag_dir: Path,
    qos_overrides_path: Path | None = None,
) -> str:
    """flight_recorder's parameters: the settings of ``build_record_command``."""
    record: dict[str, Any] = {
        "include_hidden_topics": manifest.include_hidden_topics,
        "disable_keyboard_controls": True,
        "topic_polling_interval": {
            "sec": TOPIC_POLLING_INTERVAL_MS // 1000,
            "nsec": (TOPIC_POLLING_INTERVAL_MS % 1000) * 1_000_000,
        },
    }
    # The same selection as topic_selection_arguments.
    if manifest.all_topics:
        record["all_topics"] = True
        if manifest.exclude_topic_types:
            record["exclude_topic_types"] = list(manifest.exclude_topic_types)
        if manifest.exclude_regex:
            record["exclude_regex"] = manifest.exclude_regex
    elif manifest.regex:
        pattern = manifest.regex
        if manifest.topics:
            listed = "|".join(re.escape(topic) for topic in manifest.topics)
            pattern = f"^({listed})$|{manifest.regex}"
        record["regex"] = pattern
        if manifest.exclude_regex:
            record["exclude_regex"] = manifest.exclude_regex
    else:
        record["topics"] = list(manifest.topics)
    if qos_overrides_path is not None:
        record["qos_profile_overrides_path"] = str(qos_overrides_path)
    storage = {
        "uri": str(bag_dir),
        "storage_id": STORAGE,
        "storage_preset_profile": STORAGE_PRESET_PROFILE,
        "max_bagfile_duration": MAX_BAG_DURATION_S,
    }
    document = {FLIGHT_RECORDER_NODE: {"ros__parameters": {"record": record, "storage": storage}}}
    return yaml.safe_dump(document, sort_keys=False)


def build_flight_recorder_command(executable: str, parameters_path: Path) -> list[str]:
    # Its console output (output.log) keeps every "Subscribed to topic" line,
    # which the recording health reads (_read_topics); /rosout does not: about
    # 150 lines at each recording start were 20-35 % of a flight's /rosout,
    # and metadata.yaml lists the topics.
    return [executable, "--ros-args", "--params-file", str(parameters_path), "--disable-rosout-logs"]


def restart_backoff_s(failures: int) -> float:
    """Delay after the n-th consecutive unexpected exit: 1, 2, 4, 8, 10 s."""
    exponent = min(max(failures, 1) - 1, 4)
    return float(min(1 << exponent, 10))


def _directory_size(path: Path) -> int:
    size = 0
    for directory, _, names in os.walk(path):
        for name in names:
            try:
                size += os.lstat(os.path.join(directory, name)).st_size
            except OSError:
                continue
    return size


def _subscribed(recording: "_Recording") -> bool:
    """The recorder has subscribed to a topic (its output since its start says so)."""
    if recording.topics:
        return True
    try:
        with recording.output_log.open("rb") as stream:
            stream.seek(recording.log_offset)
            return b"Subscribed to topic" in stream.read()
    except OSError:  # silent: not written yet
        return False


def _storage_files(bag_dir: Path) -> list[Path]:
    try:
        return [entry for entry in Path(bag_dir).iterdir() if entry.suffix in (".mcap", ".db3")]
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []


def _has_bag_files(bag_dir: Path) -> bool:
    """Any storage file with data (an empty one, cut by a power loss, holds nothing to reindex)."""
    for entry in _storage_files(bag_dir):
        try:
            if entry.stat().st_size > 0:
                return True
        except OSError:
            continue
    return False


def _needs_metadata(bag_dir: Path) -> bool:
    """No ``metadata.yaml``, or an empty one (written but not synced before a power loss)."""
    try:
        return (Path(bag_dir) / "metadata.yaml").stat().st_size == 0
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return True


def sync_bag(bag_dir: Path) -> None:
    """fsync every file of a bag, then the folder."""
    try:
        entries = [entry for entry in Path(bag_dir).iterdir() if entry.is_file()]
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return
    for entry in entries:
        try:
            descriptor = os.open(str(entry), os.O_RDONLY)
        except OSError:
            continue
        try:
            os.fsync(descriptor)
        except OSError:  # silent: teardown or cleanup, best effort
            pass
        finally:
            os.close(descriptor)
    layout.fsync_directory(Path(bag_dir))


def bag_directories(flight_dir: Path) -> list[Path]:
    """``rosbag``, ``rosbag_2``, ... of a flight, in order."""
    base = layout.ROSBAG_DIRECTORY
    found = []
    try:
        entries = list(Path(flight_dir).iterdir())
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return []
    for entry in entries:
        if entry.is_dir() and (entry.name == base or re.fullmatch(rf"{base}_\d+", entry.name)):
            found.append(entry)
    return sorted(found, key=lambda entry: int(entry.name.rpartition("_")[2]) if "_" in entry.name else 1)


def bags_size(flight_dir: Path) -> int:
    """Bytes in every bag folder of the flight."""
    return sum(_directory_size(bag) for bag in bag_directories(flight_dir))


def bags_needing_reindex(flight_dir: Path) -> list[Path]:
    """The flight's bags with recorded data but no usable ``metadata.yaml``."""
    return [bag for bag in bag_directories(flight_dir) if _needs_metadata(bag) and _has_bag_files(bag)]


def reindex_bag(bag_dir: Path, *, run: Callable[..., Any] = subprocess.run, timeout_s: float = 900.0) -> bool:
    """``ros2 bag reindex`` a bag without a usable ``metadata.yaml``; True when rebuilt.

    Empty leftovers of a power loss (``metadata.yaml``, storage files) are
    deleted first: they hold nothing, and reindex fails on them.
    """
    bag_dir = Path(bag_dir)
    if not _needs_metadata(bag_dir) or not _has_bag_files(bag_dir):
        return False
    for entry in [bag_dir / "metadata.yaml", *_storage_files(bag_dir)]:
        try:
            if entry.stat().st_size == 0:
                entry.unlink()
        except OSError:
            continue
    try:
        result = run(
            ["ros2", "bag", "reindex", str(bag_dir), "-s", STORAGE],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):  # silent: absent or unreadable; the fallback stands in
        return False
    return result.returncode == 0


def next_free_bag_dir(bag_dir: Path) -> Path:
    """``bag_dir`` itself when free, else the next free ``<name>_2``, ``_3``..."""
    bag_dir = Path(bag_dir)
    if not bag_dir.exists():
        return bag_dir
    base = re.sub(r"_\d+$", "", bag_dir.name)
    suffix = 2
    while (bag_dir.parent / f"{base}_{suffix}").exists():
        suffix += 1
    return bag_dir.parent / f"{base}_{suffix}"


def _exit_description(returncode: int | None) -> str:
    if returncode is None:
        return "ended"
    if returncode < 0:
        return f"was killed by signal {-returncode}"
    return f"exited with status {returncode}"


@dataclass(frozen=True)
class RecorderEvent:
    name: str
    bag_dir: Path
    fields: dict[str, Any] = field(default_factory=dict)


@dataclass
class _Recording:
    process: Any
    bag_dir: Path
    output_log: Path
    log_stream: Any
    started_at: datetime
    started_mono: float
    log_offset: int
    topics: set[str] = field(default_factory=set)
    synced_mono: float = 0.0


def _default_spawn(function: Callable[..., Any], *args: Any) -> None:
    Thread(target=function, args=args, daemon=True).start()


class BagRecorder:
    def __init__(
        self,
        manifest: RecordingManifest,
        *,
        clock: Callable[[], float] = time.monotonic,
        popen: Callable[..., Any] = subprocess.Popen,
        killpg: Callable[[int, int], None] = os.killpg,
        run: Callable[..., Any] = subprocess.run,
        wall_clock: Callable[[], datetime] = lambda: datetime.now(timezone.utc),
        spawn: Callable[..., None] = _default_spawn,
        environment: dict[str, str] | None = None,
        stop_timeout_s: float = DEFAULT_STOP_TIMEOUT_S,
        term_timeout_s: float = TERM_TIMEOUT_S,
        healthy_after_s: float = HEALTHY_RECORDING_S,
        sync_period_s: float = SYNC_PERIOD_S,
        sync: Callable[[Path], None] = sync_bag,
        handover_overlap_s: float = HANDOVER_OVERLAP_S,
        recorder_executable: Callable[[], str | None] | None = None,
    ):
        self.manifest = manifest
        # Looked up at every launch: a deployment can add or replace it.
        self._recorder_executable = recorder_executable or (
            lambda: flight_recorder_executable(environment if environment is not None else os.environ)
        )
        self._recorder_name = ""
        self._clock = clock
        self._popen = popen
        self._killpg = killpg
        self._run = run
        self._wall_clock = wall_clock
        self._spawn = spawn
        self._environment = environment
        self._stop_timeout_s = stop_timeout_s
        self._term_timeout_s = term_timeout_s
        self._healthy_after_s = healthy_after_s
        self._sync_period_s = sync_period_s
        self._sync = sync
        self._handover_overlap_s = handover_overlap_s
        # Set by stop(): the overlap of a background stop ends at once.
        self._overlap_wait = Event()
        self._lock = Lock()
        self._active: _Recording | None = None
        # Where recording should go while it is wanted: the flight's bag base
        # folder and the recorder's output log.
        self._wanted: tuple[Path, Path] | None = None
        self._restart_at: float | None = None
        self._failures = 0
        self._error = ""
        self._pending: list[RecorderEvent] = []
        self._closing: list[Thread] = []
        self._closing_count = 0

    # -- process handling -------------------------------------------------

    def _launch(self, bag_dir: Path, output_log: Path, *, restart: bool) -> list[RecorderEvent]:
        bag_dir = next_free_bag_dir(bag_dir)
        events: list[RecorderEvent] = []
        try:
            bag_dir.parent.mkdir(parents=True, exist_ok=True)
            output_log.parent.mkdir(parents=True, exist_ok=True)
            overrides = qos_overrides_yaml(self.manifest)
            overrides_path = None
            if overrides:
                overrides_path = output_log.parent / QOS_OVERRIDES_FILE
                layout.write_atomically(overrides_path, overrides)
            executable = self._recorder_executable()
            if executable:
                parameters_path = output_log.parent / RECORDER_PARAMETERS_FILE
                layout.write_atomically(
                    parameters_path, recorder_parameters_yaml(self.manifest, bag_dir, overrides_path)
                )
                command = build_flight_recorder_command(executable, parameters_path)
                recorder_name = FLIGHT_RECORDER_EXECUTABLE
            else:
                command = build_record_command(self.manifest, bag_dir, overrides_path)
                recorder_name = "ros2 bag record"
            log_stream = output_log.open("ab")
            log_offset = log_stream.tell()
        except OSError as error:
            return self._launch_failed(bag_dir, f"cannot prepare the recording: {error}")
        try:
            process = self._popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log_stream,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                env=self._environment,
            )
        except (OSError, subprocess.SubprocessError) as error:
            log_stream.close()
            return self._launch_failed(bag_dir, f"cannot start {recorder_name}: {error}")
        self._recorder_name = recorder_name
        self._active = _Recording(
            process=process,
            bag_dir=bag_dir,
            output_log=output_log,
            log_stream=log_stream,
            started_at=self._wall_clock(),
            started_mono=self._clock(),
            log_offset=log_offset,
            synced_mono=self._clock(),
        )
        self._restart_at = None
        fields: dict[str, Any] = {"bag": bag_dir.name}
        if restart:
            fields["restart"] = True
        events.append(RecorderEvent("recording_started", bag_dir, fields))
        return events

    def _launch_failed(self, bag_dir: Path, message: str) -> list[RecorderEvent]:
        self._failures += 1
        self._error = message
        self._restart_at = self._clock() + restart_backoff_s(self._failures)
        return [RecorderEvent("recording_stopped", bag_dir, {"bag": bag_dir.name, "error": message})]

    def _signal(self, recording: _Recording, signum: int) -> None:
        try:
            self._killpg(recording.process.pid, signum)
        except (ProcessLookupError, PermissionError, OSError):  # silent: the process is already gone
            pass

    def _stop_recording(self, recording: _Recording, timeout_s: float) -> RecorderEvent:
        """SIGINT (ros2 bag finalizes), then SIGTERM, then SIGKILL."""
        error = ""
        process = recording.process
        if process.poll() is None:
            self._signal(recording, signal.SIGINT)
            try:
                process.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                error = f"ros2 bag did not stop within {timeout_s:g} s of SIGINT; sent SIGTERM"
                self._signal(recording, signal.SIGTERM)
                try:
                    process.wait(timeout=self._term_timeout_s)
                except subprocess.TimeoutExpired:
                    error = "ros2 bag ignored SIGINT and SIGTERM; killed it"
                    self._signal(recording, signal.SIGKILL)
                    try:
                        process.wait(timeout=self._term_timeout_s)
                    except subprocess.TimeoutExpired:
                        error += " (it has not exited yet)"
        try:
            recording.log_stream.close()
        except OSError:  # silent: teardown or cleanup, best effort
            pass
        self._read_topics(recording)
        self._sync(recording.bag_dir)
        if _needs_metadata(recording.bag_dir) and _has_bag_files(recording.bag_dir):
            self._spawn(self.reindex, recording.bag_dir)
        fields: dict[str, Any] = {"bag": recording.bag_dir.name}
        if error:
            fields["error"] = error
        return RecorderEvent("recording_stopped", recording.bag_dir, fields)

    def _stop_in_background(self, recording: _Recording, timeout_s: float, *, overlap_s: float = 0.0,
                            successor: _Recording | None = None) -> None:
        def stop() -> None:
            if overlap_s > 0:
                if successor is not None:
                    deadline = time.monotonic() + HANDOVER_START_TIMEOUT_S
                    while (not self._overlap_wait.is_set() and time.monotonic() < deadline
                           and successor.process.poll() is None and not _subscribed(successor)):
                        self._overlap_wait.wait(0.1)
                self._overlap_wait.wait(overlap_s)
            event = self._stop_recording(recording, timeout_s)
            with self._lock:
                self._pending.append(event)
                self._closing_count -= 1

        self._closing_count += 1
        thread = Thread(target=stop, daemon=True)
        self._closing.append(thread)
        thread.start()

    def _read_topics(self, recording: _Recording) -> None:
        """Topics ros2 bag subscribed to, from its output since the start."""
        try:
            with recording.output_log.open("rb") as stream:
                stream.seek(recording.log_offset)
                chunk = stream.read()
        except OSError:  # silent: absent or unreadable; the fallback stands in
            return
        last_newline = chunk.rfind(b"\n")
        if last_newline < 0:
            return
        recording.log_offset += last_newline + 1
        for match in _SUBSCRIBED.finditer(chunk[: last_newline + 1].decode("utf-8", errors="replace")):
            recording.topics.add(match.group(1))

    # -- public -----------------------------------------------------------

    def start(self, bag_dir: Path, output_log: Path) -> list[RecorderEvent]:
        """Record into ``bag_dir`` (the next free sibling if it exists)."""
        self._overlap_wait.clear()
        with self._lock:
            if self._active is not None:
                raise RuntimeError("a recording is already active; use handover()")
            self._wanted = (Path(bag_dir), Path(output_log))
            self._failures = 0
            self._error = ""
            return self._launch(Path(bag_dir), Path(output_log), restart=False)

    def handover(self, new_bag_dir: Path, new_output_log: Path, *, wait: bool = True) -> list[RecorderEvent]:
        """Start the new bag, then stop the old one (no unrecorded gap).

        ``wait=False`` stops the old recording in a background thread; its
        ``recording_stopped`` event is returned by a later ``poll()``.
        """
        self._overlap_wait.clear()
        with self._lock:
            old = self._active
            self._active = None
            self._wanted = (Path(new_bag_dir), Path(new_output_log))
            self._failures = 0
            self._error = ""
            events = self._launch(Path(new_bag_dir), Path(new_output_log), restart=False)
            if old is not None and not wait:
                self._stop_in_background(old, self._stop_timeout_s, overlap_s=self._handover_overlap_s,
                                         successor=self._active)
        if old is not None and wait:
            events.append(self._stop_recording(old, self._stop_timeout_s))
        return events

    def stop(self, timeout_s: float | None = None) -> list[RecorderEvent]:
        """Stop recording (blocking) and wait for background stops."""
        timeout = self._stop_timeout_s if timeout_s is None else timeout_s
        with self._lock:
            recording = self._active
            self._active = None
            self._wanted = None
            self._restart_at = None
        events = []
        self._overlap_wait.set()
        if recording is not None:
            events.append(self._stop_recording(recording, timeout))
        for thread in list(self._closing):
            thread.join(timeout + self._term_timeout_s * 2 + 1.0)
        with self._lock:
            self._closing = [thread for thread in self._closing if thread.is_alive()]
            events = self._pending + events
            self._pending = []
        return events

    def poll(self) -> list[RecorderEvent]:
        """Detect an unexpected exit, restart when the back-off has passed,
        fsync the active bag every ``sync_period_s``."""
        to_sync: Path | None = None
        events = self._poll_locked()
        with self._lock:
            recording = self._active
            if recording is not None and self._clock() - recording.synced_mono >= self._sync_period_s:
                recording.synced_mono = self._clock()
                to_sync = recording.bag_dir
        if to_sync is not None:
            self._sync(to_sync)
        return events

    def _poll_locked(self) -> list[RecorderEvent]:
        with self._lock:
            events = self._pending
            self._pending = []
            self._closing = [thread for thread in self._closing if thread.is_alive()]
            recording = self._active
            if recording is not None:
                self._read_topics(recording)
                returncode = recording.process.poll()
                if returncode is not None:
                    self._active = None
                    try:
                        recording.log_stream.close()
                    except OSError:  # silent: teardown or cleanup, best effort
                        pass
                    ran = self._clock() - recording.started_mono
                    self._failures = 1 if ran >= self._healthy_after_s else self._failures + 1
                    delay = restart_backoff_s(self._failures)
                    self._restart_at = self._clock() + delay
                    self._error = (
                        f"ros2 bag {_exit_description(returncode)} while recording "
                        f"{recording.bag_dir} (see {recording.output_log}); restarting in {delay:g} s"
                    )
                    events.append(RecorderEvent(
                        "recording_stopped", recording.bag_dir,
                        {"bag": recording.bag_dir.name, "error": self._error},
                    ))
                    self._sync(recording.bag_dir)
                    if _needs_metadata(recording.bag_dir) and _has_bag_files(recording.bag_dir):
                        self._spawn(self.reindex, recording.bag_dir)
            elif (
                self._wanted is not None
                and self._restart_at is not None
                and self._clock() >= self._restart_at
            ):
                bag_dir, output_log = self._wanted
                events += self._launch(bag_dir, output_log, restart=True)
            return events

    def status(self) -> dict[str, Any]:
        with self._lock:
            recording = self._active
            if recording is not None:
                self._read_topics(recording)
            restart_in = None
            if recording is None and self._restart_at is not None:
                restart_in = max(0.0, round(self._restart_at - self._clock(), 1))
            return {
                "active": recording is not None,
                "pid": recording.process.pid if recording is not None else None,
                "bag_dir": str(recording.bag_dir) if recording is not None else None,
                "size_bytes": _directory_size(recording.bag_dir) if recording is not None else 0,
                "topic_count": len(recording.topics) if recording is not None else 0,
                "started_at": layout.iso8601(recording.started_at) if recording is not None else None,
                "error": self._error or None,
                "restart_in_s": restart_in,
                "failures": self._failures,
                "closing": self._closing_count,
                "manifest": self.manifest.profile,
                "manifest_path": str(self.manifest.path) if self.manifest.path else None,
                # flight_recorder, or ros2 bag record where it is not installed.
                "recorder": self._recorder_name or None,
            }

    def subscribed_topics(self) -> set[str]:
        """The topics the active recording subscribed to (empty when none runs)."""
        with self._lock:
            recording = self._active
            if recording is None:
                return set()
            self._read_topics(recording)
            return set(recording.topics)

    def reindex(self, bag_dir: Path) -> bool:
        return reindex_bag(Path(bag_dir), run=self._run)
