"""What each flight's processes ran with (docs/flight-data.md "Runtime").

The software (``software`` in flight.yaml) says which code was installed; it
does not say how the processes were started. On 2026-12-11 the charger/gripper
driver on an integration clone ran at 95 % of a core because the system
daemon had been started before a setup change: it still handed every process
the Python debugger ports and launched the driver without the coarse clock
remap. Nothing in the flight record showed it; an agent found it by
inspecting the live processes. A real aircraft's record must show the same
fault on its own, so every flight now records:

- ``runtime`` in flight.yaml (``daemon_runtime``): the system daemon's pid,
  start, setup drift (``setup_drift.SetupFingerprint``: whether the env files,
  ``setup/`` and its loaded code still match its start), its environment
  (``filter_environment``) and the node log levels that environment gives
  (``log_levels``: a node whose ``<NODE>_LOG_LEVEL`` is unset logs at
  ``info``);
- ``processes.jsonl``: one line per process snapshot (``process_snapshot``),
  at every flight open for every process III runs and a few seconds after
  each process start or respawn: the root process and its descendants, each
  with its command line and environment. A descendant's environment is
  written only where it differs from its parent's.

Only allow-listed variables are recorded (``ENV_PREFIXES``, ``ENV_SUFFIXES``,
``ENV_NAMES``), never one whose name looks like a secret (``SECRET_MARKERS``),
so no credential reaches a record that is copied to the ground computer. A
command line argument that follows an option naming a secret is masked the
same way.

Cost: reading ``/proc/<pid>/{cmdline,environ}`` of the 30-60 processes
of a booted stack and one scan of ``/proc/*/stat`` for their descendants, a
few milliseconds at each flight open and process start, nothing in between.
"""

from __future__ import annotations

from datetime import datetime, timezone
import os
from pathlib import Path
from typing import Any, Iterable, Mapping

PROCESSES_FILE = "processes.jsonl"
ENV_PREFIXES = ("III_", "ROS_", "RMW_", "FASTDDS_", "FASTRTPS_", "CYCLONEDDS_", "GZ_", "PX4_", "COLCON_")
ENV_SUFFIXES = ("_LOG_LEVEL", "_DEBUG_PORT")
ENV_NAMES = (
    "SIMULATION", "CONFIG_BASE_DIR", "WORKSPACE_DIR", "PYTHONUNBUFFERED", "PYTHONPATH", "AMENT_PREFIX_PATH",
    "LD_PRELOAD", "RCUTILS_LOGGING_BUFFERED_STREAM", "RCUTILS_CONSOLE_OUTPUT_FORMAT", "OMP_NUM_THREADS",
    "MAKEFLAGS", "HOSTNAME", "USER",
)
SECRET_MARKERS = ("TOKEN", "SECRET", "PASSWORD", "PASSWD", "CREDENTIAL", "PRIVATE_KEY", "API_KEY", "AUTH_KEY")
MASK = "<masked>"
# Long values (PYTHONPATH, AMENT_PREFIX_PATH) are kept whole up to this length.
MAX_VALUE_CHARS = 4096
MAX_ARGV_CHARS = 4096
MAX_DESCENDANTS = 24
LOG_LEVEL_SUFFIX = "_LOG_LEVEL"
DEFAULT_LOG_LEVEL = "info"


def _secret(name: str) -> bool:
    upper = name.upper()
    return any(marker in upper for marker in SECRET_MARKERS)


def _wanted(name: str) -> bool:
    return name in ENV_NAMES or name.startswith(ENV_PREFIXES) or name.endswith(ENV_SUFFIXES)


def filter_environment(environ: Mapping[str, str]) -> dict[str, str]:
    """The allow-listed variables, secrets left out, long values cut."""
    kept: dict[str, str] = {}
    for name in sorted(environ):
        if not _wanted(name) or _secret(name):
            continue
        value = str(environ[name])
        kept[name] = value if len(value) <= MAX_VALUE_CHARS else value[:MAX_VALUE_CHARS] + "..."
    return kept


def log_levels(environ: Mapping[str, str]) -> dict[str, str]:
    """``{node: level}`` from ``<NODE>_LOG_LEVEL`` (``maneuver_controller: debug``)."""
    return {
        name[: -len(LOG_LEVEL_SUFFIX)].lower(): str(value).lower()
        for name, value in sorted(environ.items())
        if name.endswith(LOG_LEVEL_SUFFIX) and value
    }


def mask_argv(argv: Iterable[str]) -> list[str]:
    """The command line with the value after a secret-naming option masked."""
    masked: list[str] = []
    hide_next = False
    total = 0
    for arg in argv:
        if hide_next:
            arg, hide_next = MASK, False
        elif "=" in arg and _secret(arg.split("=", 1)[0]):
            arg = arg.split("=", 1)[0] + "=" + MASK
        elif arg.startswith("-") and _secret(arg):
            hide_next = True
        total += len(arg)
        if total > MAX_ARGV_CHARS:
            masked.append("...")
            break
        masked.append(arg)
    return masked


def _read_bytes(path: Path) -> bytes | None:
    try:
        return path.read_bytes()
    except OSError:  # silent: the process ended or is not ours; the snapshot says unreadable
        return None


def read_argv(pid: int, proc_root: Path = Path("/proc")) -> list[str] | None:
    raw = _read_bytes(Path(proc_root) / str(pid) / "cmdline")
    if raw is None:
        return None
    return [part.decode("utf-8", errors="replace") for part in raw.split(b"\0") if part]


def read_environ(pid: int, proc_root: Path = Path("/proc")) -> dict[str, str] | None:
    raw = _read_bytes(Path(proc_root) / str(pid) / "environ")
    if raw is None:
        return None
    environ: dict[str, str] = {}
    for part in raw.split(b"\0"):
        if b"=" in part:
            name, _, value = part.decode("utf-8", errors="replace").partition("=")
            environ[name] = value
    return environ


def parent_map(proc_root: Path = Path("/proc")) -> dict[int, list[int]]:
    """``{parent pid: [child pids]}`` from one scan of ``/proc/*/stat``."""
    children: dict[int, list[int]] = {}
    try:
        entries = list(Path(proc_root).iterdir())
    except OSError:  # silent: no /proc; no descendants
        return children
    for entry in entries:
        if not entry.name.isdigit():
            continue
        raw = _read_bytes(entry / "stat")
        if raw is None:
            continue
        text = raw.decode("ascii", errors="replace")
        fields = text[text.rfind(")") + 2:].split()
        if len(fields) < 2:
            continue
        try:
            children.setdefault(int(fields[1]), []).append(int(entry.name))
        except ValueError:  # silent: a malformed stat line; that process is skipped
            continue
    return children


def descendants(pid: int, children: Mapping[int, list[int]], limit: int = MAX_DESCENDANTS) -> list[int]:
    found: list[int] = []
    queue = sorted(children.get(pid, ()))
    while queue and len(found) < limit:
        current = queue.pop(0)
        found.append(current)
        queue.extend(sorted(children.get(current, ())))
    return found


def _process_entry(pid: int, proc_root: Path, parent_env: Mapping[str, str] | None) -> dict[str, Any]:
    argv = read_argv(pid, proc_root)
    environ = read_environ(pid, proc_root)
    entry: dict[str, Any] = {"pid": pid}
    if argv is None:
        entry["unreadable"] = True
        return entry
    entry["argv"] = mask_argv(argv)
    if environ is not None:
        kept = filter_environment(environ)
        if parent_env is None:
            entry["env"] = kept
        else:
            changed = {name: value for name, value in kept.items() if parent_env.get(name) != value}
            removed = sorted(name for name in parent_env if name not in kept)
            if changed:
                entry["env_changed"] = changed
            if removed:
                entry["env_removed"] = removed
        entry["_env"] = kept
    return entry


def process_snapshot(
    name: str,
    pid: int,
    *,
    reason: str,
    proc_root: Path = Path("/proc"),
    children: Mapping[int, list[int]] | None = None,
    now: datetime | None = None,
) -> dict[str, Any]:
    """One ``processes.jsonl`` line: the process, its descendants, their command lines and environments."""
    proc_root = Path(proc_root)
    children = parent_map(proc_root) if children is None else children
    root = _process_entry(int(pid), proc_root, None)
    root_env = root.pop("_env", None)
    snapshot: dict[str, Any] = {
        "t": (now or datetime.now(timezone.utc)).astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z",
        "name": name,
        "reason": reason,
        **root,
    }
    envs: dict[int, Mapping[str, str] | None] = {int(pid): root_env}
    found = descendants(int(pid), children)
    entries = []
    parents = {child: parent for parent, kids in children.items() for child in kids}
    for child in found:
        parent_env = envs.get(parents.get(child, int(pid)), root_env) or {}
        entry = _process_entry(child, proc_root, parent_env)
        envs[child] = entry.pop("_env", None)
        entries.append(entry)
    if entries:
        snapshot["descendants"] = entries
    if len(found) >= MAX_DESCENDANTS:
        snapshot["descendants_truncated"] = True
    return snapshot


def daemon_runtime(
    environ: Mapping[str, str],
    *,
    setup_drift: Mapping[str, Any] | None = None,
    pid: int | None = None,
) -> dict[str, Any]:
    """flight.yaml ``runtime``: the system daemon's start, setup drift, environment and node log levels."""
    runtime: dict[str, Any] = {"daemon": {"pid": int(pid if pid is not None else os.getpid())}}
    drift = dict(setup_drift or {})
    if drift:
        if drift.get("started_at"):
            runtime["daemon"]["started_at"] = drift.get("started_at")
        runtime["setup_drift"] = {
            key: drift[key] for key in ("state", "detail", "changed") if key in drift and drift[key] not in (None, [])
        }
    kept = filter_environment(environ)
    runtime["environment"] = kept
    runtime["log_levels"] = log_levels(kept)
    runtime["log_level_default"] = DEFAULT_LOG_LEVEL
    debug_ports = sorted(name for name in kept if name.endswith("_DEBUG_PORT"))
    if debug_ports:
        runtime["debug_ports"] = debug_ports
    return runtime
