"""Every process III launches carries its runtime's marker; nothing marked
outlives a shutdown.

SIM 2026-12-10: the ``tf`` and ``sim_assets`` wrappers ended on an exception
while their wrapped launches (``ros2 launch ... tf_sim.launch.py`` and
``sim_assets.launch.py``, each in a session of its own) kept running. The
respawned wrappers started a second pair, ``iii system shutdown`` stopped only
the processes it tracked, and the next boot ran two ``/clock`` bridges: TF
time jumps, aborted moves and a load of several hundred.

The system manager puts ``III_SUPERVISED_RUNTIME`` (the runtime directory) and
``III_SUPERVISED_ENTITY`` (the entity or service) into the environment of every
entity and service it launches; children inherit them, and a managed process
also gets ``III_SUPERVISED_WRAPPER_PID`` (its wrapper). The sweep finds every
process of this runtime from ``/proc/<pid>/environ``, whoever launched it and
whether or not anything still tracks it.
"""

from __future__ import annotations

import os
import signal
import time
from pathlib import Path

RUNTIME_ENV = "III_SUPERVISED_RUNTIME"
ENTITY_ENV = "III_SUPERVISED_ENTITY"
WRAPPER_PID_ENV = "III_SUPERVISED_WRAPPER_PID"


def supervised_environment(runtime_token: str, entity_id: str) -> dict[str, str]:
    """The marker of one launched entity or service."""
    return {RUNTIME_ENV: runtime_token, ENTITY_ENV: entity_id}


def _read_environ(pid: int) -> dict[str, str] | None:
    try:
        raw = Path(f"/proc/{pid}/environ").read_bytes()
    except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):  # silent: gone or not ours
        return None
    environ: dict[str, str] = {}
    for item in raw.split(b"\0"):
        key, sep, value = item.partition(b"=")
        if sep:
            environ[key.decode(errors="replace")] = value.decode(errors="replace")
    return environ


def _is_zombie(pid: int) -> bool:
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    except (FileNotFoundError, ProcessLookupError, PermissionError, OSError, IndexError):  # silent: gone
        return True
    return bool(fields) and fields[0] == "Z"


def _cmdline(pid: int) -> str:
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
    except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):  # silent: gone
        return ""


def _protected_pids() -> set[int]:
    """This process and its ancestors: never swept."""
    protected = set()
    pid = os.getpid()
    while pid > 1 and pid not in protected:
        protected.add(pid)
        try:
            fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
            pid = int(fields[1])
        except (FileNotFoundError, PermissionError, OSError, IndexError, ValueError):  # silent: stop climbing
            break
    return protected


def find_supervised_processes(
    runtime_token: str,
    *,
    entity_id: str | None = None,
    wrapper_pid: int | None = None,
) -> list[dict]:
    """Live processes of this runtime (optionally of one entity, or left by one wrapper)."""
    if not runtime_token:
        return []
    protected = _protected_pids()
    found = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid in protected:
            continue
        environ = _read_environ(pid)
        if not environ or environ.get(RUNTIME_ENV) != runtime_token:
            continue
        if entity_id is not None and environ.get(ENTITY_ENV) != entity_id:
            continue
        if wrapper_pid is not None and environ.get(WRAPPER_PID_ENV) != str(wrapper_pid):
            continue
        if _is_zombie(pid):
            continue
        try:
            pgid = os.getpgid(pid)
        except (ProcessLookupError, PermissionError):  # silent: it ended meanwhile
            continue
        found.append({
            "pid": pid,
            "pgid": pgid,
            "entity": environ.get(ENTITY_ENV, "?"),
            "command": _cmdline(pid)[:200],
        })
    return found


def _signal_all(processes: list[dict], sig: int) -> None:
    own_group = os.getpgrp()
    groups = {item["pgid"] for item in processes if item["pgid"] != own_group}
    for pgid in groups:
        try:
            os.killpg(pgid, sig)
        except (ProcessLookupError, PermissionError):  # silent: the group ended meanwhile
            pass
    for item in processes:
        if item["pgid"] == own_group:
            # Never signal this process' own group: only the process itself.
            try:
                os.kill(item["pid"], sig)
            except (ProcessLookupError, PermissionError):  # silent: it ended meanwhile
                pass


def sweep(
    runtime_token: str,
    *,
    entity_id: str | None = None,
    wrapper_pid: int | None = None,
    terminate_timeout_sec: float = 3.0,
    kill_timeout_sec: float = 2.0,
) -> dict:
    """Terminate every live process of this runtime (or of one entity / wrapper).

    SIGTERM to their process groups, SIGKILL to what is left after
    ``terminate_timeout_sec``. ``leftovers`` lists what was found, ``survivors``
    what still lives after SIGKILL.
    """
    leftovers = find_supervised_processes(runtime_token, entity_id=entity_id, wrapper_pid=wrapper_pid)
    if not leftovers:
        return {"leftovers": [], "survivors": []}
    _signal_all(leftovers, signal.SIGTERM)
    pending = leftovers
    for sig, timeout in ((None, terminate_timeout_sec), (signal.SIGKILL, kill_timeout_sec)):
        if sig is not None and pending:
            _signal_all(pending, sig)
        deadline = time.monotonic() + timeout
        while pending and time.monotonic() < deadline:
            time.sleep(0.05)
            live = {item["pid"] for item in find_supervised_processes(
                runtime_token, entity_id=entity_id, wrapper_pid=wrapper_pid)}
            pending = [item for item in pending if item["pid"] in live]
    return {"leftovers": leftovers, "survivors": pending}


def describe(processes: list[dict], limit: int = 8) -> str:
    """``entity pid command`` items for a log line."""
    items = [f"{item['entity']} pid {item['pid']} ({item['command'][:80]})" for item in processes[:limit]]
    if len(processes) > limit:
        items.append(f"... {len(processes) - limit} more")
    return "; ".join(items)
