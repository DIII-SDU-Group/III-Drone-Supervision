"""Setup drift: whether a long-running III process still runs the setup it would start with now.

docs/supervision-and-process-management.md ("Setup drift") has the operator view.

The system daemon and the Runtime API take their environment and their Python
code once, when they start: the devcontainer units source
``setup/setup_dev.bash`` (with ``.config/iii-dev.env``), a Pi's units read
``/etc/iii/runtime.env``. Every process the daemon launches inherits the
daemon's environment. A daemon started before a setup change keeps the old
one through every boot, shutdown and start until it restarts itself: in
December 2026 daemons started before the Python debugger ports became opt-in
(``III_PYTHON_DEBUG=1``) kept handing ``*_DEBUG_PORT`` to every managed
process (the charger/gripper driver at 95 % CPU under debugpy), and ran the
``system_spec`` from before the coarse simulation clock remap.

:class:`SetupFingerprint` records, when the process starts, a digest of every
input its environment and code came from:

- the env files (``/etc/iii/runtime.env``, ``/etc/iii/opti_track.env``,
  ``.config/iii-dev.env``, ``.config/iii-opti-track.env``), absent ones as
  absent, so creating one counts as a change;
- every file in the workspace's ``setup/`` directory, when the environment
  came from a setup script (``WORKSPACE_DIR`` is set; a Pi's units source no
  setup script);
- the source of every III Python module the process has loaded (a module file
  under the workspace, its ``.venv`` excepted).

:meth:`SetupFingerprint.snapshot` compares them with the files on disk now. A
difference means a restart would give the process another environment or
other code. The files on disk, not the caller's shell, are the reference: a
restarted unit sources them afresh, while a caller's shell is itself a
snapshot of whenever it was opened. Digests are cached by file status, so a
snapshot costs one ``stat`` per input while nothing changed. A polled
reply (the daemon's ``runtime_status``, which the Runtime API reads several
times a second) passes ``max_age_sec`` and reuses a comparison at most that
old: with ~400 inputs a fresh one each time was a third of the idle daemon's
CPU (2026-12-14).
"""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import os
from pathlib import Path
import sys
from threading import Lock
import time
from typing import Callable, Iterable, Mapping

from .log_setup import get_logger

LOGGER = get_logger("iii.setup_drift")

ABSENT = "absent"
HOST_ENV_FILES = ("/etc/iii/opti_track.env",)
PROVISIONED_RUNTIME_ENV = "/etc/iii/runtime.env"
WORKSPACE_ENV_FILES = (".config/iii-dev.env", ".config/iii-opti-track.env")
SETUP_DIR = "setup"
# Shown with the state, never compared: the profile and the debugger ports the
# process hands its children.
SHOWN_VARIABLES = ("III_SYSTEM_PROFILE", "III_ENVIRONMENT_PROFILE", "III_PYTHON_DEBUG")
DEBUG_PORT_SUFFIX = "_DEBUG_PORT"
# Changed inputs named in the detail; the rest are counted.
DETAIL_NAMES = 5
# How old a comparison a polled status reply may reuse (``snapshot(max_age_sec=...)``).
POLL_MAX_AGE_SEC = 5.0


def _now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def workspace_dir(environ: Mapping[str, str] | None = None) -> Path:
    """The workspace the process runs from: ``WORKSPACE_DIR``, else the working directory (the units')."""
    environ = os.environ if environ is None else environ
    return Path(environ.get("WORKSPACE_DIR") or os.getcwd()).expanduser()


def _real(path: Path | str) -> str:
    return os.path.realpath(str(path))


def loaded_workspace_modules(workspace: Path, modules: Mapping[str, object] | None = None) -> dict[str, Path]:
    """``{module name: source file}`` of the loaded modules under the workspace (its ``.venv`` excepted).

    A module run with ``python -m`` is named as its package names it, not
    ``__main__`` (or multiprocessing's ``__mp_main__`` alias).
    """
    modules = sys.modules if modules is None else modules
    root = _real(workspace) + os.sep
    venv = _real(workspace / ".venv") + os.sep
    found: dict[str, Path] = {}
    for name, module in list(modules.items()):
        source = getattr(module, "__file__", None)
        if not isinstance(source, str) or not source.endswith(".py"):
            continue
        real = _real(source)
        if real.startswith(root) and not real.startswith(venv):
            spec_name = getattr(getattr(module, "__spec__", None), "name", None)
            found[spec_name if isinstance(spec_name, str) and spec_name else name] = Path(source)
    return found


def environment_summary(environ: Mapping[str, str]) -> dict:
    """The shown variables and the names of the ``*_DEBUG_PORT`` variables."""
    summary: dict = {name: environ[name] for name in SHOWN_VARIABLES if name in environ}
    summary["debug_ports"] = sorted(name for name in environ if name.endswith(DEBUG_PORT_SUFFIX))
    return summary


class _Digests:
    """SHA-256 of files, cached by (inode, size, mtime)."""

    def __init__(self) -> None:
        self._cache: dict[str, tuple[tuple[int, int, int], str]] = {}

    def __call__(self, path: Path) -> str:
        key = str(path)
        try:
            stat = os.stat(path)
        except FileNotFoundError:  # silent: an absent input is a digest of its own
            self._cache.pop(key, None)
            return ABSENT
        except OSError as exc:
            return f"unreadable ({exc.strerror or exc})"
        signature = (stat.st_ino, stat.st_size, stat.st_mtime_ns)
        cached = self._cache.get(key)
        if cached is not None and cached[0] == signature:
            return cached[1]
        try:
            digest = hashlib.sha256(Path(path).read_bytes()).hexdigest()
        except FileNotFoundError:  # silent: removed between stat and read; the digest says absent
            return ABSENT
        except OSError as exc:
            return f"unreadable ({exc.strerror or exc})"
        self._cache[key] = (signature, digest)
        return digest


class SetupFingerprint:
    """The inputs of this process's environment and code at its start, compared on demand."""

    def __init__(
        self,
        *,
        environ: Mapping[str, str] | None = None,
        workspace: Path | None = None,
        modules: Mapping[str, object] | None = None,
        host_env_files: Iterable[str] | None = None,
        now: Callable[[], str] = _now_iso,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        environ = dict(os.environ if environ is None else environ)
        self.workspace = workspace_dir(environ) if workspace is None else Path(workspace)
        self.started_at = now()
        self.environment = environment_summary(environ)
        self._digest = _Digests()
        self._lock = Lock()
        self._clock = clock
        # The last comparison: (clock time, changed inputs).
        self._last_check: tuple[float, list[str]] | None = None
        self._last_state: str | None = None
        inputs: dict[str, Path] = {}
        if host_env_files is None:
            host_env_files = (environ.get("III_PROVISIONED_RUNTIME_ENV") or PROVISIONED_RUNTIME_ENV, *HOST_ENV_FILES)
        for path in host_env_files:
            inputs[str(path)] = Path(path)
        for relative in WORKSPACE_ENV_FILES:
            inputs[relative] = self.workspace / relative
        if environ.get("WORKSPACE_DIR"):
            setup = self.workspace / SETUP_DIR
            try:
                entries = sorted(entry for entry in setup.iterdir() if entry.is_file())
            except OSError:  # silent: no setup directory, nothing sourced from it
                entries = []
            for entry in entries:
                inputs[f"{SETUP_DIR}/{entry.name}"] = entry
        self._inputs = inputs
        self._recorded = {label: self._digest(path) for label, path in inputs.items()}
        self.record_loaded_modules(modules)

    def record_loaded_modules(self, modules: Mapping[str, object] | None = None) -> int:
        """Add the III modules loaded since the last call; how many were added.

        The process takes the fingerprint first thing, while its env and setup
        files are still the ones it was started from, and calls this again
        once its own setup has imported the rest of its code.
        """
        added = 0
        with self._lock:
            for name, source in sorted(loaded_workspace_modules(self.workspace, modules).items()):
                label = f"{name} (code)"
                if label not in self._inputs:
                    self._inputs[label] = source
                    self._recorded[label] = self._digest(source)
                    added += 1
            if added:
                self._last_check = None
        return added

    @property
    def input_count(self) -> int:
        return len(self._inputs)

    def changed(self, max_age_sec: float = 0.0) -> list[str]:
        """The inputs whose content differs from this process's start, in input order.

        With ``max_age_sec`` > 0 a comparison at most that old is reused
        (polled replies); 0 always compares the files on disk now.
        """
        with self._lock:
            now = self._clock()
            if max_age_sec > 0.0 and self._last_check is not None and now - self._last_check[0] < max_age_sec:
                return list(self._last_check[1])
            changed = [label for label, path in self._inputs.items() if self._digest(path) != self._recorded[label]]
            self._last_check = (now, changed)
            return list(changed)

    def snapshot(self, max_age_sec: float = 0.0) -> dict:
        """``state`` ``current`` or ``changed``, the changed inputs, the start time and the environment shown.

        ``max_age_sec``: see :meth:`changed`.
        """
        changed = self.changed(max_age_sec)
        state = "changed" if changed else "current"
        if changed:
            names = ", ".join(changed[:DETAIL_NAMES])
            more = len(changed) - DETAIL_NAMES
            detail = (f"changed since this process started at {self.started_at}: {names}"
                      + (f" and {more} more" if more > 0 else ""))
        else:
            detail = f"as at this process's start ({self.started_at}, {len(self._inputs)} inputs)"
        if state != self._last_state:
            # Once per transition, not per status poll.
            if state == "changed":
                LOGGER.warning("setup drift: %s; restart the process to take the new setup", detail)
            elif self._last_state is not None:
                LOGGER.info("setup drift: the inputs match this process's start again")
            self._last_state = state
        return {
            "state": state,
            "started_at": self.started_at,
            "changed": changed,
            "detail": detail,
            "environment": dict(self.environment),
        }


def snapshot_of(fingerprint: SetupFingerprint | None, max_age_sec: float = 0.0) -> dict:
    """A status field that never fails: the snapshot, or ``state`` ``unknown`` with the reason.

    ``max_age_sec`` > 0 (a polled reply) may reuse a comparison that old.
    """
    if fingerprint is None:
        return {"state": "unknown", "detail": "the setup fingerprint is not available in this process"}
    try:
        return fingerprint.snapshot(max_age_sec) if max_age_sec > 0.0 else fingerprint.snapshot()
    except Exception as exc:  # the status never fails over it
        LOGGER.exception("setup drift snapshot failed")
        return {"state": "unknown", "detail": f"setup drift check failed: {exc}"}


def at_process_start() -> SetupFingerprint | None:
    """This process's fingerprint, or None (logged) when it cannot be taken.

    Called first thing in the process, so a setup file changed during its
    start-up (seconds for the daemon) is not taken for the one it started
    from; :meth:`SetupFingerprint.record_loaded_modules` adds the code loaded
    afterwards.
    """
    try:
        return SetupFingerprint()
    except Exception:  # never keeps the process from serving
        LOGGER.exception("setup fingerprint unavailable; setup drift is not reported")
        return None


def code_loaded(fingerprint: SetupFingerprint | None) -> None:
    """Once the process has set itself up: add the code it loaded since its fingerprint (logged)."""
    if fingerprint is None:
        return
    try:
        fingerprint.record_loaded_modules()
    except Exception:  # never keeps the process from serving
        LOGGER.exception("setup fingerprint: recording the loaded code failed; its drift is not reported")
        return
    LOGGER.info("setup fingerprint taken: %d inputs under %s", fingerprint.input_count, fingerprint.workspace)
