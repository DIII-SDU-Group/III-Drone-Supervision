"""Auto-boot: the system daemon boots III when it starts on a provisioned host.

docs/supervision-and-process-management.md ("Auto-boot") has the operator view.

- **When.** Once per daemon start (power-on, a daemon restart, ``iii deploy
  dev``, ``iii host provision``, ``iii deploy missions``), when the host has a
  provisioned aircraft profile: ``III_SYSTEM_PROFILE`` in
  ``/etc/iii/runtime.env`` (``III_PROVISIONED_RUNTIME_ENV`` overrides the path)
  is ``real``, ``opti_track`` or ``hil``. The SIM devcontainer has no such
  file, so its daemon never boots by itself. Only the runtime boots (the
  supervisor and its boot-level entities); the stack is never started.
- **Switch.** ``iii system autoboot on|off`` (default on), kept in
  ``<state dir>/boot.json`` (``III_SYSTEM_STATE_DIR``, else
  ``$XDG_STATE_HOME/iii/system-daemon``, else
  ``~/.local/state/iii/system-daemon``), outside the deployed workspace, so a
  deployment never resets it. It takes effect at the next daemon start;
  switching it off also cancels a pending retry.
- **Operator shutdown.** An explicit ``shutdown`` command is recorded in the
  same file with the OS boot identity (``/proc/sys/kernel/random/boot_id``)
  and holds III down through every later daemon start of the same OS boot
  (daemon restarts, deployments, provisioning) until the next explicit
  ``boot``. A power cycle (an OS reboot) clears it: a daemon start that finds
  a hold from a different boot id, or one recorded without a boot id (older
  daemons), clears it, says so in the status and proceeds. When the current
  boot id cannot be read the hold is kept.
- **Failure.** A failed boot is retried after ``RETRY_DELAYS_S`` (three
  attempts in all), then auto-boot stays ``failed`` with the reason until the
  next daemon start. An explicit boot or shutdown meanwhile cancels the
  remaining attempts.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from pathlib import Path
from threading import Lock
import time
from typing import Any, Callable

PROVISIONED_PROFILES = ("real", "opti_track", "hil")
RUNTIME_ENV = Path("/etc/iii/runtime.env")
RUNTIME_ENV_ENVIRONMENT = "III_PROVISIONED_RUNTIME_ENV"
STATE_DIR_ENVIRONMENT = "III_SYSTEM_STATE_DIR"
STATE_FILE_NAME = "boot.json"
# The kernel's identity of this OS boot: a new random UUID at every boot.
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
# Waits before the second and the third attempt: three attempts in all.
RETRY_DELAYS_S = (10.0, 30.0)

# States of this daemon start's auto-boot.
OFF = "off"  # the switch was off when the daemon started
NOT_PROVISIONED = "not_provisioned"  # no provisioned aircraft profile (SIM, a fresh Pi)
HELD = "held"  # an operator shutdown holds III down
PENDING = "pending"  # the first attempt is due
BOOTING = "booting"
RETRY_WAIT = "retry_wait"
BOOTED = "booted"
FAILED = "failed"  # every attempt failed
CANCELLED = "cancelled"  # an explicit boot or shutdown, or the switch, took over
SETTLED = (OFF, NOT_PROVISIONED, HELD, BOOTED, FAILED, CANCELLED)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def current_boot_id(path: Path | None = None) -> str | None:
    """This OS boot's identity, or None when it cannot be read."""
    try:
        value = (path or BOOT_ID_PATH).read_text(encoding="ascii").strip()
    except (OSError, ValueError):  # silent: absent or unreadable; the fallback stands in
        return None
    return value or None


def runtime_env_path() -> Path:
    configured = os.environ.get(RUNTIME_ENV_ENVIRONMENT)
    return Path(configured) if configured else RUNTIME_ENV


def provisioned_profile(path: Path | None = None) -> str | None:
    """The aircraft profile ``iii host provision`` wrote on this host, or None."""
    path = path or runtime_env_path()
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None
    for line in lines:
        if line.startswith("III_SYSTEM_PROFILE="):
            value = line.split("=", 1)[1].strip().strip("'\"")
            return value if value in PROVISIONED_PROFILES else None
    return None


def state_dir() -> Path:
    configured = os.environ.get(STATE_DIR_ENVIRONMENT)
    if configured:
        return Path(configured).expanduser()
    xdg = os.environ.get("XDG_STATE_HOME")
    base = Path(xdg).expanduser() if xdg else Path.home() / ".local" / "state"
    return base / "iii" / "system-daemon"


class BootPolicy:
    """The persisted switch and operator shutdown: ``{"autoboot": bool, "shutdown": {...} | null}``.

    ``shutdown`` is ``{"at", "reason", "boot_id"}``: ``boot_id`` is the OS boot
    the operator shut III down in (``boot_id`` defaults to this one's).
    """

    def __init__(self, path: Path, *, boot_id: str | None = None):
        self.path = Path(path)
        self.boot_id = boot_id if boot_id is not None else current_boot_id()
        self._lock = Lock()
        # A file that cannot be read or parsed: auto-boot stays on (the
        # default) and the status says why.
        self.error: str | None = None
        # The daemon is the file's only writer: read once, then kept current
        # by its own writes (the status is polled often).
        self._cached: dict[str, Any] | None = None

    def load(self) -> dict[str, Any]:
        with self._lock:
            if self._cached is None:
                self._cached = self._load()
            return {**self._cached}

    def _load(self) -> dict[str, Any]:
        document: dict[str, Any] = {"autoboot": True, "shutdown": None}
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:  # silent: absent or unreadable; the fallback stands in
            return document
        except (OSError, ValueError) as exc:
            self.error = f"{self.path} could not be read ({exc}); auto-boot defaults to on"
            return document
        if isinstance(raw, dict):
            if isinstance(raw.get("autoboot"), bool):
                document["autoboot"] = raw["autoboot"]
            if isinstance(raw.get("shutdown"), dict):
                document["shutdown"] = raw["shutdown"]
        return document

    def _update(self, **changes: Any) -> dict[str, Any]:
        with self._lock:
            document = {**self._load(), **changes}
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_name(f".{self.path.name}.{os.getpid()}.tmp")
            with open(temporary, "w", encoding="utf-8") as stream:
                json.dump(document, stream, indent=2, sort_keys=True)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            self.error = None
            self._cached = document
            return {**document}

    def set_autoboot(self, enabled: bool) -> dict[str, Any]:
        return self._update(autoboot=bool(enabled), autoboot_changed_at=_utc_now())

    def record_shutdown(self, reason: str | None = None) -> dict[str, Any]:
        return self._update(shutdown={
            "at": _utc_now(), "reason": reason or "iii system shutdown", "boot_id": self.boot_id,
        })

    def hold_from_earlier_boot(self, shutdown: dict[str, Any] | None) -> bool:
        """A recorded shutdown from before a power cycle: another boot id, or none (older daemons).

        Unknown when this boot's id cannot be read: the hold is kept then.
        """
        if not shutdown or self.boot_id is None:
            return False
        return shutdown.get("boot_id") != self.boot_id

    def clear_shutdown(self) -> dict[str, Any]:
        return self._update(shutdown=None)

    def forget_shutdown(self) -> None:
        """Drop the hold for this daemon only, when clearing it in the file failed."""
        with self._lock:
            if self._cached is None:
                self._cached = self._load()
            self._cached = {**self._cached, "shutdown": None}


class AutoBoot:
    """This daemon start's auto-boot: the decision, the attempts and their outcome."""

    def __init__(
        self,
        policy: BootPolicy,
        profile: str | None,
        *,
        retry_delays: tuple[float, ...] = RETRY_DELAYS_S,
        clock: Callable[[], float] = time.monotonic,
    ):
        self.policy = policy
        self.profile = profile
        self.retry_delays = tuple(retry_delays)
        self.max_attempts = len(self.retry_delays) + 1
        self._clock = clock
        self._lock = Lock()
        self.attempts = 0
        self.errors: list[str] = []
        self.next_attempt_at: float | None = None
        self.detail = ""
        self.booted_at: str | None = None
        self.boot_entity_problems: dict[str, str] = {}
        # A shutdown hold from an earlier power cycle that this daemon start cleared.
        self.cleared_shutdown: dict[str, Any] | None = None
        document = policy.load()
        if policy.hold_from_earlier_boot(document["shutdown"]):
            self.cleared_shutdown = self._clear_earlier_hold(document["shutdown"])
            document = policy.load()
        if not document["autoboot"]:
            self.state = OFF
            self.detail = "auto-boot is off (iii system autoboot on); boot with iii system boot"
        elif profile is None:
            self.state = NOT_PROVISIONED
            self.detail = (
                "no provisioned aircraft profile on this host (real, opti_track or hil in "
                f"{runtime_env_path()}); boot with iii system boot"
            )
        elif document["shutdown"]:
            shutdown = document["shutdown"]
            self.state = HELD
            self.detail = (
                f"III was shut down by the operator at {shutdown.get('at')} "
                f"({shutdown.get('reason')}); it stays down until iii system boot or a power cycle"
            )
            if policy.boot_id is None:
                self.detail += f" ({BOOT_ID_PATH} could not be read, so a power cycle is not recognized)"
        else:
            self.state = PENDING
            self.next_attempt_at = self._clock()
            self.detail = f"booting profile {profile} at daemon start"

    def _clear_earlier_hold(self, shutdown: dict[str, Any]) -> dict[str, Any]:
        """Clear a hold from an earlier power cycle; the record of what was cleared."""
        cleared = {
            "at": shutdown.get("at"),
            "reason": shutdown.get("reason"),
            "boot_id": shutdown.get("boot_id"),
            "cleared_at": _utc_now(),
            "current_boot_id": self.policy.boot_id,
        }
        try:
            self.policy.clear_shutdown()
        except OSError as exc:
            # Cleared for this daemon start; the next one finds and clears it again.
            cleared["error"] = f"{self.policy.path} could not be written ({exc})"
            self.policy.forget_shutdown()
        return cleared

    @property
    def cleared_shutdown_note(self) -> str | None:
        """The status's words on a hold this daemon start cleared, or None."""
        cleared = self.cleared_shutdown
        if not cleared:
            return None
        note = (
            f"shutdown hold from an earlier power cycle cleared (shut down at {cleared.get('at')}, "
            f"{cleared.get('reason')}"
        )
        if not cleared.get("boot_id"):
            note += "; recorded without a boot id"
        note += ")"
        if cleared.get("error"):
            note += f"; {cleared['error']}"
        return note

    # -- the daemon's loop ---------------------------------------------------------

    def due(self) -> bool:
        with self._lock:
            return (
                self.state in (PENDING, RETRY_WAIT)
                and self.next_attempt_at is not None
                and self._clock() >= self.next_attempt_at
            )

    def begin(self) -> str:
        with self._lock:
            self.attempts += 1
            self.state = BOOTING
            self.next_attempt_at = None
            self.detail = f"booting profile {self.profile} (attempt {self.attempts} of {self.max_attempts})"
            assert self.profile is not None
            return self.profile

    def succeeded(self, result: dict | None = None) -> None:
        problems = {}
        for service_id, item in ((result or {}).get("boot_entities") or {}).items():
            if isinstance(item, dict) and not item.get("success", True):
                problems[service_id] = str(item.get("error") or "did not start")
        with self._lock:
            if self.state != BOOTING:
                return
            self.state = BOOTED
            self.booted_at = _utc_now()
            self.boot_entity_problems = problems
            self.detail = f"booted profile {self.profile} at daemon start (attempt {self.attempts})"
            if problems:
                self.detail += "; boot entities that did not start: " + ", ".join(
                    f"{key} ({value})" for key, value in sorted(problems.items())
                )

    def failed(self, error: str) -> float | None:
        """Record a failed attempt; the delay before the next one, or None when none is left."""
        with self._lock:
            self.errors.append(error)
            if self.state != BOOTING:
                return None
            if self.attempts < self.max_attempts:
                delay = self.retry_delays[self.attempts - 1]
                self.state = RETRY_WAIT
                self.next_attempt_at = self._clock() + delay
                self.detail = (
                    f"attempt {self.attempts} of {self.max_attempts} failed ({error}); "
                    f"retrying in {delay:.0f} s"
                )
                return delay
            self.state = FAILED
            self.detail = (
                f"III did not boot: all {self.max_attempts} attempts failed, the last with: {error}. "
                "Fix the cause and boot with iii system boot"
            )
            return None

    # -- explicit commands -----------------------------------------------------------

    def cancel(self, reason: str) -> bool:
        """An explicit boot or shutdown takes over from pending attempts."""
        with self._lock:
            if self.state not in (PENDING, RETRY_WAIT):
                return False
            self.state = CANCELLED
            self.next_attempt_at = None
            self.detail = f"auto-boot cancelled by {reason}"
            return True

    def set_enabled(self, enabled: bool) -> dict[str, Any]:
        """``iii system autoboot on|off``: persisted; off also cancels pending attempts."""
        self.policy.set_autoboot(enabled)
        if not enabled:
            self.cancel("iii system autoboot off")
        return self.snapshot()

    def snapshot(self) -> dict[str, Any]:
        document = self.policy.load()
        with self._lock:
            next_in = None
            if self.state == RETRY_WAIT and self.next_attempt_at is not None:
                next_in = round(max(0.0, self.next_attempt_at - self._clock()), 1)
            snapshot = {
                "enabled": bool(document["autoboot"]),
                "provisioned_profile": self.profile,
                "state": self.state,
                "settled": self.state in SETTLED,
                "detail": self.detail,
                "attempts": self.attempts,
                "max_attempts": self.max_attempts,
                "errors": list(self.errors),
                "next_attempt_in_s": next_in,
                "booted_at": self.booted_at,
                "boot_entity_problems": dict(self.boot_entity_problems),
                "operator_shutdown": document["shutdown"],
                "cleared_shutdown": dict(self.cleared_shutdown) if self.cleared_shutdown else None,
                "boot_id": self.policy.boot_id,
                "state_file": str(self.policy.path),
            }
            note = self.cleared_shutdown_note
            if note:
                snapshot["detail"] = f"{snapshot['detail']}; {note}" if snapshot["detail"] else note
        if self.policy.error:
            snapshot["state_file_error"] = self.policy.error
        return snapshot


def at_daemon_start() -> AutoBoot:
    """The auto-boot decision of this daemon start, from the host's files."""
    return AutoBoot(BootPolicy(state_dir() / STATE_FILE_NAME), provisioned_profile())
