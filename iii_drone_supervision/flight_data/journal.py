"""The runtime units' journal into the open flight (docs/flight-data.md "III logs").

Each unit's journal from the flight start on (this boot only: a flight
opened before the clock synchronized has a stale start, which must not pull
in earlier boots' history) is appended to
``<flight>/logs/journal/<name>.log`` (``short-iso-precise``) at every copy,
resuming after the cursor kept in ``logs/journal/.<name>.cursor`` of that
flight, so a power loss loses at most one copy period. The daemon copies
about every 30 s and at each cut (into the closing flight, then the new flight
starts from its own start time). Without journalctl (devcontainer, SIM)
nothing happens.

API:

- ``JOURNAL_UNITS``: ``{"runtime_api": "iii-runtime-api.service",
  "system_daemon": "iii-system-daemon.service", "px4_link":
  "iii-px4-link.service", "kernel": KERNEL}`` (``KERNEL``: the kernel's ring
  buffer, ``journalctl -k``: USB disconnects, under-voltage, the OOM killer);
  ``COPY_PERIOD_S`` (30). The Runtime API's access lines for the GUI's session
  heartbeat (one per second) are left out, counted in one line per copy.
- ``JournalCopier(units=None, *, run=subprocess.run, journalctl=None,
  timeout_s=10.0)``; ``.available``.
- ``.copy_into(logs_dir, since)``: append new lines of every unit to
  ``logs_dir/journal/<name>.log``; never raises.
- ``.copy_tail(logs_dir, since, boot_id)``: the same for a flight cut off by a
  power loss or a daemon crash, at the next daemon start: the lines its last
  copy did not reach, from the boot it ran in (the boot id its cursor names,
  else ``boot_id``; the Pi's journal is persistent, so a previous boot's lines
  are still there), with one marker line first. Without it the last up to 30 s
  before a power loss (an under-voltage, a USB disconnect in the kernel log)
  or a crashed daemon's traceback never reached the flight.
"""

from __future__ import annotations

from datetime import datetime
import os
from pathlib import Path
import shutil
import subprocess
from threading import Lock
from typing import Any, Callable

from . import layout
from ..log_retention import DEFAULT_DAEMON_LOG_MAX_BYTES, configured_max_bytes, write_bounded_log


KERNEL = "kernel"
JOURNAL_UNITS = {
    "runtime_api": "iii-runtime-api.service",
    "system_daemon": "iii-system-daemon.service",
    "px4_link": "iii-px4-link.service",
    "kernel": KERNEL,
}
# Access log lines left out of the copy (the GUI's session heartbeat, about
# 94 % of the Runtime API's journal).
NOISE = ('"POST /session/heartbeat',)
COPY_PERIOD_S = 30.0
_CURSOR_PREFIX = "-- cursor: "


def cursor_boot_id(cursor: str) -> str | None:
    """The boot id a journal cursor names (its ``b=`` field), or None."""
    for field in (cursor or "").split(";"):
        if field.startswith("b="):
            return field[2:] or None
    return None


def journal_since(since: datetime) -> str:
    """journalctl's ``--since`` form of a time: ``2026-12-02 14:02:10 UTC``."""
    return layout.utc(since).strftime("%Y-%m-%d %H:%M:%S UTC")


class JournalCopier:
    def __init__(
        self,
        units: dict[str, str] | None = None,
        *,
        run: Callable[..., Any] = subprocess.run,
        journalctl: str | None = None,
        timeout_s: float = 10.0,
    ):
        self.units = dict(JOURNAL_UNITS if units is None else units)
        self.journalctl = journalctl if journalctl is not None else shutil.which("journalctl")
        self._run = run
        self._timeout_s = timeout_s
        self._lock = Lock()

    @property
    def available(self) -> bool:
        return bool(self.journalctl) and bool(self.units)

    @property
    def lock(self) -> Lock:
        """Held for a whole copy: hold it to move a flight folder safely."""
        return self._lock

    def copy_into(self, logs_dir: Path, since: datetime) -> None:
        if not self.available:
            return
        with self._lock:
            if not Path(logs_dir).parent.is_dir():
                # The flight folder was renamed (re-dated) or deleted since
                # this copy was asked for: never recreate it.
                return
            for name, unit in self.units.items():
                try:
                    self._copy_unit(Path(logs_dir) / layout.JOURNAL_DIRECTORY, name, unit, since)
                except Exception:
                    # Best effort: logging must never disturb the runtime.
                    continue

    def copy_tail(self, logs_dir: Path, since: datetime, boot_id: str | None = None) -> int:
        """A cut-off flight's journal lines its last copy did not reach (how many units had some)."""
        if not self.available:
            return 0
        copied = 0
        with self._lock:
            if not Path(logs_dir).parent.is_dir():
                return 0
            journal_directory = Path(logs_dir) / layout.JOURNAL_DIRECTORY
            for name, unit in self.units.items():
                try:
                    try:
                        cursor = (journal_directory / f".{name}.cursor").read_text(encoding="utf-8").strip()
                    except OSError:  # silent: no copy reached this unit yet; the flight's start bounds it
                        cursor = ""
                    boot = cursor_boot_id(cursor) or boot_id
                    if not boot:
                        continue
                    marker = (f"[flight_data] the rest of boot {boot}'s journal, copied at the next daemon start "
                              "(the flight was cut off by a power loss or a daemon crash)")
                    if self._copy_unit(journal_directory, name, unit, since, boot=boot, marker=marker):
                        copied += 1
                except Exception:
                    # Best effort: logging must never disturb the runtime.
                    continue
        return copied

    def _copy_unit(self, journal_directory: Path, name: str, unit: str, since: datetime,
                   *, boot: str | None = None, marker: str | None = None) -> bool:
        journal_directory.mkdir(parents=True, exist_ok=True)
        cursor_path = journal_directory / f".{name}.cursor"
        try:
            cursor = cursor_path.read_text(encoding="utf-8").strip()
        except OSError:
            cursor = ""
        command = [
            str(self.journalctl),
            *(["--dmesg"] if unit == KERNEL else ["--unit", unit]),
            *(["--boot", boot] if boot else ["--boot"]),
            "--output", "short-iso-precise",
            "--no-pager",
            "--quiet",
            "--show-cursor",
        ]
        # The cursor is kept here rather than with --cursor-file: some
        # journalctl versions refuse --since together with a cursor option.
        if cursor:
            command += ["--after-cursor", cursor]
        else:
            command += ["--since", journal_since(since)]
        result = self._run(
            command,
            capture_output=True,
            text=True,
            timeout=self._timeout_s,
            check=False,
        )
        if result.returncode != 0:
            return False
        lines = []
        new_cursor = cursor
        left_out = 0
        for line in (result.stdout or "").splitlines():
            if line.startswith(_CURSOR_PREFIX):
                new_cursor = line[len(_CURSOR_PREFIX):].strip()
            elif line.startswith("-- ") and line.endswith(" --"):
                continue  # "-- No entries --", "-- Boot ... --"
            elif any(noise in line for noise in NOISE):
                left_out += 1
            else:
                lines.append(line)
        if left_out:
            lines.append(f"[flight_data] {left_out} session heartbeat access line(s) left out")
        if lines and marker:
            lines.insert(0, marker)
        if lines:
            log_path = journal_directory / f"{name}.log"
            write_bounded_log(
                log_path,
                "\n".join(lines) + "\n",
                max_bytes=configured_max_bytes(
                    "III_SYSTEM_DAEMON_LOG_MAX_BYTES", DEFAULT_DAEMON_LOG_MAX_BYTES
                ),
            )
            # The lines are on disk before the cursor moves past them.
            with log_path.open("ab") as stream:
                os.fsync(stream.fileno())
        if new_cursor and new_cursor != cursor:
            layout.write_atomically(cursor_path, new_cursor + "\n")
        return bool(lines)
