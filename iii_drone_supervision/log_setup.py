"""Logging of the system daemon (``system_daemon``, ``system_manager``, flight
data, arming holds): module loggers under ``iii.*`` with real severities.

Under systemd (the daemon logs to the journal, ``III_SYSTEM_DAEMON_LOG=-``,
and ``JOURNAL_STREAM`` is set) every line starts with its syslog priority
(``<3>`` ERROR, ``<4>`` WARNING, ``<6>`` INFO, ``<7>`` DEBUG), which journald
parses by default (``SyslogLevelPrefix=yes``): ``journalctl -p warning`` then
finds the daemon's warnings. The journal adds the time. Written to the
daemon's own log file, a line carries the time instead.

``get_logger`` returns loggers that propagate to the root handler although
ROS's ``launch`` (which the daemon imports) makes new loggers non-propagating.
"""

from __future__ import annotations

import logging
import os
import sys
from typing import TextIO

_PRIORITIES = (
    (logging.CRITICAL, 2),
    (logging.ERROR, 3),
    (logging.WARNING, 4),
    (logging.INFO, 6),
)


def syslog_priority(levelno: int) -> int:
    for level, priority in _PRIORITIES:
        if levelno >= level:
            return priority
    return 7


class JournalFormatter(logging.Formatter):
    """``<P>LEVEL [logger] message`` for journald, ``time LEVEL [logger] message`` otherwise."""

    def __init__(self, *, journal: bool):
        fmt = "%(levelname)s [%(name)s] %(message)s"
        super().__init__(fmt if journal else "%(asctime)s " + fmt)
        self.journal = journal

    def format(self, record: logging.LogRecord) -> str:
        text = super().format(record)
        if not self.journal:
            return text
        prefix = f"<{syslog_priority(record.levelno)}>"
        # journald reads the prefix per line: carry it onto traceback lines.
        return "\n".join(prefix + line for line in text.split("\n"))


class _CurrentStdout(logging.StreamHandler):
    """Writes to whatever ``sys.stdout`` is at emit time (the daemon may redirect it)."""

    def __init__(self) -> None:
        super().__init__(sys.stdout)

    @property  # type: ignore[override]
    def stream(self) -> TextIO:
        return sys.stdout

    @stream.setter
    def stream(self, value: TextIO) -> None:
        del value


def get_logger(name: str) -> logging.Logger:
    logger = logging.getLogger(name)
    logger.propagate = True
    return logger


def configure_daemon_logging(*, journal: bool | None = None, level: int = logging.INFO) -> logging.Handler:
    """One root handler on the current stdout at ``level`` (idempotent)."""
    if journal is None:
        journal = bool(os.environ.get("JOURNAL_STREAM"))
    handler = _CurrentStdout()
    handler.setFormatter(JournalFormatter(journal=journal))
    handler._iii_daemon_handler = True  # type: ignore[attr-defined]
    root = logging.getLogger()
    for existing in list(root.handlers):
        if getattr(existing, "_iii_daemon_handler", False):
            root.removeHandler(existing)
    root.addHandler(handler)
    root.setLevel(level)
    return handler
