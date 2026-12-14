"""The daemon's logging (logging audit S1-S6): real severities, one line per request
and per expected refusal, no tracebacks for refusals, quiet stops."""

import asyncio
import io
import logging

from iii_drone_supervision import recovery
from iii_drone_supervision.log_setup import JournalFormatter, configure_daemon_logging, get_logger
from iii_drone_supervision.system_daemon import _DaemonStopLogs, _closed_loop_unraisable_hook, _handle_request


class _Manager:
    booted = False

    def start(self, **_kwargs):
        raise RuntimeError("System is not booted.")

    def status(self):
        return {"booted": False}


def _request(command, **fields):
    return {"command": command, "activate": True, "select_nodes": [], "include_dependencies": True, **fields}


def test_journal_lines_carry_their_syslog_priority_on_every_line():
    formatter = JournalFormatter(journal=True)
    warning = logging.LogRecord("iii.daemon", logging.WARNING, __file__, 1, "two\nlines", (), None)
    assert formatter.format(warning) == "<4>WARNING [iii.daemon] two\n<4>lines"
    info = logging.LogRecord("iii.daemon", logging.INFO, __file__, 1, "x", (), None)
    assert formatter.format(info).startswith("<6>INFO")
    assert not JournalFormatter(journal=False).format(info).startswith("<")


def test_configure_daemon_logging_writes_to_the_current_stdout(monkeypatch):
    stream = io.StringIO()
    monkeypatch.setattr("sys.stdout", stream)
    handler = configure_daemon_logging(journal=True)
    try:
        get_logger("iii.test").warning("hello")
        assert stream.getvalue() == "<4>WARNING [iii.test] hello\n"
    finally:
        logging.getLogger().removeHandler(handler)


def test_an_expected_refusal_is_one_warning_without_a_traceback(caplog):
    caplog.set_level(logging.DEBUG, logger="iii.daemon")
    reply = asyncio.run(_handle_request(_Manager(), _request("start"), gated=True))
    assert reply == {"ok": False, "error": "System is not booted."}
    records = [r for r in caplog.records if r.name == "iii.daemon" and r.levelno >= logging.INFO]
    assert [(r.levelname, r.getMessage()) for r in records] == [
        ("INFO", "request start"),
        ("WARNING", "request start refused: System is not booted."),
    ]
    assert all(r.exc_info is None for r in records)


def test_an_unknown_request_is_a_warning(caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    reply = asyncio.run(_handle_request(_Manager(), {"command": "frobnicate"}, gated=True))
    assert reply == {"ok": False, "error": "Unknown command: frobnicate"}
    assert [(r.levelname, r.getMessage()) for r in caplog.records if r.name == "iii.daemon"] == [
        ("WARNING", "unknown request frobnicate"),
    ]


def test_launch_sigterm_errors_become_one_info_line_at_a_daemon_stop():
    stop_logs = _DaemonStopLogs()

    def record(message):
        return logging.LogRecord("launch", logging.ERROR, __file__, 1, message, (), None)

    running = record("using SIGTERM can result in orphaned processes")
    assert stop_logs.filter(running) and running.levelno == logging.ERROR
    stop_logs.stopping = True
    interrupted = record("user interrupted with ctrl-\\ (SIGTERM)")
    assert stop_logs.filter(interrupted)
    assert interrupted.levelno == logging.INFO and interrupted.getMessage().startswith("the daemon stops")
    assert not stop_logs.filter(record("using SIGTERM can result in orphaned processes"))
    assert not stop_logs.filter(record("run task was canceled"))


def test_a_closed_event_loop_at_a_stop_is_one_debug_line(caplog):
    caplog.set_level(logging.DEBUG, logger="iii.daemon")
    forwarded = []
    hook = _closed_loop_unraisable_hook(forwarded.append)

    class _Unraisable:
        def __init__(self, exc):
            self.exc_value, self.object = exc, "transport"

    hook(_Unraisable(RuntimeError("Event loop is closed")))
    assert forwarded == [] and [r.levelname for r in caplog.records] == ["DEBUG"]
    other = _Unraisable(ValueError("x"))
    hook(other)
    assert forwarded == [other]


def test_recovery_journal_lines_have_their_level(caplog):
    caplog.set_level(logging.INFO, logger="iii.recovery")
    recovery.daemon_log("warn", "cable_camera went down")
    recovery.daemon_log("error", "cable_camera recovery failed")
    recovery.daemon_log("info", "cable_camera recovered")
    assert [r.levelname for r in caplog.records] == ["WARNING", "ERROR", "INFO"]
