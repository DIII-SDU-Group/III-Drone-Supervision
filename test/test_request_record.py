"""Who asked the system daemon for what: its log and the open flight
(request_record; docs/flight-data.md "Requests")."""

from __future__ import annotations

import asyncio
import io
import json
import logging
import os
import socket
import time

from iii_drone_supervision import request_record
from iii_drone_supervision.flight_data import layout
from iii_drone_supervision.flight_data.record import read_timeline
from iii_drone_supervision.system_daemon import (
    _DaemonHandler,
    _DaemonRuntime,
    _note_daemon_stop,
)
from test_flight_data_controller import Harness, booted

CLI = {"kind": "cli", "user": "ffn", "host": "int1", "pid": 4242,
       "command_line": "/home/iii/.local/bin/iii system shutdown", "parent": "4100 bash run_w7.sh"}


def timeline(record_or_path):
    path = getattr(record_or_path, "path", record_or_path)
    return read_timeline(path / layout.TIMELINE_FILE)


def request_events(record_or_path):
    return [event for event in timeline(record_or_path)
            if event["event"] in ("system_request", "system_request_result", "flight_closed")]


class _Manager:
    """A SystemManager fake whose shutdown closes the open flight like the real one."""

    def __init__(self, controller=None, booted=True):
        self.controller = controller
        self.booted = booted

    def boot(self, profile, reason=None):
        self.booted = True
        if self.controller is not None:
            self.controller.on_boot(profile)
        return {"booted": True, "profile": profile}

    async def shutdown_runtime(self, **kwargs):
        if not self.booted:
            raise RuntimeError("System is not booted.")
        self.booted = False
        if self.controller is not None:
            self.controller.on_shutdown()
        return {"success": True}

    def status(self):
        return {"booted": self.booted}

    def runtime_snapshot(self):
        return {"booted": self.booted}


async def _ask(runtime, request):
    """One request through the daemon's queue (``dispatch`` blocks: run it in a thread)."""
    task = asyncio.create_task(runtime.run())
    try:
        return await asyncio.to_thread(runtime.dispatch, request)
    finally:
        runtime.stop()
        await task


def _lifecycle(command, **fields):
    return {"command": command, "select_nodes": [], "include_dependencies": False, **fields}


def test_peer_credentials_name_the_process_on_the_other_end():
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
    with left, right:
        peer = request_record.peer_of(left)
    assert peer["pid"] == os.getpid() and peer["uid"] == os.getuid()
    assert "pytest" in peer["command_line"] or "python" in peer["command_line"]
    assert request_record.peer_of(None) is None


def test_a_request_without_a_requester_is_named_by_its_peer():
    request = {"command": "shutdown"}
    merged = request_record.attribute(request, {"pid": 77, "uid": 1000, "user": "iii",
                                                "command_line": "/home/iii/.local/bin/iii system shutdown"})
    assert merged["kind"] == "cli" and merged["pid"] == 77
    assert request["requester"] is merged
    # A client's claim is kept; a different peer (a relay) is named beside it.
    request = {"command": "shutdown", "requester": dict(CLI, pid=5)}
    merged = request_record.attribute(request, {"pid": 9, "command_line": "iii-runtime-api", "user": "iii"})
    assert merged["pid"] == 5 and merged["peer"] == "9 iii-runtime-api (iii)"


def test_a_shutdown_in_flight_names_its_requester_in_the_log_and_the_flight(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = booted(tmp_path)
    record = harness.record()
    runtime = _DaemonRuntime(_Manager(harness.controller))
    runtime.flight_data = harness.controller

    reply = asyncio.run(_ask(runtime, _lifecycle("shutdown", operation_id="op-1", requester=CLI, force=True)))

    assert reply["ok"] and reply["operation_id"] == "op-1"
    lines = [(r.levelname, r.getMessage()) for r in caplog.records if r.name == "iii.daemon"]
    assert ("INFO", "request shutdown (operation op-1, force=True) from cli ffn@int1 pid 4242 "
                    "\"/home/iii/.local/bin/iii system shutdown\" (parent 4100 bash run_w7.sh)") in lines
    assert any(level == "INFO" and text.startswith("request shutdown (operation op-1) done: ok in ")
               for level, text in lines)
    found = request_events(record)
    assert [event["event"] for event in found] == ["system_request", "flight_closed"]
    assert found[0]["operation_id"] == "op-1" and found[0]["outcome"] == "started"
    assert found[0]["requester"]["pid"] == 4242 and found[0]["arguments"] == {"force": True}
    assert found[0]["by"].startswith("cli ffn@int1 pid 4242")
    assert found[1]["reason"] == "shutdown" and found[1]["operation_id"] == "op-1"
    assert found[1]["requested_by"].startswith("cli ffn@int1 pid 4242")


def test_a_boot_names_its_requester_in_the_flight_it_opens(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = Harness(tmp_path)
    harness.controller.start()
    runtime = _DaemonRuntime(_Manager(harness.controller, booted=False))
    runtime.flight_data = harness.controller

    reply = asyncio.run(_ask(runtime, {"command": "boot", "profile": "real", "operation_id": "op-b",
                                       "requester": {"kind": "gui", "via": "runtime_api", "client": "iii-gc-v2-browser",
                                                     "address": "10.0.0.5", "request_id": "op-b"}}))

    assert reply["ok"]
    found = request_events(harness.record())
    assert [(event["event"], event["outcome"]) for event in found] == [
        ("system_request", "started"), ("system_request_result", "succeeded")]
    assert found[0]["by"] == ("gui via runtime_api (client iii-gc-v2-browser, address 10.0.0.5, "
                              "request_id op-b)")
    assert found[0]["arguments"] == {"profile": "real"}


def test_a_refused_request_is_one_warning_with_its_requester(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = booted(tmp_path)
    harness.controller.command_gate = lambda command: {"ok": False, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS",
                                                       "error": "PX4 log still downloading"}
    runtime = _DaemonRuntime(_Manager(harness.controller))
    runtime.flight_data = harness.controller

    reply = asyncio.run(_ask(runtime, _lifecycle("shutdown", operation_id="op-2", requester=CLI)))

    assert reply["ok"] is False
    lines = [(r.levelname, r.getMessage()) for r in caplog.records if r.name == "iii.daemon"]
    assert lines == [("WARNING", "request shutdown (operation op-2) from cli ffn@int1 pid 4242 "
                                 "\"/home/iii/.local/bin/iii system shutdown\" (parent 4100 bash run_w7.sh) "
                                 "refused: PX4 log still downloading")]
    found = request_events(harness.record())
    assert [(event["event"], event["outcome"], event["error"]) for event in found] == [
        ("system_request", "refused", "PX4 log still downloading")]


def test_a_failing_request_is_one_start_and_one_warning(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = booted(tmp_path)
    runtime = _DaemonRuntime(_Manager(harness.controller, booted=False))
    runtime.flight_data = harness.controller

    reply = asyncio.run(_ask(runtime, _lifecycle("shutdown", operation_id="op-3", requester=CLI)))

    assert reply == {"ok": False, "error": "System is not booted.", "operation_id": "op-3"}
    lines = [(r.levelname, r.getMessage()) for r in caplog.records if r.name == "iii.daemon"]
    assert len(lines) == 2 and lines[0][0] == "INFO"
    assert lines[1][0] == "WARNING" and lines[1][1].startswith("request shutdown (operation op-3) failed in ")
    assert lines[1][1].endswith("System is not booted.")
    found = request_events(harness.record())
    assert [(event["event"], event["outcome"]) for event in found] == [
        ("system_request", "started"), ("system_request_result", "failed")]


def test_auto_boot_and_recovery_name_the_daemon_as_requester():
    assert request_record.requester_info is not None
    from iii_drone_supervision.system_daemon import _own_requester

    for kind in ("autoboot", "recovery"):
        own = _own_requester(kind)
        assert own["kind"] == kind and own["pid"] == os.getpid()


def _handle(server, request):
    handler = _DaemonHandler.__new__(_DaemonHandler)
    handler.server = server
    handler.rfile = io.BytesIO((json.dumps(request) + "\n").encode())
    handler.wfile = io.BytesIO()
    handler.handle()
    return json.loads(handler.wfile.getvalue())


class _Server:
    def __init__(self, harness):
        self.manager = _Manager(harness.controller)
        self.flight_data = harness.controller
        self.runtime = _DaemonRuntime(self.manager)
        self.runtime.flight_data = harness.controller
        self.visualization = None


def test_an_action_recorded_by_its_client_reaches_the_flight(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = booted(tmp_path)
    server = _Server(harness)
    mcp = {"kind": "mcp", "tool": "px4", "call_id": "mcp-9", "pid": 50, "host": "int1", "user": "iii"}

    started = _handle(server, {"command": "record_request", "action": "px4.land", "outcome": "started",
                               "operation_id": "mcp-9", "arguments": {"command": "land"}, "requester": mcp})
    ended = _handle(server, {"command": "record_request", "action": "px4.land", "outcome": "failed",
                             "operation_id": "mcp-9", "error": "PX4 denied", "requester": mcp})
    refused = _handle(server, {"command": "record_request", "action": "px4.land", "outcome": "maybe"})

    assert started["ok"] and ended["ok"] and refused["ok"] is False
    found = request_events(harness.record())
    assert [(event["event"], event["outcome"]) for event in found] == [
        ("system_request", "started"), ("system_request_result", "failed")]
    assert found[0]["command"] == "px4.land" and found[0]["arguments"] == {"command": "land"}
    assert found[0]["requester"]["kind"] == "mcp" and found[1]["error"] == "PX4 denied"
    lines = [(r.levelname, r.getMessage()) for r in caplog.records if r.name == "iii.daemon"]
    assert lines[0] == ("INFO", "action px4.land (operation mcp-9, command=land) from mcp tool px4 iii@int1 "
                                "pid 50 call mcp-9")
    assert lines[1] == ("WARNING", "action px4.land (operation mcp-9) from mcp tool px4 iii@int1 pid 50 "
                                   "call mcp-9 failed: PX4 denied")


def test_requests_answered_at_once_are_attributed(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = booted(tmp_path)
    server = _Server(harness)

    reply = _handle(server, {"command": "kill_session", "requester": CLI})
    _handle(server, {"command": "px4_reboot", "check": True, "requester": CLI})  # a check changes nothing

    assert reply["ok"]
    found = request_events(harness.record())
    assert [(event["event"], event["command"], event["outcome"]) for event in found] == [
        ("system_request", "kill_session", "accepted")]
    lines = [r.getMessage() for r in caplog.records if r.name == "iii.daemon"]
    assert any(text.startswith("request kill_session from cli ffn@int1 pid 4242") and text.endswith("accepted")
               for text in lines)


def test_an_announced_daemon_restart_names_its_requester_when_the_flight_closes(tmp_path, caplog):
    caplog.set_level(logging.INFO, logger="iii.daemon")
    harness = booted(tmp_path)
    record = harness.record()
    server = _Server(harness)

    reply = _handle(server, {"command": "lifecycle_check", "operation": "daemon_restart", "announce": True,
                             "operation_id": "op-d", "requester": CLI})
    assert reply["ok"]
    harness.controller.close("daemon_stop")

    found = request_events(record)
    assert [(event["event"], event.get("command"), event.get("outcome")) for event in found] == [
        ("system_request", "daemon_restart", "accepted"), ("flight_closed", None, None)]
    assert found[1]["reason"] == "daemon_stop" and found[1]["operation_id"] == "op-d"
    assert found[1]["requested_by"].startswith("cli ffn@int1")


def test_a_stale_announcement_names_nobody(tmp_path):
    harness = booted(tmp_path)
    record = harness.record()
    _note_daemon_stop(harness.controller, {"operation": "daemon_stop", "requester": CLI}, {"ok": True})
    harness.controller.daemon_stop_announcement["mono"] = time.monotonic() - 3600.0
    harness.controller.close("daemon_stop")
    closed = [event for event in timeline(record) if event["event"] == "flight_closed"]
    assert closed == [{"t": closed[0]["t"], "event": "flight_closed", "reason": "daemon_stop"}]


def test_secrets_in_a_requester_never_reach_the_record(tmp_path):
    harness = booted(tmp_path)
    runtime = _DaemonRuntime(_Manager(harness.controller))
    runtime.flight_data = harness.controller
    request = _lifecycle("stop", operation_id="op-s", cleanup=True, activate=True)
    request_record.attribute(request, {"pid": 1234, "user": "iii",
                                       "command_line": "iii system stop --token hunter2 PASSWORD=x"})
    started = runtime.requests.started("stop", request, "op-s")
    runtime.requests.finished(started, {"ok": True})
    text = (harness.record().path / layout.TIMELINE_FILE).read_text()
    assert "hunter2" not in text and "PASSWORD=x" not in text and "<masked>" in text
