"""The system daemon's live visualization service (iii viz start/stop/status)."""

import asyncio
import json
import socket
from dataclasses import dataclass
from pathlib import Path
from threading import Thread

import pytest

from iii_drone_supervision.system_daemon import _DaemonServer, _handle_request
from iii_drone_supervision.visualization import controller as viz
from iii_drone_supervision.visualization.bridge import BridgeUnavailable, RateGate
from iii_drone_supervision.visualization.controller import VisualizationController


PROFILE_DIR = Path(__file__).resolve().parents[1] / "config" / "visualization"


@dataclass
class _Snapshot:
    alive: bool
    pid: int | None
    start_count: int
    exit_count: int


class _FakeProcess:
    created: list = []

    def __init__(self, spec, profile_name, node, log):
        self.spec, self.profile_name, self.node, self.log = spec, profile_name, node, log
        self.alive = False
        self.starts = 0
        _FakeProcess.created.append(self)

    def start(self):
        self.alive = True
        self.starts += 1
        return {"success": True, "pid": 4242}

    def stop(self):
        self.alive = False
        return {"success": True}

    def snapshot(self):
        return _Snapshot(self.alive, 4242 if self.alive else None, self.starts, 0)


@pytest.fixture
def controller(monkeypatch):
    monkeypatch.setenv("III_VIZ_PROFILE_DIR", str(PROFILE_DIR))
    _FakeProcess.created = []
    return VisualizationController(
        lambda text: None,
        environment={"ROS_DOMAIN_ID": "42"},
        process_factory=_FakeProcess,
        check_executables=lambda profile: {"domain_bridge": "/bin/true"},
    )


def test_off_by_default_then_start_status_stop(controller):
    status = controller.status()
    assert status["forwarding"] is False and status["profile"] is None
    assert status["stack_domain"] == 42 and status["viz_domain"] == 43
    assert status["available_profiles"] == ["flight", "perception", "powerline"]

    started = controller.start("perception")
    assert started["ok"] and started["result"]["forwarding"] and started["result"]["profile"] == "perception"
    process = _FakeProcess.created[-1]
    assert process.spec.service_id == "viz_bridge"
    assert process.spec.autostart is False and process.spec.restart_on_exit is True
    command = process.spec.command("real")
    assert command.endswith("-m iii_drone_supervision.visualization.bridge --profile perception")
    assert process.node is None  # no readiness topics: nothing subscribes in the daemon
    topics = {topic["name"]: topic["max_rate_hz"] for topic in started["result"]["topics"]}
    assert topics["/sensor/mmwave/points"] == 10 and topics["/tf"] is None

    again = controller.start("perception")
    assert again["result"]["already_running"] is True and len(_FakeProcess.created) == 1

    stopped = controller.stop()
    assert stopped["ok"] and stopped["result"]["forwarding"] is False
    assert stopped["result"]["stopped_profile"] == "perception" and not process.alive
    assert controller.stop()["result"]["already_stopped"] is True


def test_another_profile_replaces_the_running_one(controller):
    controller.start("flight")
    first = _FakeProcess.created[-1]
    result = controller.start("powerline")
    assert result["result"]["replaced"] == "flight" and result["result"]["profile"] == "powerline"
    assert not first.alive and _FakeProcess.created[-1].alive


def test_refusals(controller, monkeypatch):
    refused = controller.start("nope")
    assert not refused["ok"] and refused["code"] == "VIZ_PROFILE_INVALID"
    assert "flight, perception, powerline" in refused["error"]

    same = VisualizationController(
        lambda text: None, environment={"ROS_DOMAIN_ID": "43"}, process_factory=_FakeProcess,
        check_executables=lambda profile: {},
    )
    assert same.start("flight")["code"] == "VIZ_DOMAIN_CONFLICT"

    def missing(profile):
        raise BridgeUnavailable("domain_bridge is not installed (ros-jazzy-domain-bridge)")

    absent = VisualizationController(
        lambda text: None, environment={"ROS_DOMAIN_ID": "42"}, process_factory=_FakeProcess,
        check_executables=missing,
    )
    result = absent.start("flight")
    assert result["code"] == "VIZ_BRIDGE_UNAVAILABLE" and "ros-jazzy-domain-bridge" in result["error"]
    assert absent.status()["forwarding"] is False
    assert viz.handle(None, {"command": "viz_status"})["code"] == "VIZ_UNAVAILABLE"
    assert viz.handle(controller, {"command": "viz_start"})["code"] == "VIZ_PROFILE_INVALID"


class _Manager:
    booted = True

    def status(self):
        return {"booted": True, "services": {}}


def _ask(path: str, request: dict) -> dict:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(5)
        client.connect(path)
        client.sendall((json.dumps(request) + "\n").encode())
        data = b""
        while not data.endswith(b"\n"):
            data += client.recv(4096)
    return json.loads(data)


def test_daemon_answers_viz_commands_at_once_and_reports_them_in_status(controller, tmp_path):
    path = str(tmp_path / "daemon.sock")
    server = _DaemonServer(path, _Manager(), None, controller)

    def queued(request):  # a lifecycle command would block here; viz never gets here
        raise AssertionError(f"queued: {request}")

    server.dispatch = queued
    thread = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
    thread.start()
    try:
        assert _ask(path, {"command": "viz_start", "profile": "perception"})["result"]["profile"] == "perception"
        assert _ask(path, {"command": "viz_status"})["result"]["forwarding"] is True
        assert _ask(path, {"command": "viz_start", "profile": "bad"})["code"] == "VIZ_PROFILE_INVALID"
        status = asyncio.run(_handle_request(_Manager(), {"command": "status"}, visualization=controller))
        assert status["result"]["visualization"]["profile"] == "perception"
        # The bridge is not a graph service: III's run state ignores it.
        assert "viz_bridge" not in status["result"]["services"]
        assert _ask(path, {"command": "viz_stop"})["result"]["forwarding"] is False
    finally:
        server.shutdown()
        server.server_close()
    status = asyncio.run(_handle_request(_Manager(), {"command": "status"}))
    assert status["result"]["visualization"] == {"forwarding": False, "available": False}


def test_rate_gate():
    now = [0.0]
    gate = RateGate(10.0, clock=lambda: now[0])
    passed = 0
    for _ in range(300):  # 30 Hz for 10 s
        passed += gate.allow()
        now[0] += 1 / 30
    assert 95 <= passed <= 101
