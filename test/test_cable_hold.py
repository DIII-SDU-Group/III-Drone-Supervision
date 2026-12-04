"""The cable hold: the one rule, the daemon's inputs, its command gate, its
flight controller reboot refusal and its status (cable_hold.py)."""

from __future__ import annotations

import asyncio
import math
from types import SimpleNamespace

import pytest

from iii_drone_supervision import cable_hold
from iii_drone_supervision.cable_hold import (
    CABLE_HOLD_CODE,
    CABLE_MISSION_MODES,
    GRIPPER_STATUS_CLOSED,
    GRIPPER_STATUS_MAX_AGE_S,
    GRIPPER_STATUS_OPEN,
    CableHoldInputs,
    active_mission_mode,
    cable_hold_reason,
    describe,
    gripper_closed,
    gripper_known_open,
)
from iii_drone_supervision.flight_data import px4_reboot
from iii_drone_supervision.flight_data.controller import CABLE_HOLD_GATED_COMMANDS, GATED_COMMANDS
from iii_drone_supervision.flight_data.ros_inputs import (
    InputState,
    RosInputSnapshot,
    awareness_on_cable,
    mission_inputs,
)
from iii_drone_supervision.system_daemon import (
    LIFECYCLE_COMMANDS,
    _handle_request,
    _kill_session,
    _px4_reboot,
)

from test_flight_data_controller import booted
from test_px4_reboot import FakeRebooter


CLOSED = CableHoldInputs(gripper_status=GRIPPER_STATUS_CLOSED, gripper_status_age_s=0.4)
OPEN = CableHoldInputs(gripper_status=GRIPPER_STATUS_OPEN, gripper_status_age_s=0.4)


# -- the rule ------------------------------------------------------------------------


def test_no_evidence_holds_nothing():
    inputs = CableHoldInputs()
    assert cable_hold_reason(inputs) is None
    assert not gripper_closed(inputs) and not gripper_known_open(inputs)
    assert cable_hold.gripper_status_label(inputs) == "unknown"


@pytest.mark.parametrize("age", [0.0, 0.4, 1.0, GRIPPER_STATUS_MAX_AGE_S])
def test_a_fresh_closed_gripper_holds(age):
    inputs = CableHoldInputs(gripper_status=GRIPPER_STATUS_CLOSED, gripper_status_age_s=age)
    reason = cable_hold_reason(inputs)
    assert reason is not None and reason.startswith("Cable hold: the gripper reports CLOSED (latched)")
    assert "--force does not override this" in reason
    assert "may be hanging on the cable" in reason
    assert gripper_closed(inputs) and not gripper_known_open(inputs)


@pytest.mark.parametrize("age", [GRIPPER_STATUS_MAX_AGE_S + 0.01, 3.0, 60.0, None, -1.0, math.nan, math.inf, "x"])
def test_a_stale_or_ageless_gripper_reading_is_unknown(age):
    for status in (GRIPPER_STATUS_CLOSED, GRIPPER_STATUS_OPEN):
        inputs = CableHoldInputs(gripper_status=status, gripper_status_age_s=age)
        assert cable_hold_reason(inputs) is None
        assert not gripper_closed(inputs) and not gripper_known_open(inputs)
        assert cable_hold.gripper_status_label(inputs) == "unknown"


def test_a_fresh_open_gripper_is_known_open_and_holds_nothing():
    assert gripper_known_open(OPEN) and not gripper_closed(OPEN)
    assert cable_hold_reason(OPEN) is None
    assert cable_hold.gripper_status_label(OPEN) == "open"


@pytest.mark.parametrize("status", [2, 7, 255, None])
def test_an_unexpected_board_value_is_neither_open_nor_closed(status):
    inputs = CableHoldInputs(gripper_status=status, gripper_status_age_s=0.1)
    assert not gripper_closed(inputs) and not gripper_known_open(inputs)
    assert cable_hold_reason(inputs) is None


def test_core_on_the_cable_holds_even_with_an_open_gripper():
    assert cable_hold_reason(CableHoldInputs(on_cable=False)) is None
    assert cable_hold_reason(CableHoldInputs(on_cable=None)) is None
    reason = cable_hold_reason(CableHoldInputs(gripper_status=0, gripper_status_age_s=0.1, on_cable=True))
    assert reason is not None and "Core reports the aircraft on the cable" in reason
    assert "gripper" not in reason.split(":")[1]


@pytest.mark.parametrize("mode", sorted(CABLE_MISSION_MODES))
def test_every_cable_mission_mode_holds(mode):
    reason = cable_hold_reason(CableHoldInputs(active_mission_mode=mode))
    assert reason is not None and f"the cable mission mode {mode} is active" in reason


@pytest.mark.parametrize("mode", ["inspection_demo", "mission", "", "   ", None, "reach_cable_x"])
def test_other_mission_modes_hold_nothing(mode):
    assert cable_hold_reason(CableHoldInputs(active_mission_mode=mode)) is None


def test_every_piece_of_evidence_is_named_once():
    reason = cable_hold_reason(
        CableHoldInputs(gripper_status=1, gripper_status_age_s=1.0, on_cable=True, active_mission_mode="cable_charging")
    )
    assert reason == (
        "Cable hold: the gripper reports CLOSED (latched); Core reports the aircraft on the cable; "
        "the cable mission mode cable_charging is active: " + cable_hold.NEVER_OVERRIDDEN
    )


def test_describe_is_what_clients_read():
    held = describe(CableHoldInputs(gripper_status=1, gripper_status_age_s=1.234, on_cable=None,
                                    active_mission_mode="leave_cable"))
    assert held["code"] == CABLE_HOLD_CODE == "III_CABLE_HOLD"
    assert held["held"] is True and held["reason"].startswith("Cable hold:")
    assert held["resolve"] == cable_hold.RESOLVE
    assert held["gripper_closed"] is True and held["gripper_known_open"] is False
    assert held["max_gripper_status_age_s"] == GRIPPER_STATUS_MAX_AGE_S
    assert held["inputs"] == {
        "gripper_status": 1, "gripper_status_label": "closed", "gripper_status_age_s": 1.23,
        "on_cable": None, "active_mission_mode": "leave_cable",
    }
    clear = describe(OPEN)
    assert clear["held"] is False and clear["reason"] is None and clear["resolve"] is None
    assert clear["gripper_known_open"] is True
    assert describe(CableHoldInputs(gripper_status=0, gripper_status_age_s=math.nan))["inputs"]["gripper_status_age_s"] is None


def test_the_active_mission_mode_prefers_a_cable_mode():
    modes = [
        SimpleNamespace(mode_key="inspection_demo", active=True, tree_running=True),
        SimpleNamespace(mode_key="cable_charging", active=False, tree_running=True),
        SimpleNamespace(mode_key="leave_cable", active=False, tree_running=False),
    ]
    assert active_mission_mode(modes) == "cable_charging"
    assert active_mission_mode(modes[:1]) == "inspection_demo"
    assert active_mission_mode([{"mode_key": "reach_cable", "active": True, "tree_running": False}]) == "reach_cable"
    assert active_mission_mode([{"mode_key": "reach_cable", "active": False, "tree_running": False}]) is None
    assert active_mission_mode([{"mode_key": "", "active": True}]) is None
    assert active_mission_mode([]) is None and active_mission_mode(None) is None


# -- the daemon's inputs -----------------------------------------------------------------


class Clock:
    def __init__(self):
        self.now = 50.0

    def __call__(self):
        return self.now


def test_the_inputs_carry_the_gripper_status_with_its_age():
    clock = Clock()
    state = InputState(3.0, clock)
    assert state.cable_hold_inputs() == CableHoldInputs()
    state.gripper(GRIPPER_STATUS_CLOSED)
    clock.now += 1.0
    inputs = state.cable_hold_inputs()
    assert inputs.gripper_status == 1 and inputs.gripper_status_age_s == pytest.approx(1.0)
    assert cable_hold_reason(inputs) is not None
    # The rule judges the age: past 2.5 s the CLOSED frame no longer holds,
    # while the cut policy (3 s) still knows it.
    clock.now += 2.0
    assert cable_hold_reason(state.cable_hold_inputs()) is None
    assert state.snapshot().gripper_closed is True
    # A bool is CLOSED/OPEN as before.
    state.gripper(False)
    assert state.cable_hold_inputs().gripper_status == GRIPPER_STATUS_OPEN
    assert gripper_known_open(state.cable_hold_inputs())
    assert state.snapshot().gripper_closed is False


def test_the_awareness_and_mission_mode_count_only_while_fresh():
    clock = Clock()
    state = InputState(3.0, clock)
    state.awareness(True)
    state.mission(True, "inspection", "cable_charging")
    inputs = state.cable_hold_inputs()
    assert inputs.on_cable is True and inputs.active_mission_mode == "cable_charging"
    assert state.snapshot() == RosInputSnapshot(mission_active=True, mission_id="inspection")
    clock.now += 3.5
    inputs = state.cable_hold_inputs()
    assert inputs.on_cable is None and inputs.active_mission_mode is None
    assert state.ages()["awareness"] == 3.5
    state.awareness(False)
    state.mission(False, "inspection", None)
    assert state.cable_hold_inputs() == CableHoldInputs(on_cable=False, active_mission_mode=None)


def test_the_mission_status_and_awareness_messages_are_parsed():
    message = SimpleNamespace(
        mission_active=True,
        active_catalog_id="cable-inspection",
        modes=[
            SimpleNamespace(mode_key="inspection_demo", active=True, tree_running=True),
            SimpleNamespace(mode_key="reach_cable", active=False, tree_running=True),
        ],
    )
    assert mission_inputs(message) == (True, "cable-inspection", "reach_cable")
    assert mission_inputs(SimpleNamespace(mission_active=False, active_catalog_id="", modes=[])) == (False, "", None)
    assert awareness_on_cable(SimpleNamespace(drone_location=3)) is True
    for location in (0, 1, 2, None, "x"):
        assert awareness_on_cable(SimpleNamespace(drone_location=location)) is False


# -- the daemon's flight data: command gate, reboot and status ----------------------------


class HoldInputs:
    """The ROS inputs with cable hold evidence."""

    def __init__(self, inputs=CableHoldInputs(), *, running=True):
        self.value = RosInputSnapshot()
        self.hold = inputs
        self.running = running

    def snapshot(self):
        return self.value

    def cable_hold_inputs(self):
        if isinstance(self.hold, Exception):
            raise self.hold
        return self.hold

    def start(self):
        pass

    def stop(self):
        pass


def _harness(tmp_path, inputs=CableHoldInputs(), **kwargs):
    harness = booted(tmp_path)
    harness.hold_inputs = HoldInputs(inputs, **kwargs)
    harness.controller._ros_inputs = harness.hold_inputs
    rebooters = []

    def factory(link, **options):
        rebooters.append(FakeRebooter(link, **options))
        return rebooters[-1]

    harness.controller._rebooter_factory = factory
    harness.rebooters = rebooters
    return harness


HELD = {
    "gripper closed": CLOSED,
    "on the cable": CableHoldInputs(on_cable=True),
    "cable mode": CableHoldInputs(active_mission_mode="cable_charging"),
}
NOT_HELD = {
    "nothing known": CableHoldInputs(),
    "gripper open": OPEN,
    "stale closed gripper": CableHoldInputs(gripper_status=1, gripper_status_age_s=GRIPPER_STATUS_MAX_AGE_S + 0.5),
    "off the cable": CableHoldInputs(on_cable=False, active_mission_mode="inspection_demo"),
}


def test_the_gated_commands_are_every_command_that_stops_something():
    assert set(CABLE_HOLD_GATED_COMMANDS) == {
        "stop", "restart", "shutdown", "service_start", "service_stop", "service_restart",
    }
    assert set(CABLE_HOLD_GATED_COMMANDS) | {"boot", "start"} == set(LIFECYCLE_COMMANDS)


@pytest.mark.parametrize("evidence", sorted(HELD))
@pytest.mark.parametrize("command", CABLE_HOLD_GATED_COMMANDS)
def test_a_held_aircraft_refuses_every_stopping_command(tmp_path, evidence, command):
    harness = _harness(tmp_path, HELD[evidence])
    refusal = harness.controller.command_gate(command)
    assert refusal["ok"] is False and refusal["code"] == CABLE_HOLD_CODE
    assert refusal["error"].startswith("Cable hold:") and "--force does not override" in refusal["error"]
    assert refusal["cable_hold"]["held"] is True and refusal["cable_hold"]["available"] is True


@pytest.mark.parametrize("evidence", sorted(HELD))
@pytest.mark.parametrize("command", ["boot", "start", "kill_session", "status", "ping", "list_nodes"])
def test_a_held_aircraft_still_boots_starts_and_reads(tmp_path, evidence, command):
    harness = _harness(tmp_path, HELD[evidence])
    assert harness.controller.command_gate(command) is None


@pytest.mark.parametrize("evidence", sorted(NOT_HELD))
@pytest.mark.parametrize("command", CABLE_HOLD_GATED_COMMANDS)
def test_without_fresh_evidence_nothing_is_held(tmp_path, evidence, command):
    harness = _harness(tmp_path, NOT_HELD[evidence])
    assert harness.controller.command_gate(command) is None


def test_a_cable_hold_reading_that_fails_holds(tmp_path):
    harness = _harness(tmp_path, RuntimeError("broken reader"))
    refusal = harness.controller.command_gate("stop")
    assert refusal["code"] == CABLE_HOLD_CODE and "could not read the cable hold (broken reader)" in refusal["error"]
    status = harness.controller.status()["cable_hold"]
    assert status["held"] is True and status["available"] is False


def test_the_cable_hold_is_in_the_flight_data_status(tmp_path):
    harness = _harness(tmp_path, CLOSED)
    status = harness.controller.status()["cable_hold"]
    assert status["held"] is True and status["available"] is True and status["source"] == "system_daemon"
    assert status["inputs"]["gripper_status_label"] == "closed"
    harness.hold_inputs.hold = OPEN
    status = harness.controller.status()["cable_hold"]
    assert status["held"] is False and status["gripper_known_open"] is True and status["error"] is None
    harness.hold_inputs.running = False
    status = harness.controller.status()["cable_hold"]
    assert status["available"] is False and "not running" in status["error"]


def test_inputs_without_cable_hold_evidence_read_as_nothing_known(tmp_path):
    harness = booted(tmp_path)  # FakeInputs: no cable_hold_inputs, no running flag
    assert harness.controller.cable_hold_inputs() == CableHoldInputs()
    assert harness.controller.command_gate("stop") is None
    assert harness.controller.status()["cable_hold"]["available"] is False


@pytest.mark.parametrize("evidence", sorted(HELD))
def test_the_flight_controller_never_reboots_on_the_cable_even_forced(tmp_path, evidence):
    harness = _harness(tmp_path, HELD[evidence])
    check = harness.controller.request_px4_reboot(check=True)
    assert check["allowed"] is False and check["blocking"] == [px4_reboot.CABLE_HOLD]
    hold = next(item for item in check["refusals"] if item["code"] == CABLE_HOLD_CODE)
    assert hold["overridable"] is False and hold["resolve"] == cable_hold.RESOLVE
    for force in (False, True):
        refused = harness.controller.request_px4_reboot(force=force)
        assert refused["ok"] is False and refused["code"] == px4_reboot.PX4_REBOOT_REFUSED
        assert refused["blocking"] == [px4_reboot.CABLE_HOLD]
        assert refused["error"].startswith("Cable hold:")
    assert harness.rebooters == []
    # Together with an unread vehicle state, force overrides only the latter.
    harness.link.armed = None
    forced = harness.controller.request_px4_reboot(force=True)
    assert forced["ok"] is False and forced["blocking"] == [px4_reboot.CABLE_HOLD]


def test_the_flight_controller_reboots_once_the_hold_clears(tmp_path):
    harness = _harness(tmp_path, CLOSED)
    assert harness.controller.request_px4_reboot()["ok"] is False
    harness.hold_inputs.hold = OPEN
    accepted = harness.controller.request_px4_reboot()
    assert accepted["ok"] is True and accepted["refusals"] == []


def test_the_refusals_name_the_hold_beside_the_other_reasons():
    found = px4_reboot.refusals(
        telemetry=SimpleNamespace(connected=True, armed=False, in_air=False, landed_state="ON_GROUND"),
        cable_hold="Cable hold: x",
        running=["charger_gripper"],
    )
    assert [item.code for item in found] == [px4_reboot.CABLE_HOLD, px4_reboot.III_RUNNING]
    assert px4_reboot.blocking(found, force=True) == found


# -- the daemon's socket commands ---------------------------------------------------------


class _Manager:
    booted = True

    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        if name in {"boot", "start", "stop", "restart", "shutdown_runtime", "service_start", "service_stop",
                    "service_restart"}:
            def call(*args, **kwargs):
                self.calls.append(name)
                return {"success": True}
            return call
        raise AttributeError(name)

    def runtime_snapshot(self):
        return {"booted": True, "active": True}

    def running_entities(self):
        return set()


REQUESTS = {
    "stop": {"command": "stop", "cleanup": True, "select_nodes": [], "include_dependencies": False},
    "restart": {"command": "restart", "cold": False, "select_nodes": [], "include_dependencies": False},
    "restart_cold": {"command": "restart", "cold": True, "select_nodes": [], "include_dependencies": False},
    "restart_selected": {"command": "restart", "cold": False, "select_nodes": ["charger_gripper"],
                         "include_dependencies": True},
    "stop_selected": {"command": "stop", "cleanup": False, "select_nodes": ["charger_gripper"],
                      "include_dependencies": False},
    "shutdown": {"command": "shutdown", "select_nodes": [], "include_dependencies": False},
    "service_start": {"command": "service_start", "service_id": "micro_ros_agent"},
    "service_stop": {"command": "service_stop", "service_id": "micro_ros_agent"},
    "service_restart": {"command": "service_restart", "service_id": "micro_ros_agent"},
}


@pytest.mark.parametrize("name", sorted(REQUESTS))
def test_the_daemon_refuses_every_stopping_request_while_held(tmp_path, name):
    harness = _harness(tmp_path, CLOSED)
    manager = _Manager()
    response = asyncio.run(_handle_request(manager, dict(REQUESTS[name]), harness.controller))
    assert response["ok"] is False and response["code"] == CABLE_HOLD_CODE
    assert manager.calls == []
    harness.hold_inputs.hold = OPEN
    response = asyncio.run(_handle_request(manager, dict(REQUESTS[name]), harness.controller))
    assert response["ok"] is True and len(manager.calls) == 1


def test_the_daemon_boots_and_starts_while_held(tmp_path):
    harness = _harness(tmp_path, CLOSED)
    manager = _Manager()
    boot = asyncio.run(_handle_request(manager, {"command": "boot", "profile": "real"}, harness.controller))
    start = asyncio.run(_handle_request(
        manager, {"command": "start", "activate": True, "select_nodes": [], "include_dependencies": False},
        harness.controller))
    assert boot["ok"] is True and start["ok"] is True and manager.calls == ["boot", "start"]
    # kill_session only closes the tmux log viewers.
    assert _kill_session(harness.controller) == {"ok": True, "result": {"allowed": True}}


def test_the_daemon_reports_the_hold_in_its_runtime_status_and_on_its_own(tmp_path):
    harness = _harness(tmp_path, CLOSED)
    manager = _Manager()
    runtime_status = asyncio.run(_handle_request(manager, {"command": "runtime_status"}, harness.controller))
    assert runtime_status["result"]["booted"] is True
    assert runtime_status["result"]["cable_hold"]["held"] is True
    hold = asyncio.run(_handle_request(manager, {"command": "cable_hold"}, harness.controller))
    assert hold["ok"] is True and hold["result"]["cable_hold"]["reason"].startswith("Cable hold:")
    # Without flight data nothing can be read.
    alone = asyncio.run(_handle_request(manager, {"command": "cable_hold"}, None))["result"]["cable_hold"]
    assert alone["available"] is False and alone["held"] is False


def test_the_daemon_px4_reboot_refuses_on_the_cable_even_forced(tmp_path):
    harness = _harness(tmp_path, CableHoldInputs(on_cable=True))
    for force in (False, True):
        response = _px4_reboot(_Manager(), harness.controller, {"force": force})
        assert response["ok"] is False and response["blocking"] == [px4_reboot.CABLE_HOLD]
    assert _px4_reboot(_Manager(), harness.controller, {"check": True})["result"]["allowed"] is False
    assert harness.rebooters == []


def test_the_px4_log_gate_is_unchanged_beside_the_hold():
    # The download refusals still cover boot/start/restart/shutdown/kill_session.
    assert GATED_COMMANDS == ("boot", "start", "restart", "shutdown", "kill_session")
