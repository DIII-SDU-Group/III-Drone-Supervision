"""The flight controller reboot (``iii px4 reboot``): refusals, the reboot
through the PX4 link, the daemon command, the flight data timeline and cuts."""

from __future__ import annotations

import asyncio
import threading
import time
from types import SimpleNamespace

import pytest

from iii_drone_supervision.flight_data import layout, px4_reboot
from iii_drone_supervision.flight_data.px4_link import Px4Link, Px4Telemetry
from iii_drone_supervision.flight_data.px4_reboot import Px4Rebooter, Refusal, blocking, refusals
from iii_drone_supervision.flight_data.record import read_timeline
from iii_drone_supervision.flight_data.ros_inputs import RosInputSnapshot
from iii_drone_supervision.system_daemon import _DaemonRuntime, _handle_request, _px4_reboot
from px4_fakes import FakeSystem, wait_until
from test_flight_data_controller import booted, events

GROUND = Px4Telemetry(connected=True, armed=False, in_air=False, landed_state="ON_GROUND")


def codes(found):
    return [refusal.code for refusal in found]


# -- refusals ------------------------------------------------------------------------


def test_a_disarmed_landed_idle_aircraft_may_reboot():
    assert refusals(telemetry=GROUND, inputs=RosInputSnapshot(mission_active=False, custom_operation_active=False),
                    px4_log={"blocking": False}) == []


@pytest.mark.parametrize(
    "telemetry, code",
    [
        (Px4Telemetry(connected=True, armed=True, in_air=False, landed_state="ON_GROUND"), px4_reboot.VEHICLE_ARMED),
        (Px4Telemetry(connected=True, armed=False, in_air=True, landed_state="IN_AIR"), px4_reboot.VEHICLE_NOT_LANDED),
        (Px4Telemetry(connected=True, armed=False, in_air=False, landed_state="LANDING"), px4_reboot.VEHICLE_NOT_LANDED),
        (Px4Telemetry(connected=False), px4_reboot.LINK_DOWN),
    ],
)
def test_force_never_overrides_an_armed_or_flying_aircraft_or_a_silent_px4(telemetry, code):
    found = refusals(telemetry=telemetry, link_error="no heartbeat")
    assert codes(found) == [code]
    assert codes(blocking(found, force=True)) == [code]
    assert found[0].resolve


def test_force_overrides_only_a_state_px4_has_not_reported():
    found = refusals(telemetry=Px4Telemetry(connected=True, armed=None, in_air=False))
    assert codes(found) == [px4_reboot.VEHICLE_STATE_UNKNOWN]
    assert found[0].overridable and "armed" in found[0].reason
    assert blocking(found, force=False) == found
    assert blocking(found, force=True) == []


def test_every_activity_refuses_with_how_to_resolve_it():
    found = refusals(
        telemetry=GROUND,
        inputs=RosInputSnapshot(mission_active=True, mission_id="opti-track-hover",
                                custom_operation_active=True, custom_operation_id="hover"),
        px4_log={"blocking": True, "file": "a.ulg"},
        px4_log_message=lambda log: f"PX4 log still downloading: {log['file']}",
        lifecycle=["start"],
        running=["mission_executor", "micro_ros_agent"],
        reboot={"active": True, "state": "returning"},
    )
    assert codes(found) == [
        px4_reboot.REBOOT_RUNNING, px4_reboot.MISSION_ACTIVE, px4_reboot.CUSTOM_OPERATION_ACTIVE,
        px4_reboot.PX4_LOG_DOWNLOADING, px4_reboot.LIFECYCLE_BUSY, px4_reboot.III_RUNNING,
    ]
    by_code = {refusal.code: refusal for refusal in found}
    assert "opti-track-hover" in by_code[px4_reboot.MISSION_ACTIVE].reason
    assert "a.ulg" in by_code[px4_reboot.PX4_LOG_DOWNLOADING].reason
    assert "`start`" in by_code[px4_reboot.LIFECYCLE_BUSY].reason
    assert "iii system stop" in by_code[px4_reboot.III_RUNNING].resolve
    assert "--restart-iii" in by_code[px4_reboot.III_RUNNING].resolve
    # None of them gives way to --force.
    assert blocking(found, force=True) == found


# -- the reboot through a real Px4Link on a fake PX4 ---------------------------------------


@pytest.fixture
def link():
    system = FakeSystem()
    link = Px4Link(system_factory=lambda a, p: system, backoff_initial_s=0.01, backoff_max_s=0.02, heartbeat_timeout_s=0.1)
    link.system = system
    link.start()
    assert wait_until(lambda: link.connected and link.telemetry().armed is False)
    yield link
    link.stop()


def _rebooter(link, seen, **kwargs):
    options = dict(drop_timeout_s=3.0, return_timeout_s=3.0, parameter_timeout_s=3.0, poll_s=0.01,
                   refused_drop_window_s=0.3, sleep=lambda seconds: time.sleep(min(seconds, 0.02)))
    options.update(kwargs)
    return Px4Rebooter(link, on_event=lambda name, fields: seen.append((name, fields)), **options)


def test_the_reboot_goes_through_the_link_and_follows_px4_back(link):
    seen = []
    rebooter = _rebooter(link, seen, after_return=lambda: {"source": "onboard computer"})
    before = link.connected_since()

    status = rebooter.start()
    assert status["active"] is True and status["state"] == "sending"
    assert wait_until(lambda: rebooter.status()["state"] in ("done", "failed"), 5)

    status = rebooter.status()
    assert status["state"] == "done", status
    assert status["active"] is False and status["error"] is None
    assert link.system.vehicle.reboots == 1
    assert status["link_dropped_after_seconds"] is not None
    assert status["heartbeat_after_seconds"] >= 0.1
    assert status["parameters_after_seconds"] >= status["heartbeat_after_seconds"]
    assert status["clock"] == {"source": "onboard computer"}
    assert link.connected_since() not in (None, before)
    assert link.system.param.reads and link.system.param.reads[-1] == px4_reboot.PROBE_PARAMETER
    assert [name for name, _ in seen] == ["px4_reboot", "px4_reboot_completed"]
    assert seen[0][1] == {"forced": False}
    assert seen[1][1]["seconds"] == status["seconds"]


def test_a_refused_reboot_fails_without_waiting_for_a_return(link):
    seen = []
    link.system.vehicle.deny_reboot = "COMMAND_DENIED"
    rebooter = _rebooter(link, seen)
    rebooter.start()
    assert wait_until(lambda: rebooter.status()["state"] == "failed", 5)
    assert "did not take the reboot: COMMAND_DENIED" in rebooter.status()["error"]
    assert [name for name, _ in seen] == ["px4_reboot", "px4_reboot_failed"]
    assert link.connected


def test_a_px4_that_does_not_come_back_fails_with_what_to_check(link):
    seen = []
    link.system.vehicle.reboot_returns = False
    rebooter = _rebooter(link, seen, return_timeout_s=0.5)
    rebooter.start()
    assert wait_until(lambda: rebooter.status()["state"] == "failed", 5)
    error = rebooter.status()["error"]
    assert "heartbeat did not return" in error and "power-cycle" in error
    assert seen[-1][0] == "px4_reboot_failed"


def test_parameters_that_do_not_answer_fail_the_reboot(link):
    seen = []
    link.system.vehicle.param_delay_s = 60.0
    rebooter = _rebooter(link, seen, parameter_timeout_s=0.3)
    rebooter.start()
    assert wait_until(lambda: rebooter.status()["state"] == "failed", 5)
    assert "parameters did not answer" in rebooter.status()["error"]
    assert rebooter.status()["heartbeat_after_seconds"] is not None


def test_only_one_reboot_runs_at_a_time(link):
    rebooter = _rebooter(link, [], spawn=lambda target, *args: None)
    rebooter.start()
    with pytest.raises(RuntimeError, match="already running"):
        rebooter.start()


# -- the flight data controller ---------------------------------------------------------


class FakeRebooter:
    def __init__(self, link, *, on_event, after_return):
        self.on_event = on_event
        self.after_return = after_return
        self.started = []
        self.state = {"active": False, "state": "idle", "id": None}

    @property
    def active(self):
        return bool(self.state["active"])

    def status(self):
        return dict(self.state)

    def start(self, *, forced=False, overridden=()):
        self.started.append((forced, list(overridden)))
        self.state = {"active": True, "state": "sending", "id": len(self.started), "forced": forced}
        self.on_event("px4_reboot", {"forced": forced})
        return self.status()

    def finish(self, seconds=12.3):
        self.state = {"active": False, "state": "done", "id": len(self.started), "seconds": seconds}
        self.on_event("px4_reboot_completed", {"seconds": seconds})


def _controller(tmp_path):
    harness = booted(tmp_path)
    rebooters = []

    def factory(link, **options):
        rebooters.append(FakeRebooter(link, **options))
        return rebooters[-1]

    harness.controller._rebooter_factory = factory
    harness.rebooters = rebooters
    return harness


def test_the_controller_reboots_only_when_nothing_holds_it(tmp_path):
    harness = _controller(tmp_path)
    harness.inputs.set(mission_active=True, mission_id="m1")
    check = harness.controller.request_px4_reboot(check=True)
    assert check["ok"] is True and check["allowed"] is False
    assert check["blocking"] == [px4_reboot.MISSION_ACTIVE]

    refused = harness.controller.request_px4_reboot(running=["mission_executor"])
    assert refused["ok"] is False and refused["code"] == px4_reboot.PX4_REBOOT_REFUSED
    assert refused["blocking"] == [px4_reboot.MISSION_ACTIVE, px4_reboot.III_RUNNING]
    assert "mission m1 is active" in refused["error"]
    assert harness.rebooters == []

    harness.inputs.set(mission_active=False)
    harness.downloader.state.update(blocking=True, state="downloading", file="a.ulg")
    assert harness.controller.request_px4_reboot()["blocking"] == [px4_reboot.PX4_LOG_DOWNLOADING]
    harness.downloader.state.update(blocking=False, state="idle")
    assert harness.controller.request_px4_reboot(lifecycle=["boot"])["blocking"] == [px4_reboot.LIFECYCLE_BUSY]

    accepted = harness.controller.request_px4_reboot()
    assert accepted["ok"] is True and accepted["allowed"] is True and accepted["refusals"] == []
    assert harness.rebooters[0].started == [(False, [])]


def test_a_perched_aircraft_may_reboot_its_flight_controller(tmp_path):
    # Hanging disarmed on the cable with the gripper CLOSED: only the
    # rules that existed before the cable hold apply (here none: no mission,
    # III stopped). The gripper board keeps its state through a PX4 reboot.
    assert refusals(telemetry=GROUND, inputs=RosInputSnapshot(mission_active=False, custom_operation_active=False,
                                                               gripper_closed=True),
                    px4_log={"blocking": False}) == []
    harness = _controller(tmp_path)
    harness.inputs.set(gripper_closed=True)
    accepted = harness.controller.request_px4_reboot()
    assert accepted["ok"] is True and accepted["allowed"] is True and accepted["refusals"] == []
    assert harness.rebooters[0].started == [(False, [])]


def test_force_proceeds_on_an_unread_state_and_never_on_an_armed_one(tmp_path):
    harness = _controller(tmp_path)
    harness.link.armed = None
    assert harness.controller.request_px4_reboot()["blocking"] == [px4_reboot.VEHICLE_STATE_UNKNOWN]
    forced = harness.controller.request_px4_reboot(force=True)
    assert forced["ok"] is True
    assert harness.rebooters[0].started == [(True, [px4_reboot.VEHICLE_STATE_UNKNOWN])]

    harness.rebooters[0].finish()
    harness.link.armed = True
    armed = harness.controller.request_px4_reboot(force=True)
    assert armed["ok"] is False and armed["blocking"] == [px4_reboot.VEHICLE_ARMED]
    harness.link.armed, harness.link.connected = False, False
    silent = harness.controller.request_px4_reboot(force=True)
    assert silent["ok"] is False and silent["blocking"] == [px4_reboot.LINK_DOWN]


def test_the_reboot_is_on_the_timeline_and_gates_starts_but_never_cuts(tmp_path):
    harness = _controller(tmp_path)
    flight = harness.record()
    harness.step(armed=False)
    assert harness.controller.request_px4_reboot()["ok"] is True
    rebooter = harness.rebooters[0]

    # While it runs, nothing starts III against a missing PX4; stops still go.
    refusal = harness.controller.command_gate("start")
    assert refusal["code"] == px4_reboot.PX4_REBOOT_IN_PROGRESS and "rebooting" in refusal["error"]
    assert harness.controller.command_gate("boot")["code"] == px4_reboot.PX4_REBOOT_IN_PROGRESS
    assert harness.controller.command_gate("stop") is None
    assert harness.controller.request_px4_reboot()["blocking"] == [px4_reboot.REBOOT_RUNNING]
    assert harness.controller.status()["px4_reboot"]["state"] == "sending"

    # PX4 goes quiet and comes back disarmed: no cut, no new flight, no arm events.
    for _ in range(20):
        harness.step(connected=False)
    for _ in range(5):
        harness.step(connected=True, armed=False, in_air=False)
    rebooter.finish(9.5)
    assert harness.controller.command_gate("start") is None
    assert harness.record() is flight
    assert len(harness.flights()) == 1
    timeline = read_timeline(flight.path / layout.TIMELINE_FILE)
    reboot_events = [event for event in timeline if event["event"].startswith("px4_reboot")]
    assert [event["event"] for event in reboot_events] == ["px4_reboot", "px4_reboot_completed"]
    assert reboot_events[1]["seconds"] == 9.5
    assert not {"disarmed", "armed", "flight_closed", "landed", "takeoff"} & set(events(flight.path))


def test_after_the_reboot_the_clock_keeper_checks_at_once(tmp_path):
    harness = _controller(tmp_path)

    class Keeper:
        enabled = True
        checks = 0

        def check_now(self):
            Keeper.checks += 1

        def status(self):
            return {"source": "onboard computer", "detail": "PX4 is 0.3 s behind of UTC", "offset_seconds": -0.3,
                    "last_set_at": "2026-12-02T14:03:00Z", "last_error": None, "enabled": True}

        def stop(self):
            pass

    harness.controller._keeper = Keeper()
    clock = harness.controller._after_reboot()
    assert Keeper.checks == 1
    # PX4's logs are listed again unless the listing when the link returned succeeded.
    assert ("list_unless_listed", "the flight controller rebooted") in harness.downloader.calls
    assert clock["source"] == "onboard computer" and clock["last_set_at"] == "2026-12-02T14:03:00Z"
    harness.controller._keeper = SimpleNamespace(enabled=False)
    assert harness.controller._after_reboot()["source"] == "not managed"


# -- the daemon command -------------------------------------------------------------------


class _Manager:
    def __init__(self, running=()):
        self.running = set(running)
        self.lifecycle_seen = None
        self.runtime = None

    def running_entities(self):
        return set(self.running)

    def start(self, **kwargs):
        self.lifecycle_seen = self.runtime.lifecycle_commands() if self.runtime else None
        return {"success": True}


def test_the_daemon_refuses_while_iii_runs_and_answers_status(tmp_path):
    harness = _controller(tmp_path)
    manager = _Manager(running=["mission_executor"])
    refused = _px4_reboot(manager, harness.controller, {"command": "px4_reboot"})
    assert refused["ok"] is False and refused["code"] == px4_reboot.PX4_REBOOT_REFUSED
    assert refused["iii_running"] == ["mission_executor"]
    assert refused["refusals"][0]["code"] == px4_reboot.III_RUNNING

    check = _px4_reboot(manager, harness.controller, {"command": "px4_reboot", "check": True})
    assert check == {"ok": True, "result": {**{k: v for k, v in check["result"].items()}}}
    assert check["result"]["allowed"] is False

    manager.running.clear()
    busy = _px4_reboot(manager, harness.controller, {"command": "px4_reboot"}, lifecycle=["stop"])
    assert busy["code"] == px4_reboot.PX4_REBOOT_REFUSED and "`stop`" in busy["error"]

    accepted = asyncio.run(_handle_request(manager, {"command": "px4_reboot", "force": False}, harness.controller))
    assert accepted["ok"] is True and accepted["result"]["px4_reboot"]["state"] == "sending"
    status = asyncio.run(_handle_request(manager, {"command": "px4_reboot_status"}, harness.controller))
    assert status == {"ok": True, "result": {"px4_reboot": {"active": True, "state": "sending", "id": 1,
                                                            "forced": False}}}
    start = {"command": "start", "activate": True, "select_nodes": [], "include_dependencies": False}
    assert asyncio.run(_handle_request(manager, start, harness.controller))["code"] == px4_reboot.PX4_REBOOT_IN_PROGRESS


def test_without_flight_data_the_daemon_cannot_reboot():
    assert _px4_reboot(_Manager(), None, {"command": "px4_reboot"})["code"] == px4_reboot.PX4_REBOOT_REFUSED
    status = asyncio.run(_handle_request(_Manager(), {"command": "px4_reboot_status"}))
    assert status["result"]["px4_reboot"]["state"] == "unavailable"


def test_the_daemon_knows_which_lifecycle_command_is_queued_or_running():
    manager = _Manager()
    runtime = _DaemonRuntime(manager)
    manager.runtime = runtime
    loop_thread = threading.Thread(target=lambda: asyncio.run(runtime.run()), daemon=True)
    loop_thread.start()
    try:
        reply = runtime.dispatch({"command": "start", "activate": True, "select_nodes": [],
                                  "include_dependencies": False, "daemon_timeout_sec": 5})
        assert reply["ok"] is True
        assert manager.lifecycle_seen == ["start"]
        assert runtime.lifecycle_commands() == []
        runtime.dispatch({"command": "ping", "daemon_timeout_sec": 5})
        assert runtime.lifecycle_commands() == []
    finally:
        runtime.stop()
        loop_thread.join(2.0)


def test_the_flight_controller_reboot_holds_arming_while_it_runs(tmp_path):
    harness = _controller(tmp_path)
    calls = []
    harness.controller._arming_holds = SimpleNamespace(
        hold=lambda name, reason: calls.append(("hold", name, reason)),
        release=lambda name: calls.append(("release", name)),
    )
    accepted = harness.controller.request_px4_reboot()
    assert accepted["ok"] is True
    assert calls == [("hold", "px4_reboot", "flight controller reboot running")]
    assert harness.rebooters[0].active
    harness.controller.tick()
    assert len(calls) == 1  # still held, not placed again
    harness.rebooters[0].finish()
    harness.controller.tick()
    assert calls[-1] == ("release", "px4_reboot")
