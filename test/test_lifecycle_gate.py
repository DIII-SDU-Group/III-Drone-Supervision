"""Lifecycle commands refused in flight and while others hold arming (arming audit D1, D9).

The daemon's rule, read on the Pi right before a queued command runs; the CLI,
the Runtime API (GUI) and the MCP all reach it through the daemon socket, so
every entry point gets the same answer. The vehicle state is faked.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
import time

import pytest

from iii_drone_supervision import lifecycle_gate
from iii_drone_supervision.arming_holds import AuthorityStatus, HeldEntry
from iii_drone_supervision.flight_data.px4_link import Px4Telemetry
from iii_drone_supervision.system_daemon import _DaemonRuntime, _handle_request, _lifecycle_check


DISARMED = Px4Telemetry(connected=True, armed=False, in_air=False, landed_state="ON_GROUND")
ARMED = Px4Telemetry(connected=True, armed=True, in_air=False, landed_state="ON_GROUND")
IN_AIR = Px4Telemetry(connected=True, armed=False, in_air=True, landed_state="IN_AIR")
NO_STATE = Px4Telemetry(connected=True, armed=None, in_air=None)
NO_LINK = Px4Telemetry(connected=False)


class Manager:
    """The daemon's manager, booted with a profile; records what ran."""

    def __init__(self, profile="real"):
        self.booted = True
        self._profile_name = profile
        self.ran = []

    def _record(self, name, kwargs):
        self.ran.append(name)
        return {"success": True, **kwargs}

    def boot(self, profile, reason=None):
        return self._record("boot", {"profile": profile})

    def start(self, **kwargs):
        return self._record("start", kwargs)

    def stop(self, **kwargs):
        return self._record("stop", kwargs)

    def restart(self, **kwargs):
        return self._record("restart", kwargs)

    def shutdown_runtime(self, **kwargs):
        return self._record("shutdown", kwargs)

    def service_start(self, service_id):
        return self._record("service_start", {"service": service_id})

    def service_stop(self, service_id):
        return self._record("service_stop", {"service": service_id})

    def service_restart(self, service_id):
        return self._record("service_restart", {"service": service_id})


class FlightData:
    def __init__(self, telemetry, link_error=None):
        self.telemetry = telemetry
        self.link_error = link_error

    def vehicle_telemetry(self):
        return self.telemetry, self.link_error

    def command_gate(self, command):
        return None


@dataclass
class Holds:
    """The daemon's arming hold client: the authority's status and the operation holds."""

    holds: tuple = ()
    received_at: float | None = None
    acquired: list = field(default_factory=list)

    def authority(self):
        if self.received_at is None:
            return None
        return AuthorityStatus(received_at=self.received_at, px4_registered=True, holds=self.holds)

    def acquire(self, name, reason, timeout_s):
        owner = f"system_daemon/{name}/{len(self.acquired) + 1}"
        self.acquired.append(owner)
        return owner

    def release_owner(self, owner):
        pass

    def unreachable(self):
        return None


def held(owner, reason="held"):
    return HeldEntry(owner, reason, 1.0, 10.0, 9.0, True)


WHOLE = {"select_nodes": [], "include_dependencies": False}
REQUESTS = {
    "stop": {"command": "stop", "cleanup": True, **WHOLE},
    "restart": {"command": "restart", "cold": False, **WHOLE},
    "restart_cold": {"command": "restart", "cold": True, **WHOLE},
    "shutdown": {"command": "shutdown", **WHOLE},
    "service_stop_agent": {"command": "service_stop", "service_id": "micro_ros_agent"},
    "service_restart_agent": {"command": "service_restart", "service_id": "micro_ros_agent"},
    "service_stop_authority": {"command": "service_stop", "service_id": "arming_authority"},
    "service_restart_authority": {"command": "service_restart", "service_id": "arming_authority"},
    "stop_selected_authority": {"command": "stop", "cleanup": True, "select_nodes": ["arming_authority"],
                                "include_dependencies": False},
}
NEVER_REFUSED = {
    "boot": {"command": "boot", "profile": "real"},
    "start": {"command": "start", "activate": True, **WHOLE},
    "stop_selected": {"command": "stop", "cleanup": True, "select_nodes": ["charger_gripper"],
                      "include_dependencies": False},
    "restart_selected": {"command": "restart", "cold": False, "select_nodes": ["charger_gripper"],
                         "include_dependencies": False},
    "restart_selected_cold": {"command": "restart", "cold": True, "select_nodes": ["charger_gripper"],
                              "include_dependencies": False},
    "start_selected": {"command": "start", "activate": True, "select_nodes": ["charger_gripper"],
                       "include_dependencies": False},
    "service_start_agent": {"command": "service_start", "service_id": "micro_ros_agent"},
    "service_start_authority": {"command": "service_start", "service_id": "arming_authority"},
    "service_restart_relay": {"command": "service_restart", "service_id": "opti_track_pose_relay"},
    "service_restart_configuration_server": {"command": "service_restart", "service_id": "configuration_server"},
}


def run(manager, request, telemetry, holds=None, link_error=None):
    return asyncio.run(_handle_request(manager, dict(request), FlightData(telemetry, link_error),
                                       arming_holds=holds))


@pytest.mark.parametrize("name", sorted(REQUESTS))
@pytest.mark.parametrize("profile", ["real", "opti_track"])
@pytest.mark.parametrize("telemetry", [ARMED, IN_AIR], ids=["armed", "in_air"])
def test_flight_gated_commands_are_refused_armed_or_in_air_and_force_never_overrides(name, profile, telemetry):
    for force in (False, True):
        manager = Manager(profile)
        response = run(manager, {**REQUESTS[name], "force": force}, telemetry)
        assert response["ok"] is False, (name, force)
        assert response["code"] == lifecycle_gate.REFUSED_IN_FLIGHT
        assert response["overridable"] is False
        assert manager.ran == []


@pytest.mark.parametrize("name", sorted(REQUESTS))
def test_an_unknown_vehicle_state_is_refused_unless_forced(name):
    for telemetry, error in ((NO_STATE, None), (NO_LINK, "connection refused")):
        manager = Manager("real")
        response = run(manager, REQUESTS[name], telemetry, link_error=error)
        assert response["ok"] is False and response["overridable"] is True
        assert response["refusals"][0]["code"] == "VEHICLE_STATE_UNKNOWN"
        forced = run(manager, {**REQUESTS[name], "force": True}, telemetry, link_error=error)
        assert forced["ok"] is True, name


@pytest.mark.parametrize("name", sorted(REQUESTS))
def test_disarmed_and_landed_runs_every_command(name):
    manager = Manager("real")
    assert run(manager, REQUESTS[name], DISARMED)["ok"] is True
    assert manager.ran


@pytest.mark.parametrize("name", sorted(REQUESTS))
@pytest.mark.parametrize("profile", ["sim", "hil"])
def test_virtual_profiles_are_never_refused_in_flight(name, profile):
    manager = Manager(profile)
    assert run(manager, REQUESTS[name], ARMED)["ok"] is True


@pytest.mark.parametrize("name", sorted(NEVER_REFUSED))
@pytest.mark.parametrize("telemetry", [ARMED, IN_AIR, NO_LINK], ids=["armed", "in_air", "no_link"])
def test_recovery_actions_are_never_refused(name, telemetry):
    """Boot, start, selected-node commands and service starts are in-flight recovery actions."""
    manager = Manager("real")
    if name == "boot":
        manager.booted = False
    response = run(manager, NEVER_REFUSED[name], telemetry)
    assert response["ok"] is True, response


def test_the_refusal_says_what_and_why():
    response = run(Manager("real"), REQUESTS["shutdown"], ARMED)
    assert "PX4 reports the aircraft armed" in response["error"]
    assert "DDS agent" in response["error"]
    assert response["blocking"] == ["VEHICLE_ARMED"]


def test_the_queued_command_is_refused_before_its_hold_is_taken():
    holds = Holds()
    manager = Manager("real")
    runtime = _DaemonRuntime(manager, FlightData(ARMED), arming_holds=holds)

    async def go():
        task = asyncio.create_task(runtime.run())
        stopped = await asyncio.to_thread(runtime.dispatch, dict(REQUESTS["stop"]))
        started = await asyncio.to_thread(runtime.dispatch, dict(NEVER_REFUSED["start"]))
        runtime.stop()
        await task
        return stopped, started

    stopped, started = asyncio.run(go())
    assert stopped["ok"] is False and stopped["code"] == lifecycle_gate.REFUSED_IN_FLIGHT
    assert started["ok"] is True
    # Only the start held arming.
    assert holds.acquired == ["system_daemon/lifecycle/1"]
    assert manager.ran == ["start"]


# -- D9: the arming authority is not stopped while others hold arming ---------------


@pytest.mark.parametrize("name", ["service_stop_authority", "service_restart_authority", "stop_selected_authority"])
@pytest.mark.parametrize("profile", ["sim", "real"])
def test_the_authority_is_not_stopped_while_another_owner_holds(name, profile):
    holds = Holds(holds=(held("runtime_api/configuration_sync/3", "configuration default sync running"),),
                  received_at=time.monotonic())
    for force in (False, True):
        response = run(Manager(profile), {**REQUESTS[name], "force": force}, DISARMED, holds)
        assert response["ok"] is False
        assert response["code"] == lifecycle_gate.ARMING_AUTHORITY_IN_USE
        assert "runtime_api/configuration_sync/3" in response["error"]
        assert response["overridable"] is False


def test_the_authority_may_restart_without_other_holds_or_with_a_stale_status():
    request = REQUESTS["service_restart_authority"]
    # Only the daemon's own lifecycle hold for this very command.
    own = Holds(holds=(held("system_daemon/lifecycle/7"),), received_at=time.monotonic())
    assert run(Manager("real"), request, DISARMED, own)["ok"] is True
    # A stale status: the authority holds nothing for PX4 anymore.
    stale = Holds(holds=(held("runtime_api/x/1"),), received_at=time.monotonic() - 10.0)
    assert run(Manager("real"), request, DISARMED, stale)["ok"] is True
    # No status at all.
    assert run(Manager("real"), request, DISARMED, Holds())["ok"] is True
    # The DDS agent is not the authority: other holds do not matter to it.
    busy = Holds(holds=(held("runtime_api/x/1"),), received_at=time.monotonic())
    assert run(Manager("real"), REQUESTS["service_restart_agent"], DISARMED, busy)["ok"] is True


# -- lifecycle_check: the daemon's own stop and restart ---------------------------


@pytest.mark.parametrize("operation", ["daemon_stop", "daemon_restart"])
def test_lifecycle_check_refuses_the_daemons_stop_in_flight(operation):
    manager = Manager("real")
    refused = _lifecycle_check(manager, {"operation": operation}, FlightData(ARMED))
    assert refused["ok"] is False and refused["code"] == lifecycle_gate.REFUSED_IN_FLIGHT
    assert "system daemon" in refused["error"]
    assert _lifecycle_check(manager, {"operation": operation, "force": True}, FlightData(IN_AIR))["ok"] is False
    unknown = _lifecycle_check(manager, {"operation": operation}, FlightData(NO_LINK))
    assert unknown["ok"] is False and unknown["overridable"] is True
    forced = _lifecycle_check(manager, {"operation": operation, "force": True}, FlightData(NO_LINK))
    assert forced["ok"] is True and forced["result"]["forced"] == ["VEHICLE_STATE_UNKNOWN"]
    allowed = _lifecycle_check(manager, {"operation": operation}, FlightData(DISARMED))
    assert allowed == {"ok": True, "result": {"allowed": True, "refusals": [], "forced": []}}
    assert manager.ran == []


def test_lifecycle_check_uses_the_provisioned_profile_when_iii_is_down(monkeypatch):
    manager = Manager("sim")
    manager.booted = False
    monkeypatch.setenv("III_SYSTEM_PROFILE", "opti_track")
    refused = _lifecycle_check(manager, {"operation": "daemon_restart"}, FlightData(ARMED))
    assert refused["ok"] is False
    monkeypatch.setenv("III_SYSTEM_PROFILE", "hil")
    assert _lifecycle_check(manager, {"operation": "daemon_restart"}, FlightData(ARMED))["ok"] is True


def test_lifecycle_check_answers_a_recovery_action_without_reading_px4():
    class NoPx4:
        def vehicle_telemetry(self):
            raise AssertionError("not read")

    assert _lifecycle_check(Manager("real"), {"operation": "start"}, NoPx4())["ok"] is True
    assert _lifecycle_check(Manager("real"), {}, NoPx4())["ok"] is False
