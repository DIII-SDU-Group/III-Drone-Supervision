from datetime import datetime, timezone

import pytest

from iii_drone_supervision.flight_data.cut_policy import CutInputs, CutPolicy, Decision


NOW = datetime(2026, 12, 2, 14, 0, tzinfo=timezone.utc)


def inputs(**overrides):
    values = dict(
        armed=False, in_air=False, mission_active=False, mission_id="",
        custom_operation_active=False, gripper_closed=False, link_connected=True,
    )
    values.update(overrides)
    return CutInputs(**values)


def names(decisions):
    return [decision.name for decision in decisions]


def cuts(decisions):
    return [decision for decision in decisions if decision.kind == "cut"]


def run(policy, *steps):
    return [policy.update(inputs(**step), NOW) for step in steps]


def test_boot_disarmed_is_quiet_and_never_cuts():
    policy = CutPolicy()
    assert policy.update(inputs(), NOW) == []
    assert policy.update(inputs(), NOW) == []


def test_arm_takeoff_land_disarm_cuts():
    policy = CutPolicy()
    steps = run(
        policy,
        {},
        {"armed": True},
        {"armed": True, "in_air": True},
        {"armed": True, "in_air": False},
        {"armed": False},
        {"armed": True, "in_air": True},
        {"armed": False, "in_air": False},
    )
    assert [names(step) for step in steps] == [
        [], ["armed"], ["takeoff"], ["landed"], ["disarmed", "cut"],
        ["armed", "takeoff"], ["landed", "disarmed", "cut"],
    ]
    assert steps[4][-1] == Decision("cut", "cut", {"reason": "disarmed"})


def test_a_disarm_reported_in_air_lands_first_and_a_lagging_in_air_is_no_takeoff():
    policy = CutPolicy()
    steps = run(
        policy,
        {},
        {"armed": True},
        {"armed": True, "in_air": True},
        # PX4's landed state lags the disarm by a moment.
        {"armed": False, "in_air": True},
        {"armed": False, "in_air": True},
        {"armed": False, "in_air": False},
        {"armed": True, "in_air": True},
    )
    assert [names(step) for step in steps] == [
        [], ["armed"], ["takeoff"], ["landed", "disarmed", "cut"], [], [], ["armed", "takeoff"],
    ]


def test_boot_armed_opens_the_flight_and_cuts_at_the_first_disarm():
    policy = CutPolicy()
    first = policy.update(inputs(armed=True, in_air=True), NOW)
    assert first == [
        Decision("event", "armed", {"initial": True}),
        Decision("event", "takeoff", {"initial": True}),
    ]
    assert cuts(policy.update(inputs(armed=False), NOW)) == [Decision("cut", "cut", {"reason": "disarmed"})]


def test_disarm_during_a_mission_holds_until_the_mission_ends():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "mission_active": True, "mission_id": "line-charge"})
    held = policy.update(inputs(mission_active=True, mission_id="line-charge"), NOW)
    assert held == [
        Decision("event", "disarmed", {}),
        Decision("hold", "cut_held", {"reason": "mission"}),
    ]
    assert policy.pending_cut and policy.hold_reason == "mission"
    # Still held: nothing more, the hold is announced once.
    assert policy.update(inputs(mission_active=True, mission_id="line-charge"), NOW) == []
    ended = policy.update(inputs(), NOW)
    assert ended == [
        Decision("event", "mission_ended", {"mission_id": "line-charge"}),
        Decision("cut", "cut", {"reason": "hold_ended", "held_by": "mission"}),
    ]
    assert not policy.pending_cut


def test_rearming_during_a_hold_cancels_the_pending_cut():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "mission_active": True, "mission_id": "m"})
    policy.update(inputs(mission_active=True, mission_id="m"), NOW)
    assert names(policy.update(inputs(armed=True, mission_active=True, mission_id="m"), NOW)) == ["armed"]
    assert not policy.pending_cut
    assert names(policy.update(inputs(armed=True), NOW)) == ["mission_ended"]
    # The next disarm without a hold cuts (and a new hold would be announced again).
    assert names(policy.update(inputs(), NOW)) == ["disarmed", "cut"]


def test_gripper_on_cable_holds_a_custom_operation_disarm():
    policy = CutPolicy()
    run(policy, {}, {"armed": True}, {"armed": True, "custom_operation_active": True})
    perched = policy.update(inputs(armed=True, custom_operation_active=True, gripper_closed=True), NOW)
    assert names(perched) == ["gripper_closed"]
    held = policy.update(inputs(custom_operation_active=True, gripper_closed=True), NOW)
    assert held[-1] == Decision("hold", "cut_held", {"reason": "gripper_on_cable"})
    opened = policy.update(inputs(custom_operation_active=True, gripper_closed=False), NOW)
    assert names(opened) == ["gripper_opened", "cut"]
    assert opened[-1].fields == {"reason": "hold_ended", "held_by": "gripper_on_cable"}


def test_custom_operation_disarm_without_gripper_closed_cuts():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "custom_operation_active": True})
    assert names(policy.update(inputs(custom_operation_active=True), NOW)) == ["disarmed", "cut"]


def test_gripper_closed_without_a_custom_operation_does_not_hold():
    policy = CutPolicy()
    run(policy, {"gripper_closed": True}, {"armed": True, "gripper_closed": True})
    assert names(policy.update(inputs(gripper_closed=True), NOW)) == ["disarmed", "cut"]


def test_custom_operation_ending_on_the_line_ends_the_hold():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "custom_operation_active": True, "gripper_closed": True, "custom_operation_id": "op1"})
    policy.update(inputs(custom_operation_active=True, gripper_closed=True, custom_operation_id="op1"), NOW)
    ended = policy.update(inputs(gripper_closed=True), NOW)
    assert ended[0] == Decision("event", "custom_operation_ended", {"operation_id": "op1"})
    assert names(ended) == ["custom_operation_ended", "cut"]


def test_hold_switching_from_mission_to_gripper_keeps_one_announcement():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "mission_active": True, "custom_operation_active": True, "gripper_closed": True})
    held = policy.update(inputs(mission_active=True, custom_operation_active=True, gripper_closed=True), NOW)
    assert held[-1].fields == {"reason": "mission"}
    still = policy.update(inputs(custom_operation_active=True, gripper_closed=True), NOW)
    assert names(still) == ["mission_ended"] and policy.hold_reason == "gripper_on_cable"
    assert names(policy.update(inputs(), NOW)) == ["custom_operation_ended", "gripper_opened", "cut"]


@pytest.mark.parametrize("unknown", [{"armed": None}, {"link_connected": False}])
def test_unknown_armed_or_lost_link_never_cuts_or_fires(unknown):
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "in_air": True})
    lost = {"in_air": None, **unknown} if "armed" in unknown else unknown
    assert policy.update(inputs(**lost), NOW) == []
    assert policy.update(inputs(**lost), NOW) == []
    # Known again and disarmed: the armed -> disarmed change is observed.
    assert names(policy.update(inputs(), NOW)) == ["landed", "disarmed", "cut"]


def test_unknown_after_disarm_then_known_disarmed_does_not_cut_again():
    policy = CutPolicy()
    run(policy, {}, {"armed": True})
    assert names(policy.update(inputs(), NOW)) == ["disarmed", "cut"]
    assert policy.update(inputs(link_connected=False), NOW) == []
    assert policy.update(inputs(), NOW) == []


def test_hold_ending_while_the_link_is_down_cuts_when_it_returns():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "mission_active": True})
    policy.update(inputs(mission_active=True), NOW)
    assert names(policy.update(inputs(link_connected=False), NOW)) == ["mission_ended"]
    assert policy.pending_cut
    assert names(policy.update(inputs(), NOW)) == ["cut"]


def test_unknown_ros_inputs_keep_the_last_known_hold():
    policy = CutPolicy()
    run(policy, {}, {"armed": True, "mission_active": True, "mission_id": "m"})
    held = policy.update(inputs(mission_active=None), NOW)
    assert names(held) == ["disarmed", "cut_held"]
    assert policy.update(inputs(mission_active=None), NOW) == []
    assert names(policy.update(inputs(), NOW)) == ["mission_ended", "cut"]


def test_mission_switch_ends_the_old_and_starts_the_new():
    policy = CutPolicy()
    run(policy, {})
    assert policy.update(inputs(mission_active=True, mission_id="a"), NOW) == [
        Decision("event", "mission_started", {"mission_id": "a"}),
    ]
    assert policy.update(inputs(mission_active=True, mission_id="b"), NOW) == [
        Decision("event", "mission_ended", {"mission_id": "a"}),
        Decision("event", "mission_started", {"mission_id": "b"}),
    ]


def test_first_known_active_states_fire_initial_events():
    policy = CutPolicy()
    decisions = policy.update(
        inputs(mission_active=True, mission_id="m", custom_operation_active=True, gripper_closed=True), NOW
    )
    assert decisions == [
        Decision("event", "mission_started", {"mission_id": "m", "initial": True}),
        Decision("event", "custom_operation_started", {"initial": True}),
        Decision("event", "gripper_closed", {"initial": True}),
    ]


def test_state_reports_last_known_values():
    policy = CutPolicy()
    policy.update(inputs(armed=True, mission_active=True, mission_id="m"), NOW)
    policy.update(inputs(armed=False, mission_active=True, mission_id="m"), NOW)
    state = policy.state()
    assert state["armed"] is False and state["pending_cut"] and state["hold_reason"] == "mission"
