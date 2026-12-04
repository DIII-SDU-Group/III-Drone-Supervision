"""The flight cut decision's ROS inputs: staleness and a real round trip."""

from __future__ import annotations

import os
import time

import pytest

from iii_drone_supervision.flight_data.ros_inputs import (
    InputState,
    RosInputs,
    RosInputSnapshot,
)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def test_nothing_received_is_unknown():
    assert InputState(3.0, Clock()).snapshot() == RosInputSnapshot()


def test_inputs_are_known_while_fresh_and_unknown_once_stale():
    clock = Clock()
    state = InputState(3.0, clock)
    state.mission(True, "inspection")
    state.custom_operation(True, "charge")
    state.gripper(True)

    assert state.snapshot() == RosInputSnapshot(
        mission_active=True,
        mission_id="inspection",
        custom_operation_active=True,
        custom_operation_id="charge",
        gripper_closed=True,
    )

    clock.now += 2.0
    state.gripper(False)
    clock.now += 1.5
    # The mission and the operation went quiet; the gripper still reports.
    assert state.snapshot() == RosInputSnapshot(gripper_closed=False)
    assert state.ages() == {"mission": 3.5, "custom_operation": 3.5, "gripper": 1.5, "awareness": None}


def test_an_inactive_mission_has_no_id():
    state = InputState(3.0, Clock())
    state.mission(False, "inspection")
    state.custom_operation(False, "charge")

    snapshot = state.snapshot()
    assert snapshot.mission_active is False and snapshot.mission_id == ""
    assert snapshot.custom_operation_active is False and snapshot.custom_operation_id == ""


def test_the_publishers_reach_the_inputs_over_ros():
    rclpy = pytest.importorskip("rclpy")
    msg = pytest.importorskip("iii_drone_interfaces.msg")
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    # Test topics: a running system in the same ROS domain is not disturbed.
    prefix = f"/flight_data_inputs_test_{os.getpid()}"
    MISSION_STATUS_TOPIC = f"{prefix}/mission/status"
    CUSTOM_OPERATION_STATUS_TOPIC = f"{prefix}/custom_operation/mode_status"
    GRIPPER_STATUS_TOPIC = f"{prefix}/gripper_status"
    inputs = RosInputs(
        poll_s=0.05,
        node_name=f"flight_data_inputs_test_{os.getpid()}",
        mission_topic=MISSION_STATUS_TOPIC,
        custom_operation_topic=CUSTOM_OPERATION_STATUS_TOPIC,
        gripper_topic=GRIPPER_STATUS_TOPIC,
    )
    inputs.start()
    if inputs.status()["error"]:
        pytest.skip(inputs.status()["error"])
    node = rclpy.create_node("flight_data_inputs_test_publisher")
    try:
        # The publishers' own QoS (mission executor, custom operation node,
        # real charger gripper).
        mission_pub = node.create_publisher(
            msg.MissionModeStatus,
            MISSION_STATUS_TOPIC,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        operation_pub = node.create_publisher(
            msg.CustomOperationModeStatus,
            CUSTOM_OPERATION_STATUS_TOPIC,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        gripper_pub = node.create_publisher(
            msg.GripperStatus,
            GRIPPER_STATUS_TOPIC,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        mission = msg.MissionModeStatus(mission_active=True, active_catalog_id="opti-track-hover")
        operation = msg.CustomOperationModeStatus(operation_active=True, active_operation="charge")
        gripper = msg.GripperStatus(gripper_status=msg.GripperStatus.GRIPPER_STATUS_CLOSED)

        expected = RosInputSnapshot(
            mission_active=True,
            mission_id="opti-track-hover",
            custom_operation_active=True,
            custom_operation_id="charge",
            gripper_closed=True,
        )
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and inputs.snapshot() != expected:
            mission_pub.publish(mission)
            operation_pub.publish(operation)
            gripper_pub.publish(gripper)
            time.sleep(0.05)
        assert inputs.snapshot() == expected
        assert inputs.status()["running"] is True
    finally:
        node.destroy_node()
        inputs.stop()
    assert inputs.status()["running"] is False


def test_the_cable_hold_evidence_reaches_the_inputs_over_ros():
    rclpy = pytest.importorskip("rclpy")
    msg = pytest.importorskip("iii_drone_interfaces.msg")
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from iii_drone_supervision.cable_hold import CableHoldInputs, cable_hold_reason

    prefix = f"/flight_data_cable_hold_test_{os.getpid()}"
    inputs = RosInputs(
        poll_s=0.05,
        node_name=f"flight_data_cable_hold_test_{os.getpid()}",
        mission_topic=f"{prefix}/mission/status",
        custom_operation_topic=f"{prefix}/custom_operation/mode_status",
        gripper_topic=f"{prefix}/gripper_status",
        awareness_topic=f"{prefix}/combined_drone_awareness",
    )
    inputs.start()
    if inputs.status()["error"]:
        pytest.skip(inputs.status()["error"])
    node = rclpy.create_node("flight_data_cable_hold_test_publisher")
    try:
        mission_pub = node.create_publisher(
            msg.MissionModeStatus,
            f"{prefix}/mission/status",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        gripper_pub = node.create_publisher(
            msg.GripperStatus, f"{prefix}/gripper_status", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        # Core's maneuver controller publishes reliable, depth 10.
        awareness_pub = node.create_publisher(msg.CombinedDroneAwareness, f"{prefix}/combined_drone_awareness", 10)
        mission = msg.MissionModeStatus(
            mission_active=True,
            active_catalog_id="cable-inspection",
            modes=[
                msg.MissionModeRegistryEntry(mode_key="inspection_demo", active=True, tree_running=True),
                msg.MissionModeRegistryEntry(mode_key="cable_charging", active=False, tree_running=True),
            ],
        )
        awareness = msg.CombinedDroneAwareness(drone_location=msg.CombinedDroneAwareness.DRONE_LOCATION_ON_CABLE)
        gripper = msg.GripperStatus(gripper_status=msg.GripperStatus.GRIPPER_STATUS_CLOSED)

        def held(value: CableHoldInputs) -> bool:
            return (value.gripper_status == 1 and value.on_cable is True
                    and value.active_mission_mode == "cable_charging")

        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not held(inputs.cable_hold_inputs()):
            mission_pub.publish(mission)
            gripper_pub.publish(gripper)
            awareness_pub.publish(awareness)
            time.sleep(0.05)
        value = inputs.cable_hold_inputs()
        assert held(value), value
        assert value.gripper_status_age_s is not None and value.gripper_status_age_s < 1.0
        assert "the gripper reports CLOSED" in cable_hold_reason(value)
        assert inputs.running is True
    finally:
        node.destroy_node()
        inputs.stop()
    assert inputs.running is False
