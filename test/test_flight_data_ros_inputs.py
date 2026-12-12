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
    assert state.ages() == {"mission": 3.5, "custom_operation": 3.5, "gripper": 1.5, "px4_status": None}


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
    gripper_msg = pytest.importorskip("magnetic_charger_gripper_interfaces.msg")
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
            gripper_msg.GripperStatus,
            GRIPPER_STATUS_TOPIC,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        mission = msg.MissionModeStatus(mission_active=True, active_catalog_id="opti-track-hover")
        operation = msg.CustomOperationModeStatus(operation_active=True, active_operation="charge")
        gripper = gripper_msg.GripperStatus(gripper_status=gripper_msg.GripperStatus.GRIPPER_STATUS_CLOSED)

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


def test_required_topics_are_watched_and_their_age_is_known():
    rclpy = pytest.importorskip("rclpy")
    from std_msgs.msg import Header

    topic = f"/flight_data_watch_test_{os.getpid()}"
    inputs = RosInputs(poll_s=0.05, node_name=f"flight_data_watch_test_{os.getpid()}")
    inputs.start()
    if inputs.status()["error"]:
        pytest.skip(inputs.status()["error"])
    node = rclpy.create_node(f"flight_data_watch_test_publisher_{os.getpid()}")
    try:
        inputs.watch_topics({topic: "std_msgs/msg/Header", "/nope": "no_such_pkg/msg/Nope"})
        assert inputs.topic_ages() == {topic: None, "/nope": None}
        publisher = node.create_publisher(Header, topic, 10)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and inputs.topic_ages()[topic] is None:
            publisher.publish(Header())
            time.sleep(0.05)
        assert inputs.topic_ages()[topic] is not None and inputs.topic_ages()[topic] < 1.0
    finally:
        node.destroy_node()
        inputs.stop()
