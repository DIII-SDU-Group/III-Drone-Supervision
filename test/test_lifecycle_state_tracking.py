"""The supervisor's lifecycle cache over real ROS: a node that changes state on
its own is seen, through its transition event or, when that is missed, the next
non-blocking get_state query (2026-12-08: the camera wrapper deactivated itself
and `iii system status` kept saying active)."""

from __future__ import annotations

import os
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.lifecycle import Node as LifecycleNode  # noqa: E402
from lifecycle_msgs.msg import State  # noqa: E402

from iii_drone_supervision.managed_node_client import ManagedNodeClient  # noqa: E402


def _wait(predicate, timeout_s=10.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


@pytest.fixture
def ros():
    initialized_here = not rclpy.ok()
    if initialized_here:
        # The session's own coordinated domain (conftest): no live stack is
        # disturbed and none answers.
        rclpy.init()
    executor = SingleThreadedExecutor()  # as the daemon spins its node
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    yield executor
    executor.shutdown(timeout_sec=1.0)
    if initialized_here:
        rclpy.shutdown()


def test_a_node_changing_state_on_its_own_is_seen_by_event_and_by_query(ros):
    namespace = f"/lifecycle_tracking_test_{os.getpid()}"
    wrapper = LifecycleNode("camera_manager", namespace=namespace)
    observer = rclpy.create_node(f"lifecycle_tracking_observer_{os.getpid()}")
    ros.add_node(wrapper)
    ros.add_node(observer)
    try:
        # Activated before the supervisor's client exists: its events are gone.
        wrapper.trigger_configure()
        wrapper.trigger_activate()

        client = ManagedNodeClient(
            parent_node=observer,
            monitor_state=False,
            monitor_period_ms=1000,
            request_state_timeout_ms=2000,
            node_name="camera_manager",
            node_namespace=namespace,
            monitor_callback_group=ReentrantCallbackGroup(),
        )
        def queried_active():
            client.request_state_async()
            return client.is_active

        assert _wait(queried_active)
        changes = []
        client.state_listener = lambda previous, new, source: changes.append((new.label, source))
        # The subscription must be matched before the wrapper publishes.
        assert _wait(lambda: observer.count_publishers(f"{namespace}/camera_manager/transition_event") > 0)
        time.sleep(0.5)

        # It deactivates itself (its process monitor): the event says so at once.
        wrapper.trigger_deactivate()
        assert _wait(lambda: client.state.id == State.PRIMARY_STATE_INACTIVE)
        assert client.state_observation()[1] == "event"
        assert ("inactive", "event") in changes

        # Its next activation is missed (no subscription): the query finds it.
        observer.destroy_subscription(client.transition_event_subscriber)
        client.transition_event_subscriber = None
        wrapper.trigger_activate()
        assert client.state.id == State.PRIMARY_STATE_INACTIVE
        assert _wait(queried_active)
        assert client.state_observation()[1] == "query"
        assert changes[-1] == ("active", "query")

        client.destroy()
    finally:
        ros.remove_node(wrapper)
        ros.remove_node(observer)
        wrapper.destroy_node()
        observer.destroy_node()
