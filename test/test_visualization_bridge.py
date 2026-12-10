"""End to end: the bridge forwards only a profile's topics, rate-limited.

A stand-in stack publishes in one test domain (viz_stand_in_publisher.py),
the bridge forwards the `perception` profile into another, and this test
subscribes there like RViz on the laptop. Discovery stays on localhost.
"""

import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from iii_drone_supervision.visualization.bridge import BridgeUnavailable, executables  # noqa: E402
from iii_drone_supervision.visualization.profiles import load_profile  # noqa: E402


TEST_DIR = Path(__file__).resolve().parent
PACKAGE = TEST_DIR.parent
PROFILE_DIR = PACKAGE / "config" / "visualization"


@pytest.fixture
def domains():
    """Two ROS domains of the test's own, held through domain_coordinator while it runs.

    The stand-in stack, the bridge and the laptop subscriber used fixed picks
    (60 + pid % 20 and that + 20), which nothing coordinated: with the suites in
    parallel, a coordinated test elsewhere could take the same domain and share
    this test's graph (a charger/gripper simulation test failed to see its node
    come up in the bundle2b acceptance, 2026-12-10)."""
    import contextlib

    import domain_coordinator

    reserved = {42, 74}
    inherited = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if inherited.isdigit():
        reserved.add(int(inherited))
    candidates = iter([d for d in range(1, 101) if d not in reserved] * 2)
    with contextlib.ExitStack() as held:
        yield tuple(int(held.enter_context(domain_coordinator.domain_id(lambda: next(candidates))))
                    for _ in range(2))


def _environment(domain: int, viz_domain: int, tmp_path: Path) -> dict:
    env = dict(os.environ)
    env.update(
        ROS_DOMAIN_ID=str(domain),
        III_VIZ_DOMAIN_ID=str(viz_domain),
        III_VIZ_PROFILE_DIR=str(PROFILE_DIR),
        III_SYSTEM_RUNTIME_DIR=str(tmp_path),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        RMW_IMPLEMENTATION=env.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
        PYTHONPATH=os.pathsep.join([str(PACKAGE), env.get("PYTHONPATH", "")]),
    )
    return env


def _stop(process: subprocess.Popen) -> int:
    if process.poll() is None:
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    return process.returncode


def test_bridge_forwards_only_the_profile_topics_rate_limited(tmp_path, domains):
    try:
        executables(load_profile("perception", PROFILE_DIR))
    except BridgeUnavailable as exc:
        pytest.skip(str(exc))
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, PointCloud2
    from std_msgs.msg import Float32
    from tf2_msgs.msg import TFMessage

    stack, viz_domain = domains
    env = _environment(stack, viz_domain, tmp_path)
    publisher = subprocess.Popen([sys.executable, str(TEST_DIR / "viz_stand_in_publisher.py")], env=env)
    bridge_log = tmp_path / "bridge.log"
    with bridge_log.open("w") as log:
        bridge = subprocess.Popen(
            [sys.executable, "-m", "iii_drone_supervision.visualization.bridge", "--profile", "perception"],
            env=env, stdout=log, stderr=subprocess.STDOUT,
        )
    context = Context()
    rclpy.init(context=context, domain_id=viz_domain)
    try:
        node = rclpy.create_node("viz_test_laptop", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        counts = {"/tf": 0, "/sensor/mmwave/points": 0, "/sensor/cable_camera/image_raw/compressed": 0,
                  "/perception/hough_transformer/cable_yaw_angle": 0, "/tf_static": 0}
        counting = {"on": False}

        def counter(name):
            def callback(_message):
                if counting["on"] or name == "/tf_static":
                    counts[name] += 1
            return callback

        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(TFMessage, "/tf", counter("/tf"), 100)
        node.create_subscription(TFMessage, "/tf_static", counter("/tf_static"), latched)
        node.create_subscription(PointCloud2, "/sensor/mmwave/points", counter("/sensor/mmwave/points"), best_effort)
        node.create_subscription(CompressedImage, "/sensor/cable_camera/image_raw/compressed",
                                 counter("/sensor/cable_camera/image_raw/compressed"), best_effort)
        node.create_subscription(Float32, "/perception/hough_transformer/cable_yaw_angle",
                                 counter("/perception/hough_transformer/cable_yaw_angle"), 10)

        def spin_for(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)

        spin_for(8.0)  # discovery, the bridge and the lazy subscriptions
        assert bridge.poll() is None, bridge_log.read_text()
        counting["on"] = True
        window = 6.0
        spin_for(window)
        counting["on"] = False
        rates = {name: count / window for name, count in counts.items() if name != "/tf_static"}
        topics = {name for name, _ in node.get_topic_names_and_types()}
    finally:
        rclpy.shutdown(context=context)
        bridge_status = _stop(bridge)
        _stop(publisher)
    log = bridge_log.read_text()
    assert bridge_status == 0, log
    # Forwarded: TF at its native 50 Hz, the yaw angle at 10 Hz, the static TF latched.
    assert rates["/tf"] > 35, (rates, log)
    assert 7 <= rates["/perception/hough_transformer/cable_yaw_angle"] <= 11, rates
    assert counts["/tf_static"] >= 1
    # Rate-limited: radar 30 Hz -> at most 10 Hz, camera 10 Hz -> at most 5 Hz.
    assert 6 <= rates["/sensor/mmwave/points"] <= 10.5, rates
    assert 3 <= rates["/sensor/cable_camera/image_raw/compressed"] <= 5.3, rates
    # Never forwarded: the raw image and topics outside the profile.
    assert "/sensor/cable_camera/image_raw" not in topics
    assert "/not_in_any_profile" not in topics
    assert "rate-limited topics watched: " in log and "/sensor/mmwave/points" in log
    assert "[viz_bridge] stopped" in log


def test_the_daemon_service_runs_and_stops_the_real_bridge(tmp_path, monkeypatch, domains):
    """The controller with the daemon's real ServiceProcess: the bridge starts
    with the daemon's environment, logs through the daemon, and stops."""
    try:
        executables(load_profile("flight", PROFILE_DIR))
    except BridgeUnavailable as exc:
        pytest.skip(str(exc))
    from iii_drone_supervision.visualization.controller import VisualizationController

    stack, viz_domain = domains
    for key, value in _environment(stack, viz_domain, tmp_path).items():
        monkeypatch.setenv(key, value)
    log: list[str] = []
    controller = VisualizationController(
        lambda text: log.append(text.decode() if isinstance(text, bytes) else text)
    )
    started = controller.start("flight")
    assert started["ok"], started
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and "[viz_bridge] forwarding" not in "".join(log):
            time.sleep(0.2)
        status = controller.status()
        assert status["forwarding"] and status["alive"] and status["profile"] == "flight"
        assert status["stack_domain"] == stack and status["viz_domain"] == viz_domain
        assert "[viz_bridge] forwarding: domain_bridge 6 topics, rate limiter 2 topics" in "".join(log)
        pid = status["pid"]
    finally:
        stopped = controller.stop()
    assert stopped["ok"] and not stopped["result"]["forwarding"]
    with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)
    text = "".join(log)
    assert "SERVICE START: service=viz_bridge" in text and "[viz_bridge] stopped" in text
