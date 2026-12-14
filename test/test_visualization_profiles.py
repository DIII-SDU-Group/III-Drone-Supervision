"""Visualization profiles (iii viz): validation, the bridge configuration, the
RViz configurations, and each topic against the code that publishes it."""

from pathlib import Path
import importlib

import pytest
import yaml

from iii_drone_supervision.visualization import profiles
from iii_drone_supervision.visualization.profiles import (
    ProfileError,
    available_profiles,
    bridge_config,
    load_profile,
    parse_profile,
    rate_limited_topics,
    rviz_fixed_frame,
    rviz_topics,
)


PACKAGE = Path(__file__).resolve().parents[1]
PROFILE_DIR = PACKAGE / "config" / "visualization"
WORKSPACE_SRC = PACKAGE.parent
EXPECTED_PROFILES = ["flight", "perception", "powerline"]

# Where each forwarded topic comes from: the publishing source file and the
# literal topic name in it, and the node namespace in the system spec when the
# name is relative. A renamed topic fails here instead of showing nothing.
SYSTEM_SPEC = "III-Drone-Supervision/iii_drone_supervision/system_spec.py"
TOPIC_SOURCES = {
    "/control/trajectory_generator/target_pose": (
        "III-Drone-Core/src/control/trajectory_generator_node/trajectory_generator_node.cpp",
        '"target_pose"', "/control/trajectory_generator"),
    "/control/trajectory_generator/trajectory_path": (
        "III-Drone-Core/src/control/trajectory_generator_node/trajectory_generator_node.cpp",
        '"trajectory_path"', "/control/trajectory_generator"),
    "/control/maneuver_controller/reference": (
        "III-Drone-Core/src/control/maneuver/maneuver_scheduler.cpp", '"reference"', "/control/maneuver_controller"),
    "/control/maneuver_controller/current_maneuver": (
        "III-Drone-Core/src/control/maneuver/maneuver_scheduler.cpp", '"current_maneuver"',
        "/control/maneuver_controller"),
    "/control/maneuver_controller/target": (
        "III-Drone-Core/src/control/combined_drone_awareness_handler.cpp", '"target"', "/control/maneuver_controller"),
    "/control/maneuver_controller/target_pose": (
        "III-Drone-Core/src/control/combined_drone_awareness_handler.cpp", '"target_pose"',
        "/control/maneuver_controller"),
    "/mission/status": (
        "III-Drone-Mission/src/mission/mission_executor_node/mission_executor_node.cpp", '"/mission/status"', None),
    "/mission/custom_operation/mode_status": (
        "III-Drone-Mission/src/operations/custom_operation_node.cpp", '"/mode_status"', None),
    "/sensor/mmwave/points": (
        "iwr6843aop-ROS2-pkg/iwr6843aop_pub/iwr_publisher_node.py", "'points'", "/sensor/mmwave"),
    "/sensor/cable_camera/image_raw/compressed": (
        "III-Drone-Supervision/node_management_config/cable_camera.yaml", "/sensor/cable_camera/image_raw", None),
    "/perception/hough_transformer/cable_yaw_angle": (
        "III-Drone-Core/src/perception/hough_transformer_node/hough_transformer_node.cpp", '"cable_yaw_angle"',
        "/perception/hough_transformer"),
    "/perception/pl_dir_computer/powerline_direction_pose": (
        "III-Drone-Core/src/perception/pl_dir_computer_node/pl_dir_computer_node.cpp", '"powerline_direction_pose"',
        "/perception/pl_dir_computer"),
    "/perception/pl_mapper/points_est": (
        "III-Drone-Core/src/perception/pl_mapper_node/pl_mapper_node.cpp", '"points_est"', "/perception/pl_mapper"),
    "/perception/pl_mapper/transformed_points": (
        "III-Drone-Core/src/perception/pl_mapper_node/pl_mapper_node.cpp", '"transformed_points"',
        "/perception/pl_mapper"),
    "/perception/pl_mapper/projected_points": (
        "III-Drone-Core/src/perception/pl_mapper_node/pl_mapper_node.cpp", '"projected_points"',
        "/perception/pl_mapper"),
    "/perception/pl_mapper/powerline": (
        "III-Drone-Core/src/perception/pl_mapper_node/pl_mapper_node.cpp", '"powerline"', "/perception/pl_mapper"),
    "/mission/powerline_overview_provider/stored_powerline_points": (
        "III-Drone-Mission/src/mission/powerline_overview_provider_node/powerline_overview_provider_node.cpp",
        '"stored_powerline_points"', "/mission/powerline_overview_provider"),
    "/mission/powerline_overview_provider/stored_powerline_pose": (
        "III-Drone-Mission/src/mission/powerline_overview_provider_node/powerline_overview_provider_node.cpp",
        '"stored_powerline_pose"', "/mission/powerline_overview_provider"),
    "/mission/powerline_overview_provider/overview_status": (
        "III-Drone-Mission/src/mission/powerline_overview_provider_node/powerline_overview_provider_node.cpp",
        '"overview_status"', "/mission/powerline_overview_provider"),
    "/fmu/out/vehicle_local_position": (
        "../PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml", "/fmu/out/vehicle_local_position", None),
    "/payload/charger_gripper/gripper_status": (
        "magnetic-charger-gripper-ros2/magnetic_charger_gripper/magnetic_charger_gripper/node.py",
        '"gripper_status"', "/payload/charger_gripper"),
}
STANDARD_TOPICS = {"/tf", "/tf_static"}


def _profiles():
    return [load_profile(name, PROFILE_DIR) for name in available_profiles(PROFILE_DIR)]


def test_the_three_profiles_exist_and_validate():
    assert available_profiles(PROFILE_DIR) == EXPECTED_PROFILES
    for profile in _profiles():
        assert profile.rviz.is_file()
        assert {"/tf", "/tf_static"} <= set(profile.topic_names), profile.name
        static = profile.topic("/tf_static")
        assert static.qos.durability == "transient_local" and static.qos.depth >= 2


def test_profiles_never_forward_raw_images_and_limit_heavy_topics():
    for profile in _profiles():
        for topic in profile.topics:
            assert topic.type != "sensor_msgs/msg/Image"
            if topic.type in profiles.RATE_LIMITED_TYPES:
                assert topic.rate_limited, topic.name
            if topic.type == "sensor_msgs/msg/CompressedImage":
                assert topic.name.endswith("/compressed")
    perception = load_profile("perception", PROFILE_DIR)
    image = perception.topic("/sensor/cable_camera/image_raw/compressed")
    assert image.max_rate_hz <= 5 and image.qos.reliability == "best_effort"


def test_every_profile_topic_is_published_by_the_code_under_that_name():
    used = set()
    for profile in _profiles():
        for topic in profile.topics:
            if topic.name in STANDARD_TOPICS:
                continue
            assert topic.name in TOPIC_SOURCES, f"{profile.name}: add {topic.name} to TOPIC_SOURCES"
            used.add(topic.name)
            source, literal, namespace = TOPIC_SOURCES[topic.name]
            path = WORKSPACE_SRC / source
            if not path.is_file():
                pytest.skip(f"workspace sources not available: {path}")
            assert literal in path.read_text(encoding="utf-8"), f"{topic.name}: {literal} not in {source}"
            if namespace is not None:
                spec = (WORKSPACE_SRC / SYSTEM_SPEC).read_text(encoding="utf-8")
                assert f'namespace="{namespace}"' in spec, f"{topic.name}: namespace {namespace}"
                assert topic.name.startswith(namespace + "/")
    assert used == set(TOPIC_SOURCES), "TOPIC_SOURCES lists topics no profile forwards"


def test_every_message_type_resolves():
    for profile in _profiles():
        for topic in profile.topics:
            package, _, name = topic.type.split("/")
            try:
                module = importlib.import_module(f"{package}.msg")
            except ImportError:
                pytest.skip(f"{package} is not built here")
            assert hasattr(module, name), topic.type


def test_rviz_configurations_show_only_profile_topics_with_matching_qos():
    frames = {"flight": "world", "perception": "drone", "powerline": "world"}
    for profile in _profiles():
        assert rviz_fixed_frame(profile.rviz) == frames[profile.name]
        data = yaml.safe_load(profile.rviz.read_text(encoding="utf-8"))
        displays = data["Visualization Manager"]["Displays"]
        assert any(display["Class"] == "rviz_default_plugins/TF" for display in displays)
        shown = rviz_topics(profile.rviz)
        assert shown, profile.name
        for display_class, topic_name in shown:
            assert display_class.startswith("rviz_default_plugins/")
            if topic_name in profiles.GROUND_LAYER_TOPICS:
                continue  # published on the laptop, not forwarded
            topic = profile.topic(topic_name)  # KeyError: RViz shows a topic the profile does not forward
            settings = next(d["Topic"] for d in displays if d.get("Topic", {}).get("Value") == topic_name)
            # A reliable reader never matches a best-effort writer.
            if topic.qos.reliability == "best_effort":
                assert settings["Reliability Policy"] == "Best Effort", (profile.name, topic_name)
            if topic.qos.durability == "volatile":
                assert settings["Durability Policy"] == "Volatile", (profile.name, topic_name)
    image = [t for c, t in rviz_topics(PROFILE_DIR / "rviz" / "perception.rviz") if c.endswith("/Image")]
    assert image == ["/sensor/cable_camera/image_raw/compressed"]


def test_bridge_configuration_carries_the_unlimited_topics_and_refuses_one_domain():
    profile = load_profile("perception", PROFILE_DIR)
    config = bridge_config(profile, 42, 43)
    assert config["from_domain"] == 42 and config["to_domain"] == 43
    limited = {topic.name for topic in rate_limited_topics(profile)}
    assert set(config["topics"]) == set(profile.topic_names) - limited
    assert "/sensor/mmwave/points" in limited
    assert config["topics"]["/tf_static"]["qos"] == {
        "reliability": "reliable", "durability": "transient_local", "history": "keep_last", "depth": 10,
    }
    with pytest.raises(ProfileError, match="must differ"):
        bridge_config(profile, 42, 42)


def _parse(topics, tmp_path, **extra):
    (tmp_path / "rviz").mkdir(exist_ok=True)
    (tmp_path / "rviz" / "t.rviz").write_text("{}")
    return parse_profile("t", {"description": "d", "rviz": "rviz/t.rviz", "topics": topics, **extra}, tmp_path)


def test_validation_lists_every_problem(tmp_path):
    good = {"name": "/a", "type": "std_msgs/msg/String", "qos": {"reliability": "reliable",
            "durability": "volatile", "depth": 1}}
    assert _parse([good], tmp_path).topics[0].name == "/a"
    with pytest.raises(ProfileError) as error:
        _parse([
            {**good, "name": "/img", "type": "sensor_msgs/msg/Image"},
            {**good, "name": "/cloud", "type": "sensor_msgs/msg/PointCloud2"},
            {**good, "name": "/cam", "type": "sensor_msgs/msg/CompressedImage", "max_rate_hz": 5},
            {**good, "name": "/latched", "max_rate_hz": 1,
             "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 1}},
            {**good, "name": "/bad_qos", "qos": {"reliability": "sometimes", "durability": "volatile", "depth": 0}},
            {**good, "name": "relative"},
            {**good, "name": "/fast", "max_rate_hz": 0},
            good, good,
        ], tmp_path, extra_key=1)
    message = str(error.value)
    for expected in ("raw images are never forwarded", "PointCloud2 is too heavy", "compressed transport",
                     "cannot be transient_local", "reliability must be", "depth must be",
                     "absolute topic name", "max_rate_hz must be", "duplicate topics", "unknown keys"):
        assert expected in message, expected


def test_unknown_profile_names_the_known_ones():
    with pytest.raises(ProfileError, match="flight, perception, powerline"):
        load_profile("nope", PROFILE_DIR)


def test_domains_come_from_the_environment():
    assert profiles.stack_domain_id({"ROS_DOMAIN_ID": "42"}) == 42
    assert profiles.stack_domain_id({}) == 0
    assert profiles.viz_domain_id({}) == 43
    assert profiles.viz_domain_id({"III_VIZ_DOMAIN_ID": "57"}) == 57
    assert profiles.playback_domain_id({}) == 44
    with pytest.raises(ProfileError):
        profiles.viz_domain_id({"III_VIZ_DOMAIN_ID": "250"})


def test_profiles_are_installed_with_the_package():
    setup = (PACKAGE / "setup.py").read_text(encoding="utf-8")
    assert "glob('config/visualization/*.yaml')" in setup
    assert "glob('config/visualization/rviz/*.rviz')" in setup
    package = (PACKAGE / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>domain_bridge</exec_depend>" in package


def test_rviz_display_classes_exist_in_rviz():
    """Every display class is one RViz ships (checked against its plugin
    description where RViz is installed; RViz itself needs a display)."""
    description = Path("/opt/ros/jazzy/share/rviz_default_plugins/plugins_description.xml")
    if not description.is_file():
        pytest.skip("rviz_default_plugins is not installed here")
    known = description.read_text(encoding="utf-8")
    for profile in _profiles():
        data = yaml.safe_load(profile.rviz.read_text(encoding="utf-8"))
        for display in data["Visualization Manager"]["Displays"]:
            assert f'name="{display["Class"]}"' in known, (profile.name, display["Class"])
