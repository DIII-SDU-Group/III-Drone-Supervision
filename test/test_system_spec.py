from pathlib import Path

from launch import LaunchContext
from launch.actions import GroupAction, SetEnvironmentVariable
from launch.utilities import perform_substitutions
import pytest
import yaml

import iii_drone_supervision.system_spec as system_spec_module
from iii_drone_supervision.supervisor import Supervisor
from iii_drone_supervision.system_spec import line_buffered_prefix
from iii_drone_supervision.system_spec import (
    ManagedNodeSpec,
    SystemEntitySpec,
    SystemProfileSpec,
    build_entity_launch_group,
    build_system_launch_description,
    get_system_profile,
)
from iii_drone_supervision.tmux_spec import get_tmux_session_spec


_PROFILES = ("sim", "real", "opti_track", "hil")

# The cable profiles' graphs. Since the capability fallback (2026-12-03) the
# executor and the maneuver controller depend on control only; payload,
# perception and overview entities are optional.
_CABLE_PROFILE_GRAPHS = {
    "sim": {
        "entities": [
            "hough_transformer",
            "pl_dir_computer",
            "pl_mapper",
            "trajectory_generator",
            "maneuver_controller",
            "powerline_overview_provider",
            "pylon_overview_provider",
            "mission_executor",
            "tf",
            "sim_assets",
            "charger_gripper",
            "custom_operation",
        ],
        "lifecycle_edges": {
            "custom_operation": {"active_depend": {"mission_executor": "active"}},
            "hough_transformer": {"active_depend": {"sim_assets": "active", "tf": "active"}},
            "maneuver_controller": {
                "config_depend": {"trajectory_generator": "active"},
                "active_depend": {"tf": "active", "trajectory_generator": "active"},
            },
            # Control only: payload, perception and overviews are optional
            # (capabilities); missions that need them are refused without.
            "mission_executor": {"config_depend": {"maneuver_controller": "active"}},
            "pl_dir_computer": {
                "active_depend": {"hough_transformer": "active", "sim_assets": "active", "tf": "active"}
            },
            "pl_mapper": {
                "config_depend": {"pl_dir_computer": "config"},
                "active_depend": {"pl_dir_computer": "active", "sim_assets": "active", "tf": "active"},
            },
            "powerline_overview_provider": {"active_depend": {"pl_mapper": "active", "tf": "active"}},
        },
    },
    "real": {
        "entities": [
            "charger_gripper",
            "hough_transformer",
            "pl_dir_computer",
            "pl_mapper",
            "trajectory_generator",
            "maneuver_controller",
            "powerline_overview_provider",
            "pylon_overview_provider",
            "mission_executor",
            "tf",
            "cable_camera",
            "mmwave",
            "custom_operation",
        ],
        "lifecycle_edges": {
            "custom_operation": {"active_depend": {"mission_executor": "active"}},
            "hough_transformer": {"active_depend": {"cable_camera": "active", "tf": "active"}},
            "maneuver_controller": {
                "config_depend": {"trajectory_generator": "active"},
                "active_depend": {"tf": "active", "trajectory_generator": "active"},
            },
            # Control only: payload, perception and overviews are optional
            # (capabilities); missions that need them are refused without.
            "mission_executor": {"config_depend": {"maneuver_controller": "active"}},
            "pl_dir_computer": {"active_depend": {"hough_transformer": "active", "tf": "active"}},
            "pl_mapper": {
                "config_depend": {"pl_dir_computer": "config"},
                "active_depend": {"mmwave": "active", "pl_dir_computer": "active", "tf": "active"},
            },
            "powerline_overview_provider": {"active_depend": {"pl_mapper": "active", "tf": "active"}},
        },
    },
    "hil": {
        "entities": [
            "hough_transformer",
            "pl_dir_computer",
            "pl_mapper",
            "trajectory_generator",
            "maneuver_controller",
            "powerline_overview_provider",
            "pylon_overview_provider",
            "mission_executor",
            "tf",
            "custom_operation",
        ],
        "lifecycle_edges": {
            "custom_operation": {"active_depend": {"mission_executor": "active"}},
            "hough_transformer": {"active_depend": {"tf": "active"}},
            "maneuver_controller": {
                "config_depend": {"trajectory_generator": "active"},
                "active_depend": {"tf": "active", "trajectory_generator": "active"},
            },
            # Control only: payload, perception and overviews are optional
            # (capabilities); missions that need them are refused without.
            "mission_executor": {"config_depend": {"maneuver_controller": "active"}},
            "pl_dir_computer": {"active_depend": {"hough_transformer": "active", "tf": "active"}},
            "pl_mapper": {
                "config_depend": {"pl_dir_computer": "config"},
                "active_depend": {"pl_dir_computer": "active", "tf": "active"},
            },
            "powerline_overview_provider": {"active_depend": {"pl_mapper": "active", "tf": "active"}},
        },
    },
}


def _without_configuration_server(dependencies: dict) -> dict:
    stripped = {
        node_id: {key: value for key, value in services.items() if key != "configuration_server"}
        for node_id, services in dependencies.items()
    }
    return {node_id: services for node_id, services in stripped.items() if services}


def _assert_parameter_entities_wait_for_the_configuration_server(profile) -> None:
    dependencies = profile.service_dependencies()
    for entity in profile.entities:
        waits = dependencies.get(entity.entity_id, {}).get("configuration_server")
        assert waits == ("ready" if entity.parameter_nodes else None), entity.entity_id


def _lifecycle_edges(profile) -> dict:
    return {
        node_id: {
            key: entry[key]
            for key in ("config_depend", "active_depend")
            if key in entry
        }
        for node_id, entry in profile.build_supervision_config()["managed_nodes"].items()
        if "config_depend" in entry or "active_depend" in entry
    }


def test_sim_profile_contains_expected_entities_and_dependencies():
    profile = get_system_profile("sim")
    entity_ids = set(profile.entity_map())

    assert {
        "sim_assets",
        "tf",
        "pl_mapper",
        "mission_executor",
        "custom_operation",
        "pylon_overview_provider",
    } <= entity_ids
    assert all("sim" in entity.profiles for entity in profile.entities)
    assert [entity.entity_id for entity in profile.entities].count("charger_gripper") == 1
    assert "micro_ros_agent" not in entity_ids
    assert "micro_ros_agent" in profile.service_map()

    supervision_config = profile.build_supervision_config()

    # The configuration server is a boot-level entity, not a lifecycle node.
    assert "configuration_server" not in supervision_config["managed_nodes"]
    assert "configuration_server" not in entity_ids
    assert profile.service_map()["configuration_server"].boot_scoped
    assert (
        supervision_config["managed_nodes"]["hough_transformer"]["active_depend"]
        == {"sim_assets": "active", "tf": "active"}
    )
    assert "configuration_server" not in supervision_config["managed_nodes"]["trajectory_generator"].get(
        "config_depend", {}
    )
    assert (
        supervision_config["managed_nodes"]["maneuver_controller"]["config_depend"]
        == {"trajectory_generator": "active"}
    )
    assert profile.service_dependencies()["mission_executor"] == {
        "micro_ros_agent": "ready",
        "configuration_server": "ready",
    }
    assert profile.service_dependencies()["custom_operation"] == {
        "micro_ros_agent": "ready",
        "configuration_server": "ready",
    }
    assert supervision_config["managed_nodes"]["mission_executor"]["config_depend"] == {
        "maneuver_controller": "active"
    }
    assert set(profile.service_dependencies()["mission_executor"]) <= set(profile.service_map())
    assert set(profile.service_dependencies()["custom_operation"]) <= set(profile.service_map())
    assert (
        supervision_config["managed_nodes"]["custom_operation"]["node_name"]
        == "custom_operation_manager"
    )
    assert (
        supervision_config["managed_nodes"]["custom_operation"]["node_namespace"]
        == "/managed_nodes"
    )
    micro_ros_agent = profile.service_map()["micro_ros_agent"]
    assert micro_ros_agent.command("real") == _agent("MicroXRCEAgent udp4 -p 8888")
    readiness_topics = {topic.topic: topic for topic in micro_ros_agent.readiness_topics}
    assert readiness_topics["/fmu/out/vehicle_status_v1"].stable_for_sec > 0.0
    # No high-rate readiness heartbeat: the daemon deserializes it in Python.
    assert "/fmu/out/vehicle_odometry" not in readiness_topics
    # Mode registration is the authoritative message-contract gate.  The
    # service readiness layer must not compete for the same XRCE request topic.
    assert micro_ros_agent.px4_message_format_readiness == ()


def test_real_profile_contains_hardware_entities():
    profile = get_system_profile("real")
    entity_ids = set(profile.entity_map())

    assert {"cable_camera", "mmwave", "tf"} <= entity_ids
    assert all("real" in entity.profiles for entity in profile.entities)
    assert [entity.entity_id for entity in profile.entities].count("charger_gripper") == 1
    assert "micro_ros_agent" in profile.service_map()

    supervision_config = profile.build_supervision_config()
    assert (
        supervision_config["managed_nodes"]["pl_mapper"]["active_depend"]
        == {"pl_dir_computer": "active", "tf": "active", "mmwave": "active"}
    )
    assert "custom_operation" in entity_ids
    assert profile.service_dependencies()["custom_operation"] == {
        "micro_ros_agent": "ready",
        "configuration_server": "ready",
    }


def test_opti_track_profile_runs_the_reduced_flight_basics_graph(monkeypatch):
    monkeypatch.delenv("III_MICRO_ROS_AGENT_COMMAND", raising=False)
    monkeypatch.delenv("III_MICRO_ROS_AGENT_UDP_PORT", raising=False)
    profile = get_system_profile("opti_track")

    assert [entity.entity_id for entity in profile.entities] == [
        "trajectory_generator",
        "maneuver_controller",
        "mission_executor",
        "tf",
        "custom_operation",
    ]
    assert all("opti_track" in entity.profiles for entity in profile.entities)
    # The lab has no cable: payload drivers, perception, sensors and the
    # corridor overviews never start, mounted payload or not.
    assert {
        "charger_gripper",
        "cable_camera",
        "mmwave",
        "hough_transformer",
        "pl_dir_computer",
        "pl_mapper",
        "powerline_overview_provider",
        "pylon_overview_provider",
        "sim_assets",
    }.isdisjoint(profile.entity_map())
    assert [service.service_id for service in profile.services] == [
        "configuration_server",
        "micro_ros_agent",
        "arming_authority",
        "opti_track_pose_relay",
    ]
    assert profile.entity_map()["tf"].managed_node.node_name == "tf_real_launch_manager"
    # The physical flight controller's transport, not HIL's SITL port.
    assert profile.service_map()["micro_ros_agent"].command("opti_track").endswith("udp4 -p 8888 -v 4")

    assert _lifecycle_edges(profile) == {
        "maneuver_controller": {
            "config_depend": {"trajectory_generator": "active"},
            "active_depend": {"trajectory_generator": "active", "tf": "active"},
        },
        "mission_executor": {
            "config_depend": {"maneuver_controller": "active"},
        },
        "custom_operation": {"active_depend": {"mission_executor": "active"}},
    }
    # custom_operation activates through mission_executor and shares its gate.
    assert _without_configuration_server(profile.service_dependencies()) == {
        "mission_executor": {"micro_ros_agent": "ready", "opti_track_pose_relay": "ready"},
        "custom_operation": {"micro_ros_agent": "ready", "opti_track_pose_relay": "ready"},
    }
    _assert_parameter_entities_wait_for_the_configuration_server(profile)


def test_the_opti_track_pose_relay_is_a_boot_level_entity_without_a_parameter_file(monkeypatch):
    resolved = []
    monkeypatch.setattr(system_spec_module, "resolve_ros_params_file", lambda name: resolved.append(name))
    monkeypatch.setattr(system_spec_module, "get_package_prefix", lambda package: f"/opt/{package}")
    relay = get_system_profile("opti_track").service_map()["opti_track_pose_relay"]

    # Run directly; settings from III_OPTI_TRACK_* in the daemon's environment.
    assert relay.command("opti_track") == (
        "/opt/iii_drone_core/lib/iii_drone_core/opti_track_pose_relay --ros-args --disable-external-lib-logs"
    )
    assert resolved == []
    assert relay.scope == "boot" and relay.boot_scoped
    assert relay.profiles == ("opti_track",)
    assert relay.autostart is True and relay.restart_on_exit is True
    # Its heartbeat is away whenever it does not forward: no health restart.
    assert relay.health_restart_after_sec is None
    assert relay.ready_timeout_sec == 120.0
    assert relay.px4_message_format_readiness == ()
    assert [
        (topic.topic, topic.message_type, topic.timeout_sec, topic.stable_for_sec)
        for topic in relay.readiness_topics
    ] == [("/opti_track/pose_relay/fresh", "std_msgs/msg/Header", 2.0, 2.0)]
    assert relay.status_topic.topic == "/opti_track/pose_relay/health"
    assert relay.sources and not relay.external


@pytest.mark.parametrize("profile_name", ["sim", "real", "hil"])
def test_cable_profile_graphs_are_unchanged_by_the_opti_track_graph(profile_name):
    profile = get_system_profile(profile_name)
    expected = _CABLE_PROFILE_GRAPHS[profile_name]

    assert [entity.entity_id for entity in profile.entities] == expected["entities"]
    assert _lifecycle_edges(profile) == expected["lifecycle_edges"]
    # In SIM the charger/gripper driver waits for the simulated board.
    board = {"charger_gripper": {"charger_gripper_board": "ready"}} if profile_name == "sim" else {}
    assert _without_configuration_server(profile.service_dependencies()) == {
        "mission_executor": {"micro_ros_agent": "ready"},
        "custom_operation": {"micro_ros_agent": "ready"},
        **board,
    }
    _assert_parameter_entities_wait_for_the_configuration_server(profile)
    assert [service.service_id for service in profile.services] == [
        "configuration_server",
        "micro_ros_agent",
        "arming_authority",
        *(["charger_gripper_board"] if profile_name == "sim" else []),
    ]


@pytest.mark.parametrize("profile_name", _PROFILES)
def test_every_profile_validates_as_a_supervision_graph(profile_name):
    profile = get_system_profile(profile_name)

    Supervisor.validate_supervision_config(profile.build_supervision_config())
    assert set(profile.build_supervision_config()["managed_nodes"]) == set(profile.entity_map())


def test_profile_validation_rejects_a_dependency_on_a_node_the_profile_does_not_run():
    profile = SystemProfileSpec(
        name="opti_track",
        entities=(
            SystemEntitySpec(
                entity_id="maneuver_controller",
                launch_factory=lambda _profile_name: None,
                managed_node=ManagedNodeSpec(
                    node_name="maneuver_controller",
                    node_namespace="/control/maneuver_controller",
                    active_depend={"pl_mapper": "active"},
                ),
            ),
        ),
    )

    with pytest.raises(ValueError, match="'pl_mapper', which profile 'opti_track' does not run"):
        system_spec_module._validate_profile(profile)


def test_hil_profile_runs_pi_px4_tf_without_pi_sensors_or_gazebo(monkeypatch):
    monkeypatch.delenv("III_MICRO_ROS_AGENT_UDP_PORT", raising=False)
    profile = get_system_profile("hil")
    entity_ids = set(profile.entity_map())

    assert {"tf", "pl_mapper", "mission_executor", "custom_operation"} <= entity_ids
    # The Pi publishes dynamic world->drone from PX4 odometry. Workstation
    # Gazebo must not publish a competing dynamic transform.
    assert profile.entity_map()["tf"].managed_node.node_name == "tf_real_launch_manager"
    assert {"cable_camera", "mmwave", "sim_assets", "charger_gripper"}.isdisjoint(entity_ids)
    assert all("hil" in entity.profiles for entity in profile.entities)
    assert profile.service_map()["micro_ros_agent"].command("hil") == _agent("MicroXRCEAgent udp4 -p 8890")
    # HIL runs only the SITL agent. The physical PX4 transport is intentionally
    # excluded so it cannot consume Pi capacity or perturb the virtual mission.
    assert "micro_ros_agent_physical" not in profile.service_map()

    supervision_config = profile.build_supervision_config()
    assert supervision_config["managed_nodes"]["hough_transformer"]["active_depend"] == {
        "tf": "active",
    }
    assert supervision_config["managed_nodes"]["pl_mapper"]["active_depend"] == {
        "pl_dir_computer": "active",
        "tf": "active",
    }
    assert supervision_config["managed_nodes"]["pl_dir_computer"]["active_depend"] == {
        "hough_transformer": "active",
        "tf": "active",
    }
    assert supervision_config["managed_nodes"]["maneuver_controller"]["active_depend"]["tf"] == "active"
    assert "tf" in supervision_config["managed_nodes"]
    assert "charger_gripper" not in supervision_config["managed_nodes"]["mission_executor"]["config_depend"]


def test_onboard_nodes_use_sim_time_only_in_sim(monkeypatch):
    # HIL runs the onboard stack on wall time like the real drone; the 250 Hz
    # /clock cost each Pi node 4-5 % of a core. The configuration server
    # needs no sim time in any profile (it runs with the default, wall time).
    monkeypatch.setattr(system_spec_module, "Node", lambda **kwargs: kwargs)
    monkeypatch.setattr(system_spec_module, "resolve_ros_params_file", lambda profile_name: f"{profile_name}.yaml")
    monkeypatch.setattr(system_spec_module, "get_package_prefix", lambda package: f"/opt/{package}")
    for profile_name, expected in (("sim", True), ("hil", False)):
        profile = get_system_profile(profile_name)
        entities = profile.entity_map()
        use_sim_time = {
            entity_id: entities[entity_id].launch_factory(profile_name)["parameters"][1]["use_sim_time"]
            for entity_id in ("maneuver_controller", "mission_executor")
        }
        assert use_sim_time == {
            "maneuver_controller": expected,
            "mission_executor": expected,
        }
        assert "use_sim_time" not in profile.service_map()["configuration_server"].command(profile_name)


def test_python_nodes_on_sim_time_take_the_coarse_clock(monkeypatch):
    # Gazebo's /clock (250 Hz) took 96 % of a core in the charger/gripper
    # driver (rclpy); in SIM it reads the coarse clock instead. C++ nodes keep
    # /clock; nothing is remapped outside SIM (wall time there).
    monkeypatch.setattr(system_spec_module, "Node", lambda **kwargs: kwargs)
    monkeypatch.setattr(system_spec_module, "resolve_ros_params_file", lambda profile_name: f"{profile_name}.yaml")
    monkeypatch.setattr(system_spec_module, "get_package_prefix", lambda package: f"/opt/{package}")
    for profile_name in ("sim", "hil", "real"):
        entities = get_system_profile(profile_name).entity_map()
        controller = entities["maneuver_controller"].launch_factory(profile_name)
        assert controller["remappings"] is None
        if "charger_gripper" not in entities:  # hil: the Pi runs the driver
            continue
        driver = entities["charger_gripper"].launch_factory(profile_name)
        expected = [("/clock", "/simulation/clock_coarse")] if profile_name == "sim" else None
        assert driver["remappings"] == expected, profile_name
    assert system_spec_module.COARSE_CLOCK_TOPIC == "/simulation/clock_coarse"


def test_custom_operation_uses_sim_time_only_in_sim():
    # custom_operation shares reference-stream deadlines with the maneuver
    # controller and mission executor, so its time base follows the same
    # profile rule (SIMULATION stays true in HIL for the simulated radar).
    import re
    import subprocess
    from pathlib import Path

    import yaml

    config = Path(__file__).resolve().parents[1] / "node_management_config" / "custom_operation.yaml"
    command = yaml.safe_load(config.read_text())["command"]
    argument = re.search(r"use_sim_time:=(\S+ .*\))", command).group(1)
    for profile_name, expected in (("sim", "true"), ("hil", "false"), ("real", "false")):
        value = subprocess.run(
            ["bash", "-c", f"echo {argument}"],
            env={"III_SYSTEM_PROFILE": profile_name, "SIMULATION": "true", "PATH": "/usr/bin:/bin"},
            capture_output=True, text=True, check=True,
        ).stdout.strip()
        assert value == expected, (profile_name, value)


def test_hil_micro_ros_port_can_be_overridden(monkeypatch):
    monkeypatch.setenv("III_MICRO_ROS_AGENT_UDP_PORT", "9999")

    assert get_system_profile("hil").service_map()["micro_ros_agent"].command("hil") == _agent("MicroXRCEAgent udp4 -p 9999")


def test_micro_ros_agent_binary_can_be_bound_to_host_tool(monkeypatch):
    monkeypatch.setenv(
        "III_MICRO_ROS_AGENT_BINARY",
        "/opt/iii/tools/micro-xrce-agent/bin/MicroXRCEAgent",
    )

    assert get_system_profile("hil").service_map()["micro_ros_agent"].command("hil") == (
        _agent("/opt/iii/tools/micro-xrce-agent/bin/MicroXRCEAgent udp4 -p 8890")
    )


def test_launch_description_wraps_each_entity_in_a_profile_group(tmp_path, monkeypatch):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path / "config"))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / "operations"))

    profile = get_system_profile("sim")
    group = build_entity_launch_group(profile.name, profile.entities[0])

    assert isinstance(group, GroupAction)
    sub_entities = group.get_sub_entities()
    context = LaunchContext()
    environment = {
        perform_substitutions(context, entity.name): perform_substitutions(context, entity.value)
        for entity in sub_entities
        if isinstance(entity, SetEnvironmentVariable)
    }
    assert environment["III_SYSTEM_PROFILE"] == "sim"
    # Node logs are the daemon's captured output in the open flight: no
    # per-entity ROS log directory and no session variables.
    assert "ROS_LOG_DIR" not in environment
    assert not any(name.startswith("III_SESSION") for name in environment)

    description = build_system_launch_description("sim")
    assert len(description.entities) == len(profile.entities)


@pytest.mark.parametrize("profile_name", _PROFILES)
def test_every_launched_entity_disables_ros_file_logging_and_launch_log_output(profile_name, monkeypatch):
    captured = []
    monkeypatch.setattr(system_spec_module, "Node", lambda **kwargs: captured.append(kwargs) or kwargs)
    monkeypatch.setattr(system_spec_module, "resolve_ros_params_file", lambda name: f"/active/{name}.yaml")
    monkeypatch.setattr(system_spec_module, "resolve_node_management_config", lambda name: f"/cfg/{name}")

    profile = get_system_profile(profile_name)
    for entity in profile.entities:
        entity.launch_factory(profile_name)

    assert len(captured) == len(profile.entities)
    for kwargs in captured:
        assert "--disable-external-lib-logs" in kwargs["ros_arguments"]
        # Neither the launch log file nor the screen: the daemon receives the
        # output as process events and writes it into the open flight.
        assert kwargs["output"] == {"stdout": [], "stderr": []}

    # A direct `ros2 launch` shows the output instead.
    captured.clear()
    build_system_launch_description(profile_name)
    assert {str(kwargs["output"]) for kwargs in captured} == {"screen"}


def test_wrapped_ros2_run_commands_disable_ros_file_logging():
    import yaml

    config_dir = Path(system_spec_module.__file__).resolve().parents[1] / "node_management_config"
    for name in ("custom_operation.yaml", "cable_camera.yaml"):
        command = yaml.safe_load((config_dir / name).read_text(encoding="utf-8"))["command"]
        # cable_camera prepares its device parameter file first, then execs ros2 run.
        assert (command.startswith("ros2 run ") or " && exec ros2 run " in command), name
        assert command.rstrip().endswith("--disable-external-lib-logs"), name


def test_cable_camera_gets_the_resolved_device_in_a_node_specific_file():
    import yaml

    config_dir = Path(system_spec_module.__file__).resolve().parents[1] / "node_management_config"
    command = yaml.safe_load((config_dir / "cable_camera.yaml").read_text(encoding="utf-8"))["command"]
    # usb_cam mis-resolves the /dev/iii/cable-camera symlink; the resolved path
    # goes into a parameter file for its node, loaded after the system file.
    assert "readlink -f /dev/iii/cable-camera" in command
    assert command.index("--params-file ${III_SYSTEM_PARAMETER_FILE") < command.index(
        "--params-file /tmp/iii-cable-camera-device.yaml"
    )
    assert "/sensor/cable_camera/usb_cam:" in command and "-r __node:=usb_cam" in command


@pytest.mark.parametrize("profile_name", _PROFILES)
def test_the_retired_rosbag_recorder_is_gone(profile_name):
    profile = get_system_profile(profile_name)

    assert "rosbag_recorder" not in profile.entity_map()
    for entity in profile.managed_entities():
        assert "rosbag_recorder" not in entity.managed_node.config_depend
        assert "rosbag_recorder" not in entity.managed_node.active_depend


def test_tmux_spec_only_references_entities_from_the_profile():
    profile = get_system_profile("sim")
    tmux_spec = get_tmux_session_spec("sim")
    known_entities = set(profile.entity_map()) | set(profile.service_map())

    assert tmux_spec.session_name == "iii_sim"
    window_names = [window.name for window in tmux_spec.windows]
    assert window_names.index("services") < window_names.index("background")
    assert any(
        window.name == "services"
        and any(pane.target == "micro_ros_agent" for pane in window.panes)
        for window in tmux_spec.windows
    )

    for window in tmux_spec.windows:
        for pane in window.panes:
            if pane.target is not None:
                assert pane.target in known_entities


@pytest.mark.parametrize(
    ("profile_name", "services"),
    [
        ("opti_track", ["micro_ros_agent", "arming_authority", "opti_track_pose_relay"]),
        ("real", ["micro_ros_agent", "arming_authority"]),
    ],
)
def test_tmux_services_window_follows_the_profile_services(profile_name, services):
    window = next(
        window for window in get_tmux_session_spec(profile_name).windows if window.name == "services"
    )

    assert [pane.target for pane in window.panes] == services


def test_tmux_spec_has_no_log_targets_unknown_to_every_profile():
    # logs_window() silently drops unknown targets, so a stale name (such as a
    # retired service) would never fail at runtime. Guard the source instead.
    import ast
    import inspect

    from iii_drone_supervision import tmux_spec

    known = set()
    for profile_name in ("sim", "hil", "real", "opti_track"):
        profile = get_system_profile(profile_name)
        known |= set(profile.entity_map()) | set(profile.service_map())
    targets = [
        argument.value
        for node in ast.walk(ast.parse(inspect.getsource(tmux_spec)))
        if isinstance(node, ast.Call)
        and getattr(node.func, "id", None) == "logs_window"
        for argument in node.args[2:]
        if isinstance(argument, ast.Constant)
    ]
    assert targets
    assert sorted(set(targets) - known) == []


def test_tmux_spec_accepts_an_isolated_session_name(monkeypatch):
    monkeypatch.setenv("III_SYSTEM_TMUX_SESSION", "iii_sim_dataset28")

    assert get_tmux_session_spec("sim").session_name == "iii_sim_dataset28"


_CAPABILITIES = {
    "sim": {
        "charger_gripper": "payload",
        "hough_transformer": "perception",
        "pl_dir_computer": "perception",
        "pl_mapper": "perception",
        "sim_assets": "perception",
        "powerline_overview_provider": "overview",
        "pylon_overview_provider": "overview",
    },
    "real": {
        "charger_gripper": "payload",
        "cable_camera": "perception",
        "mmwave": "perception",
        "hough_transformer": "perception",
        "pl_dir_computer": "perception",
        "pl_mapper": "perception",
        "powerline_overview_provider": "overview",
        "pylon_overview_provider": "overview",
    },
    # The workstation simulates the HIL payload and sensors.
    "hil": {
        "hough_transformer": "perception",
        "pl_dir_computer": "perception",
        "pl_mapper": "perception",
        "powerline_overview_provider": "overview",
        "pylon_overview_provider": "overview",
    },
    "opti_track": {},
}


@pytest.mark.parametrize("profile_name", _PROFILES)
def test_payload_perception_and_overview_entities_are_optional_capabilities(profile_name):
    profile = get_system_profile(profile_name)
    capabilities = {
        entity.entity_id: entity.capability for entity in profile.entities if entity.optional
    }

    assert capabilities == _CAPABILITIES[profile_name]
    managed = profile.build_supervision_config()["managed_nodes"]
    for entity_id, node in managed.items():
        assert node.get("optional", False) == (entity_id in capabilities)
        assert node.get("capability") == capabilities.get(entity_id)
    # Control, the executor and custom operations never wait for them.
    for required in ("maneuver_controller", "mission_executor", "custom_operation", "tf"):
        dependencies = {**managed[required].get("config_depend", {}), **managed[required].get("active_depend", {})}
        assert not set(dependencies) & set(capabilities), required


def test_the_executor_watches_the_capability_nodes_of_its_profile(monkeypatch):
    monkeypatch.setattr(system_spec_module, "Node", lambda **kwargs: kwargs)
    monkeypatch.setattr(system_spec_module, "resolve_ros_params_file", lambda profile_name: f"/{profile_name}.yaml")

    real = get_system_profile("real")
    parameters = real.entity_map()["mission_executor"].launch_factory("real")["parameters"]
    assert parameters[2] == {
        # The subsystem_ids of /supervision/system_health: a recovery that gave
        # up refuses the capability at once (SIM 2026-12-10).
        "capability_supervision_entities": [
            "overview=powerline_overview_provider",
            "overview=pylon_overview_provider",
            "payload=charger_gripper",
            "perception=cable_camera",
            "perception=hough_transformer",
            "perception=mmwave",
            "perception=pl_dir_computer",
            "perception=pl_mapper",
        ],
        "capability_lifecycle_nodes": [
            "overview=/mission/powerline_overview_provider/powerline_overview_provider",
            "overview=/mission/pylon_overview_provider/pylon_overview_provider",
            "payload=/payload/charger_gripper/charger_gripper",
            "perception=/managed_nodes/cable_camera_manager",
            "perception=/perception/hough_transformer/hough_transformer",
            "perception=/perception/pl_dir_computer/pl_dir_computer",
            "perception=/perception/pl_mapper/pl_mapper",
            "perception=/sensor/mmwave/mmwave",
        ]
    }
    hil = get_system_profile("hil").entity_map()["mission_executor"].launch_factory("hil")["parameters"]
    assert not any(entry.startswith("payload=") for entry in hil[2]["capability_lifecycle_nodes"])
    assert not any(entry.startswith("payload=") for entry in hil[2]["capability_supervision_entities"])
    sim = get_system_profile("sim").entity_map()["mission_executor"].launch_factory("sim")["parameters"]
    assert "perception=sim_assets" in sim[2]["capability_supervision_entities"]
    # No capability entity runs in the lab: no watch list, no refusals.
    opti_track = get_system_profile("opti_track").entity_map()["mission_executor"].launch_factory("opti_track")
    assert len(opti_track["parameters"]) == 2


def test_the_charger_gripper_runs_the_public_driver_with_iiis_bench_interlock(monkeypatch):
    # The driver lives in src/magnetic-charger-gripper-ros2 and runs in real
    # and in SIM (against the simulated board's pseudo-terminal); III's bench
    # interlock (Core's awareness, the mission status) is loaded into it by
    # name, and the profile's parameter file carries the
    # /payload/charger_gripper/* parameters (plain ROS parameters, served by
    # the configuration server by name).
    monkeypatch.setattr(system_spec_module, "Node", lambda **kwargs: kwargs)
    monkeypatch.setattr(system_spec_module, "resolve_ros_params_file", lambda profile_name: f"/{profile_name}.yaml")
    monkeypatch.setattr(system_spec_module, "get_package_prefix", lambda package: f"/opt/{package}")
    for profile_name in ("real", "sim"):
        entity = get_system_profile(profile_name).entity_map()["charger_gripper"]
        launch = entity.launch_factory(profile_name)
        assert (launch["package"], launch["executable"]) == ("magnetic_charger_gripper", "charger_gripper_node.py")
        assert (launch["namespace"], launch["name"]) == ("/payload/charger_gripper", "charger_gripper")
        assert launch["parameters"][0] == f"/{profile_name}.yaml"
        assert {"bench_interlock": "iii_drone_core.payload.bench_interlock:IIIBenchInterlock"} in launch["parameters"]
        assert entity.parameter_nodes == ("/payload/charger_gripper/charger_gripper",)
    sim = get_system_profile("sim")
    assert sim.entity_map()["charger_gripper"].service_depend["charger_gripper_board"] == "ready"
    board = sim.service_map()["charger_gripper_board"]
    assert board.boot_scoped
    command = board.command("sim")
    assert "/opt/magnetic_charger_gripper_sim/lib/magnetic_charger_gripper_sim/sim_charger_gripper_board" in command
    assert "serial_link:=/tmp/magnetic_charger_gripper_sim/board" in command
    for profile_name in ("real", "opti_track", "hil"):
        assert "charger_gripper_board" not in get_system_profile(profile_name).service_map()


def test_the_sim_parameter_set_points_the_driver_at_the_simulated_board():
    sim_set = (Path(__file__).resolve().parents[2] / "III-Drone-Configuration" / "config" / "parameter_sets"
               / "sim" / "tracked" / "default.yaml")
    if not sim_set.is_file():
        pytest.skip("III-Drone-Configuration is not checked out beside Supervision")
    values = yaml.safe_load(sim_set.read_text())["/**"]["ros__parameters"]
    assert values["/payload/charger_gripper/serial_port"] == system_spec_module.SIM_CHARGER_GRIPPER_BOARD_LINK
    assert values["/payload/charger_gripper/status_feedback"] is True
    assert values["/payload/charger_gripper/command_interface"] == "serial"


def test_profile_validation_rejects_a_required_entity_on_an_optional_one():
    profile = SystemProfileSpec(
        name="real",
        entities=(
            SystemEntitySpec(
                entity_id="pl_mapper",
                launch_factory=lambda _profile_name: None,
                managed_node=ManagedNodeSpec(node_name="pl_mapper", node_namespace="/perception/pl_mapper"),
                capability="perception",
            ),
            SystemEntitySpec(
                entity_id="mission_executor",
                launch_factory=lambda _profile_name: None,
                managed_node=ManagedNodeSpec(
                    node_name="mission_executor",
                    node_namespace="/mission/mission_executor",
                    config_depend={"pl_mapper": "active"},
                ),
            ),
        ),
    )

    with pytest.raises(ValueError, match="Required entity 'mission_executor' depends on optional entity 'pl_mapper'"):
        system_spec_module._validate_profile(profile)


def test_node_management_config_is_always_the_installed_copy(tmp_path, monkeypatch):
    # One authoritative path on every host: the installed share copy (a symlink
    # to src/ in a --symlink-install build, a deployed copy on the Pi). Neither
    # the source tree nor NODE_MANAGEMENT_CONFIG_DIR may shadow it.
    override = tmp_path / "override"
    override.mkdir()
    (override / "cable_camera.yaml").write_text("node_name: shadow\n", encoding="utf-8")
    workspace = tmp_path / "ws"
    (workspace / "src" / "III-Drone-Supervision" / "node_management_config").mkdir(parents=True)
    (workspace / "src" / "III-Drone-Supervision" / "node_management_config" / "cable_camera.yaml").write_text(
        "node_name: source\n", encoding="utf-8"
    )
    monkeypatch.setenv("NODE_MANAGEMENT_CONFIG_DIR", str(override))
    monkeypatch.setenv("WORKSPACE_DIR", str(workspace))
    monkeypatch.setattr(
        system_spec_module, "get_package_share_directory", lambda package: f"/install/share/{package}"
    )

    assert system_spec_module.resolve_node_management_config("cable_camera.yaml") == (
        "/install/share/iii_drone_supervision/node_management_config/cable_camera.yaml"
    )


@pytest.mark.parametrize("profile_name", _PROFILES)
def test_the_dds_agent_and_the_arming_authority_are_boot_level_entities(profile_name, monkeypatch):
    """One agent per profile, up from boot (HIL keeps its SITL port 8890)."""
    monkeypatch.delenv("III_MICRO_ROS_AGENT_COMMAND", raising=False)
    monkeypatch.delenv("III_MICRO_ROS_AGENT_UDP_PORT", raising=False)
    monkeypatch.setattr(system_spec_module, "get_package_prefix", lambda package: f"/opt/{package}")
    profile = get_system_profile(profile_name)
    agents = [service for service in profile.services if "MicroXRCEAgent" in service.command(profile_name)
              or service.service_id == "micro_ros_agent"]
    assert [agent.service_id for agent in agents] == ["micro_ros_agent"]
    relay = {"opti_track_pose_relay"} if profile_name == "opti_track" else set()
    board = {"charger_gripper_board"} if profile_name == "sim" else set()
    assert {service.service_id for service in profile.boot_services()} == {
        "configuration_server",
        "micro_ros_agent",
        "arming_authority",
        *relay,
        *board,
    }
    authority = profile.service_map()["arming_authority"]
    # Line buffered (stdbuf), so its output reaches the flight's log at once.
    assert authority.command(profile_name).startswith(
        f"{line_buffered_prefix()} /opt/iii_drone_mission/lib/iii_drone_mission/arming_authority".lstrip()
    )
    assert authority.readiness_topics[0].topic == "/arming_authority/status"
    assert authority.health_restart_after_sec and authority.restart_on_exit
    assert profile.service_map()["micro_ros_agent"].health_restart_after_sec is None
    port = "8890" if profile_name == "hil" else "8888"
    assert profile.service_map()["micro_ros_agent"].command(profile_name).endswith(f"udp4 -p {port} -v 4")
    # Every service of every profile is boot-level now.
    assert all(service.scope == "boot" for service in profile.services)


@pytest.mark.parametrize("profile_name", _PROFILES)
def test_the_configuration_server_is_an_always_on_boot_level_entity(profile_name, monkeypatch):
    monkeypatch.setattr(system_spec_module, "get_package_prefix", lambda package: f"/opt/{package}")
    profile = get_system_profile(profile_name)
    server = profile.service_map()["configuration_server"]

    # Boot-level: started at the boot, left alone by start/stop/restart; not a
    # lifecycle node, so the supervisor never transitions it.
    assert server.boot_scoped and server.autostart and server.restart_on_exit
    assert "configuration_server" not in profile.entity_map()
    assert "configuration_server" not in profile.build_supervision_config()["managed_nodes"]
    # Restarted with the bounded backoff, and when its heartbeat stays away.
    assert server.restart_delay_sec == 2.0 and server.restart_backoff_max_sec == 30.0
    assert server.health_restart_after_sec == 15.0
    # A stop waits longer than the server's own drain of a write in progress.
    assert server.stop_timeout_sec > 15.0
    assert [(topic.topic, topic.message_type) for topic in server.readiness_topics] == [
        ("/configuration/configuration_server/heartbeat", "std_msgs/msg/Header")
    ]
    # Run directly with its profile and the nodes it may serve.
    command = server.command(profile_name)
    assert command.startswith("exec env ")
    assert f"III_SYSTEM_PROFILE={profile_name} " in command
    nodes = ",".join(profile.managed_parameter_nodes())
    assert f"III_CONFIGURATION_MANAGED_PARAMETER_NODES={nodes} " in command
    assert "/opt/iii_drone_configuration/lib/iii_drone_configuration/configuration_server_node.py" in command
    assert command.endswith("--ros-args --disable-external-lib-logs")
    assert "--params-file" not in command
    _assert_parameter_entities_wait_for_the_configuration_server(profile)


def test_the_tmux_session_keeps_the_configuration_server_log_window():
    windows = {window.name: window for window in get_tmux_session_spec("sim").windows}
    assert [pane.target for pane in windows["configuration"].panes] == ["configuration_server"]


def _agent(command: str) -> str:
    """The DDS agent's command line: line buffered (stdbuf) at verbosity 4."""
    prefix = line_buffered_prefix()
    return f"{prefix + ' ' if prefix else ''}{command} -v 4"


def test_every_wrapper_configuration_logs_at_info_or_warn():
    """Logging audit L3 (S12): a wrapper at ``debug`` logs its every lifecycle detail in flight."""
    directory = Path(__file__).resolve().parents[1] / "node_management_config"
    levels = {}
    for path in sorted(directory.glob("*.yaml")):
        document = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        levels[path.name] = document.get("log_level", "info")
    assert levels, directory
    assert {name: level for name, level in levels.items() if level not in ("info", "warn")} == {}
