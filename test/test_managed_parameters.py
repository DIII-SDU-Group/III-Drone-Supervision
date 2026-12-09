"""Only managed nodes may use III managed parameters (the Configurator).

The configuration server serves III managed parameters only to the nodes the
system specification lists in the managed entities' ``parameter_nodes``
(``SystemProfileSpec.managed_parameter_nodes``). Always-on code must not use
the node-side Configurator: the system daemon and supervisor (this package,
``flight_data/`` included) and every boot-level entity (``scope="boot"``),
found from the spec so a new boot-level entity is checked without editing
this test. Being a client of the configuration server (the Runtime API's
manifest, apply and snapshots) is allowed; only the Configurator is not.

The configuration server itself is a boot-level entity. It is allowed: it
serves the Configurator (the managed nodes' parameters) and never uses it, so
its sources are scanned like every other boot-level entity's.
"""

from __future__ import annotations

from pathlib import Path
import re

import pytest

from iii_drone_supervision import system_spec
from iii_drone_supervision.system_spec import SERVICE_SCOPE_BOOT, get_system_profile

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PACKAGE_ROOT.parents[1]
PROFILES = ("sim", "real", "opti_track", "hil")

# The node-side Configurator, in C++ and Python: an include or import, a class
# reference or a construction.
CONFIGURATOR = re.compile(
    r"iii_drone_configuration/configurator\.hpp"
    r"|configuration::Configurator\b"
    r"|\bConfigurator\s*<"
    r"|iii_drone_configuration\.configurator\b"
    r"|from\s+iii_drone_configuration\s+import\s+[^\n]*\bConfigurator\b"
    r"|from\s+\.+configurator\s+import"
    r"|\bConfigurator\s*\("
)
SOURCE_SUFFIXES = (".py", ".cpp", ".hpp", ".h", ".cc")


def configurator_users(root: Path) -> list[str]:
    return sorted(
        str(path.relative_to(root))
        for path in root.rglob("*")
        if path.is_file() and path.suffix in SOURCE_SUFFIXES and "__pycache__" not in path.parts
        and CONFIGURATOR.search(path.read_text(errors="replace"))
    )


def boot_services():
    seen = {}
    for profile_name in PROFILES:
        for service in get_system_profile(profile_name).services:
            if service.scope == SERVICE_SCOPE_BOOT:
                seen[service.service_id] = service
    return seen


def test_the_scan_finds_a_configurator(tmp_path):
    (tmp_path / "node.cpp").write_text("#include <iii_drone_configuration/configurator.hpp>\n")
    (tmp_path / "member.hpp").write_text("iii_drone::configuration::Configurator<rclcpp::Node>::SharedPtr c_;\n")
    (tmp_path / "node.py").write_text("from iii_drone_configuration.configurator import Configurator\n")
    (tmp_path / "client.py").write_text("from iii_drone_configuration.schema_utils import resolve_schema_file\n")
    assert configurator_users(tmp_path) == ["member.hpp", "node.cpp", "node.py"]


def test_the_daemon_and_supervisor_use_no_configurator():
    assert configurator_users(PACKAGE_ROOT / "iii_drone_supervision") == []


def test_there_are_boot_level_entities_and_each_says_where_its_source_is():
    services = boot_services()
    # The OptiTrack pose relay (opti_track) is one: its settings are host
    # settings (III_OPTI_TRACK_*) and its calibration a file.
    assert {"micro_ros_agent", "arming_authority", "configuration_server", "opti_track_pose_relay"} <= set(services)
    for service_id, service in services.items():
        assert service.external or service.sources, (
            f"boot-level entity {service_id} must name its sources (scanned for the Configurator) "
            "or be external (a third-party binary)"
        )


@pytest.mark.parametrize("service_id", sorted(boot_services()))
def test_a_boot_level_entity_uses_no_configurator(service_id):
    service = boot_services()[service_id]
    for source in service.sources:
        root = WORKSPACE_ROOT / source
        if not root.exists():
            pytest.skip(f"{source} is not checked out next to this package")
        files = [root] if root.is_file() else list(root.rglob("*"))
        assert any(path.suffix in SOURCE_SUFFIXES for path in files), f"{source} holds no sources"
        users = configurator_users(root) if root.is_dir() else (
            [root.name] if CONFIGURATOR.search(root.read_text()) else []
        )
        assert users == [], f"boot-level entity {service_id} uses the Configurator: {users}"


@pytest.mark.parametrize("profile_name", PROFILES)
def test_a_boot_level_entity_gets_no_managed_parameters(profile_name, monkeypatch):
    monkeypatch.setattr(system_spec, "get_package_prefix", lambda package: f"/opt/{package}")
    monkeypatch.setattr(system_spec, "resolve_ros_params_file", lambda profile: "/params/active.yaml")
    profile = get_system_profile(profile_name)
    managed = profile.managed_parameter_nodes()
    for service in profile.services:
        if service.scope != SERVICE_SCOPE_BOOT:
            continue
        command = service.command(profile_name)
        assert "--params-file" not in command and "/params/active.yaml" not in command, command
        assert service.service_id not in profile.entity_map()
        assert not any(node.rsplit("/", 1)[-1] == service.service_id for node in managed)
    # No entity depends on a boot-level entity for managed parameters, and the
    # configuration server is never a dependency of one.
    assert "configuration_server" not in {
        service_id for service in profile.services for service_id in getattr(service, "service_depend", {})
    }


@pytest.mark.parametrize("profile_name", PROFILES)
def test_only_managed_entities_name_parameter_nodes(profile_name):
    profile = get_system_profile(profile_name)
    for entity in profile.entities:
        if entity.parameter_nodes:
            assert entity.managed_node is not None, f"{entity.entity_id} is not a managed entity"
        for node in entity.parameter_nodes:
            assert node.startswith("/") and "//" not in node, node
    managed = profile.managed_parameter_nodes()
    # The executor and the control chain are on every profile.
    assert "/mission/mission_executor/mission_executor" in managed
    # The executor's behavior tree node has its own Configurator (Mission TreeProvider).
    assert "/mission/behavior_tree/behavior_tree" in managed
    assert "/control/maneuver_controller/maneuver_controller" in managed
    assert "/custom_operation" in managed
    assert "/drone_frame_broadcaster/drone_frame_broadcaster" in managed
    assert "/configuration/configuration_server/configuration_server" not in managed
    assert not any("arming_authority" in node for node in managed)


@pytest.mark.parametrize("profile_name", PROFILES)
def test_the_configuration_server_is_given_the_managed_parameter_nodes(profile_name, monkeypatch):
    monkeypatch.setattr(system_spec, "get_package_prefix", lambda package: f"/opt/{package}")
    profile = get_system_profile(profile_name)
    environment = system_spec.configuration_server_environment(profile_name)
    assert environment == {
        "III_SYSTEM_PROFILE": profile_name,
        "III_CONFIGURATION_MANAGED_PARAMETER_NODES": ",".join(profile.managed_parameter_nodes()),
    }
    # The server reads the list as it is written here (comma separated).
    names = environment["III_CONFIGURATION_MANAGED_PARAMETER_NODES"].split(",")
    assert names == list(profile.managed_parameter_nodes()) and all(names)
    command = profile.service_map()["configuration_server"].command(profile_name)
    assert f"III_CONFIGURATION_MANAGED_PARAMETER_NODES={environment['III_CONFIGURATION_MANAGED_PARAMETER_NODES']}" in command


def test_the_configuration_server_serves_the_configurator_without_using_it():
    server = boot_services()["configuration_server"]
    assert server.sources and not server.external
    scanned = [WORKSPACE_ROOT / source for source in server.sources]
    if not all(path.exists() for path in scanned):
        pytest.skip("III-Drone-Configuration is not checked out next to this package")
    # The node-side Configurator lives beside it and is what it serves.
    configurator = WORKSPACE_ROOT / "src/III-Drone-Configuration/iii_drone_configuration/configurator.py"
    assert configurator not in scanned
    for path in scanned:
        assert not CONFIGURATOR.search(path.read_text()), path
    # It is the server the managed nodes' Configurator announces itself to.
    assert "/configuration/configuration_server/managed_node_available" in configurator.read_text()
