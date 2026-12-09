"""Dry configure: every managed parameter node of every profile, with real ROS,
against the real schema, the profile's tracked default and the configuration
server's managed-node allowlist (docs/configuration-system.md, "Schema
consistency").

For each profile (sim, real, opti_track, hil) the test seeds a private
configuration root from the installed configuration contract (the profile's
tracked default, through its parameter family), starts the configuration
server exactly as the system specification starts it (its managed-node
allowlist included), and then launches the profile's
managed-parameter entities ONE AT A TIME, each the way the system daemon does
(a node entity through build_entity_launch_group, a wrapped process through
its installed node-management command):

* a lifecycle node is configured and must succeed (CONFIGURE_PEERS: a peer
  its configure waits for is started and activated first);
* each node of the process that declares managed parameters, listed in the
  specification or not (the mission executor's behavior tree node), must be
  served, not refused, by the configuration server; every managed parameter it
  declares must be in the tracked default, and its value on the node must be
  the tracked default's, with the same type. A missing, unknown or mistyped
  parameter fails here, as does a node that never receives the parameter file
  or the server's values;
* the process is stopped before the next entity starts.

No hardware or PX4 is involved. NO_PX4_DECLARATION_ONLY lists the nodes that
spin only once PX4 has registered them; they are checked to survive their
declarations only.

Runs in a ROS domain of its own (domain_coordinator), discovery on localhost.
Takes about 7 minutes; III_SKIP_DRY_CONFIGURE=1 skips it locally.
"""

from __future__ import annotations

import contextlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import textwrap
import threading
import time

import pytest
import yaml

rclpy = pytest.importorskip("rclpy")
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402

PROFILES = ("sim", "real", "opti_track", "hil")
CONFIGURATION_SERVER = "/configuration/configuration_server/configuration_server"
REFUSED_TOPIC = "/configuration/configuration_server/managed_node_refused"
DECLARED_SERVICE = "/configuration/configuration_server/get_declared_parameters"
LIVE_STACK_DOMAINS = {42, 74}

# Nodes whose process blocks before it spins until PX4 answers (no parameter
# service, no server reconciliation without PX4): checked for an error-free
# declaration (the Configurator's announcement) and to be served, not for values.
NO_PX4_DECLARATION_ONLY = {
    "/custom_operation": (
        "custom_operation declares in its constructor, then sleeps 10 s and registers its PX4 "
        "mode before it spins its executor"
    ),
}

# Entities whose configure blocks until a peer runs: entity -> the entities
# started, configured and activated before it (and stopped with it). The
# maneuver controller waits in configure for the trajectory generator's
# compute-reference service (its config_depend); the mission executor's
# config_depend does not block its configure, so it runs alone.
CONFIGURE_PEERS = {
    "maneuver_controller": ("trajectory_generator",),
}

# Nodes whose configure needs hardware absent here: the configure result is
# recorded but not required; the parameter checks still apply.
HARDWARE_AT_CONFIGURE: dict[str, str] = {}

# TODO(parameter-schema-consistency): dry-configure failures of the first run
# (December 2026), in the report of the change that added this test; the user
# decides each. "<profile>::<node>::<check>"; the list may only shrink.
KNOWN_FAILURES: dict[str, str] = {
    "hil::/mission/behavior_tree/behavior_tree::refused":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "hil::/mission/behavior_tree/behavior_tree::value::/behavior/select_target_line_method":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "hil::/mission/behavior_tree/behavior_tree::value::/control/maneuver_controller/minimum_target_altitude":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "hil::/mission/behavior_tree/behavior_tree::value::/control/maneuver_controller/reached_position_euclidean_distance_threshold":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "hil::/mission/behavior_tree/behavior_tree::value::/inspection_demo/battery_voltage_threshold_v":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "hil::/mission/behavior_tree/behavior_tree::value::/inspection_demo/max_pylon_powerline_direction_mismatch_rad":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::refused":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/behavior/horizontal_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/behavior/top_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/inspection_demo/battery_topic_timeout_s":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/inspection_demo/battery_voltage_threshold_v":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/inspection_demo/inspection_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/inspection_demo/pylon_end_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "opti_track::/mission/behavior_tree/behavior_tree::value::/inspection_demo/pylon_structure_extent_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::refused":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/behavior/horizontal_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/behavior/top_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/inspection_demo/battery_topic_timeout_s":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/inspection_demo/battery_voltage_threshold_v":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/inspection_demo/inspection_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/inspection_demo/pylon_end_clearance_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "real::/mission/behavior_tree/behavior_tree::value::/inspection_demo/pylon_structure_extent_m":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "sim::/mission/behavior_tree/behavior_tree::refused":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "sim::/mission/behavior_tree/behavior_tree::value::/behavior/select_target_line_method":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "sim::/mission/behavior_tree/behavior_tree::value::/control/maneuver_controller/minimum_target_altitude":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "sim::/mission/behavior_tree/behavior_tree::value::/control/maneuver_controller/reached_position_euclidean_distance_threshold":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "sim::/mission/behavior_tree/behavior_tree::value::/inspection_demo/battery_voltage_threshold_v":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
    "sim::/mission/behavior_tree/behavior_tree::value::/inspection_demo/max_pylon_powerline_direction_mismatch_rad":
        "TODO(F1): the behavior tree node (TreeProvider, inside the mission executor) is not in parameter_nodes, so the server refuses it, and it ignores the parameter file (use_global_arguments(false)): it runs on schema defaults",
}

NODE_TIMEOUT_S = 45.0
SETTLE_S = 2.0
DECLARATION_GRACE_S = 5.0
SERVED_TIMEOUT_S = 25.0


###############################################################################
# Environment
###############################################################################


def _ament_prefix(package: str) -> Path | None:
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    except ImportError:
        return None
    try:
        return Path(get_package_prefix(package))
    except PackageNotFoundError:
        return None


def _require_runtime():
    if os.environ.get("III_SKIP_DRY_CONFIGURE"):
        pytest.skip("III_SKIP_DRY_CONFIGURE is set")
    missing = [p for p in ("iii_drone_configuration", "iii_drone_core", "iii_drone_mission", "iii_drone_supervision")
               if _ament_prefix(p) is None]
    if missing:
        pytest.skip(f"not installed: {missing} (build the workspace first)")


@contextlib.contextmanager
def _test_domain():
    reserved = set(LIVE_STACK_DOMAINS)
    for name in ("ROS_DOMAIN_ID", "III_HIL_ROS_DOMAIN_ID", "III_DATASET_ROS_DOMAIN_ID"):
        value = os.environ.get(name, "").strip()
        if value.isdigit():
            reserved.add(int(value))
    try:
        import domain_coordinator
    except ImportError:
        yield next(d for d in range(150 + os.getpid() % 60, 233) if d not in reserved)
        return
    candidates = [d for d in range(1, 101) if d not in reserved]
    index = iter(range(len(candidates) * 2))

    def selector():
        return candidates[next(index) % len(candidates)]

    with domain_coordinator.domain_id(selector) as domain:
        yield int(domain)


class Graph:
    """The test's own rclpy context in the test domain."""

    def __init__(self, domain: int):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node(f"dry_configure_probe_{os.getpid()}", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.lock = threading.Lock()
        self.refused: list[str] = []
        from std_msgs.msg import String

        self.node.create_subscription(
            String, REFUSED_TOPIC, self._on_refused,
            QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_refused(self, msg):
        with self.lock:
            self.refused.append(msg.data)

    def call(self, srv_type, name: str, request, timeout: float = 5.0):
        client = self.node.create_client(srv_type, name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                return None
            future = client.call_async(request)
            deadline = time.monotonic() + timeout
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            return future.result() if future.done() else None
        finally:
            self.node.destroy_client(client)

    def has_node(self, fq_name: str) -> bool:
        return fq_name in {
            _normalize(f"{ns}/{name}") for name, ns in self.node.get_node_names_and_namespaces()
        }

    def shutdown(self):
        self.executor.shutdown(timeout_sec=2.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


def _normalize(name: str) -> str:
    return "/" + "/".join(part for part in str(name).split("/") if part)


def _wait(predicate, timeout: float, period: float = 0.1) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(period)
    return bool(predicate())


###############################################################################
# Processes
###############################################################################


LAUNCH_FILE = textwrap.dedent("""
    from launch import LaunchDescription
    from launch.actions import EmitEvent, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from iii_drone_supervision.system_spec import build_entity_launch_group, get_system_profile


    def generate_launch_description():
        profile = get_system_profile({profile!r})
        entity = profile.entity_map()[{entity!r}]
        return LaunchDescription([
            build_entity_launch_group(profile.name, entity, output="screen"),
            # A node that exits ends the launch: no respawn hides a crash.
            RegisterEventHandler(OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason="node exited"))])),
        ])
""")


class Process:
    def __init__(self, command, env: dict, log: Path, shell: bool = False):
        self.log = log
        self._file = log.open("w")
        self.popen = subprocess.Popen(
            command, env=env, stdout=self._file, stderr=subprocess.STDOUT, start_new_session=True,
            shell=shell, executable="/bin/bash" if shell else None,
        )

    def alive(self) -> bool:
        return self.popen.poll() is None

    def stop(self) -> None:
        if self.alive():
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self.popen.pid, signal.SIGINT)
            try:
                self.popen.wait(timeout=15)
            except subprocess.TimeoutExpired:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(self.popen.pid, signal.SIGKILL)
                self.popen.wait(timeout=5)
        else:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self.popen.pid, signal.SIGKILL)
        self._file.close()

    def tail(self, lines: int = 25) -> str:
        with contextlib.suppress(OSError):
            return "\n".join(self.log.read_text(errors="replace").splitlines()[-lines:])
        return ""


def _start_entity(system_spec, profile: str, entity, env: dict, work: Path, suffix: str = "") -> Process:
    stem = f"{profile}_{entity.entity_id}{'_' + suffix if suffix else ''}"
    log = work / f"{stem}.log"
    action = entity.launch_factory(profile)
    command = [
        "".join(getattr(part, "text", "") for part in parts) for parts in action.cmd
    ]
    config = next((arg for arg in command if arg.endswith(".yaml") and "node_management_config" in arg), None)
    if config is not None:
        # A wrapped process: run the wrapper's command as the wrapper does on activate.
        spec = yaml.safe_load(Path(config).read_text(encoding="utf-8"))
        return Process(spec["command"], env, log, shell=True)
    launch_file = work / f"{stem}.launch.py"
    launch_file.write_text(LAUNCH_FILE.format(profile=profile, entity=entity.entity_id), encoding="utf-8")
    return Process(["ros2", "launch", str(launch_file), "--noninteractive"], env, log)


###############################################################################
# Checks
###############################################################################


def _parameter_value(value):
    from rclpy.parameter import parameter_value_to_python

    return parameter_value_to_python(value)


def _same(a, b) -> bool:
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    return type(a) is type(b) and a == b  # noqa: E721 - a float parameter must not be an int


def _managed_parameters(graph: Graph, fq_name: str) -> dict | None:
    from rcl_interfaces.srv import GetParameters, ListParameters

    listed = graph.call(ListParameters, f"{fq_name}/list_parameters", ListParameters.Request(), timeout=5.0)
    if listed is None:
        return None
    names = sorted(name for name in listed.result.names if name.startswith("/"))
    if not names:
        return {}
    request = GetParameters.Request()
    request.names = names
    values = graph.call(GetParameters, f"{fq_name}/get_parameters", request, timeout=5.0)
    if values is None:
        return None
    return {name: _parameter_value(value) for name, value in zip(names, values.values)}


def _served(graph: Graph, fq_name: str) -> bool:
    from iii_drone_interfaces.srv import GetDeclaredParameters

    response = graph.call(GetDeclaredParameters, DECLARED_SERVICE, GetDeclaredParameters.Request(), timeout=5.0)
    if response is None:
        return False
    declared = yaml.safe_load(response.declared_parameters_yaml) or {}
    return any(fq_name in [_normalize(n) for n in (nodes or [])] for nodes in declared.values())


def _lifecycle_configure(graph: Graph, fq_name: str) -> str | None:
    """'success'/'failure'/'timeout' for a lifecycle node, None for a plain node."""
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState, GetState

    state = graph.call(GetState, f"{fq_name}/get_state", GetState.Request(), timeout=3.0)
    if state is None:
        return None
    request = ChangeState.Request()
    request.transition.id = Transition.TRANSITION_CONFIGURE
    response = graph.call(ChangeState, f"{fq_name}/change_state", request, timeout=NODE_TIMEOUT_S)
    if response is None:
        return "timeout"
    return "success" if response.success else "failure"


def _check_node(graph, profile, fq_name, default, findings, values: dict) -> None:
    """Checks of one node that declared managed parameters (values: name -> value on the node)."""

    def fail(check: str, message: str) -> None:
        findings[f"{profile}::{fq_name}::{check}"] = message

    # A missed announcement waits for the server's next full graph scan (10 s).
    if not _wait(lambda: _served(graph, fq_name) or any(r.startswith(fq_name + ":") for r in graph.refused),
                 SERVED_TIMEOUT_S, period=0.5):
        fail("not-served", f"the configuration server neither serves nor refuses it within {SERVED_TIMEOUT_S:.0f} s")
    refusals = [r for r in graph.refused if r.startswith(fq_name + ":")]
    if refusals:
        fail("refused", refusals[-1])
    for name, value in sorted(values.items()):
        if name not in default:
            fail(f"missing-default::{name}", f"declares {name}, which the tracked default does not hold")
        elif not _same(value, default[name]):
            fail(
                f"value::{name}",
                f"{name} is {value!r} on the node, the tracked default says {default[name]!r}",
            )


def _graph_nodes(graph: Graph) -> set[str]:
    return {_normalize(f"{ns}/{name}") for name, ns in graph.node.get_node_names_and_namespaces()}


def _activate(graph: Graph, fq_name: str) -> bool:
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState

    request = ChangeState.Request()
    request.transition.id = Transition.TRANSITION_ACTIVATE
    response = graph.call(ChangeState, f"{fq_name}/change_state", request, timeout=NODE_TIMEOUT_S)
    return response is not None and response.success


def _start_peers(system_spec, spec, profile, entity, env, work, graph, findings) -> list:
    """Start, configure and activate the peers the entity's configure waits for."""
    peers = []
    for peer_id in CONFIGURE_PEERS.get(entity.entity_id, ()):
        peer = spec.entity_map()[peer_id]
        process = _start_entity(system_spec, profile, peer, env, work, suffix=f"peer_of_{entity.entity_id}")
        peers.append(process)
        for fq_name in peer.parameter_nodes:
            ok = _wait(lambda: graph.has_node(fq_name), NODE_TIMEOUT_S) and \
                _lifecycle_configure(graph, fq_name) == "success" and _activate(graph, fq_name)
            if not ok:
                findings[f"{profile}::{entity.entity_id}::peer::{peer_id}"] = (
                    f"the configure peer {peer_id} did not come up:\n{process.tail()}"
                )
    return peers


def _run_profile(system_spec, profile: str, env: dict, work: Path, graph: Graph, default: dict, coverage: dict):
    findings: dict[str, str] = {}
    spec = system_spec.get_system_profile(profile)
    server_service = spec.service_map().get("configuration_server")
    if server_service is not None:
        # The always-on configuration server: a boot-level service with its command.
        server = Process(server_service.command(profile), env, work / f"{profile}_configuration_server.log", shell=True)
    else:
        server = _start_entity(system_spec, profile, spec.entity_map()["configuration_server"], env, work)
    try:
        assert _wait(lambda: graph.has_node(CONFIGURATION_SERVER), 30.0), (
            "configuration server did not start:\n" + server.tail()
        )
        # A lifecycle configuration server is configured and activated; an
        # always-on one only needs to come up.
        state = _lifecycle_configure(graph, CONFIGURATION_SERVER)
        if state is not None:
            assert state == "success", f"configuration server configure: {state}\n{server.tail()}"
            assert _activate(graph, CONFIGURATION_SERVER), server.tail()
        from iii_drone_interfaces.srv import GetDeclaredParameters

        assert _wait(
            lambda: graph.call(GetDeclaredParameters, DECLARED_SERVICE, GetDeclaredParameters.Request(), 2.0)
            is not None, 30.0,
        ), server.tail()

        entities = [e for e in spec.entities if e.parameter_nodes]
        for entity in sorted(entities, key=lambda e: e.entity_id):
            started = time.monotonic()
            peers = _start_peers(system_spec, spec, profile, entity, env, work, graph, findings)
            before = _graph_nodes(graph)
            process = _start_entity(system_spec, profile, entity, env, work)
            try:
                for fq_name in entity.parameter_nodes:
                    _run_node(graph, profile, entity, fq_name, process, default, findings, coverage)
                # Other nodes of the process that declare managed parameters
                # (the behavior tree node inside the mission executor).
                _wait(lambda: False, SETTLE_S)
                for extra in sorted(_graph_nodes(graph) - before - set(entity.parameter_nodes)):
                    if extra in NO_PX4_DECLARATION_ONLY:
                        continue
                    values = _managed_parameters(graph, extra)
                    if values:
                        _check_node(graph, profile, extra, default, findings, values)
                        coverage[(profile, extra)] = (
                            f"inside {entity.entity_id}, not in parameter_nodes: {len(values)} parameters checked"
                        )
                if not process.alive():
                    findings.setdefault(
                        f"{profile}::{entity.entity_id}::exited",
                        f"the process exited (code {process.popen.returncode}):\n{process.tail()}",
                    )
            finally:
                process.stop()
                for peer in peers:
                    peer.stop()
                coverage[(profile, entity.entity_id, "seconds")] = round(time.monotonic() - started, 1)
            for fq_name in entity.parameter_nodes:
                _wait(lambda: not graph.has_node(fq_name), 10.0)
    finally:
        server.stop()
        _wait(lambda: not graph.has_node(CONFIGURATION_SERVER), 10.0)
    return findings


def _run_node(graph, profile, entity, fq_name, process, default, findings, coverage):
    if not _wait(lambda: graph.has_node(fq_name) or not process.alive(), NODE_TIMEOUT_S):
        findings[f"{profile}::{fq_name}::not-started"] = f"the node did not appear:\n{process.tail()}"
        coverage[(profile, fq_name)] = "not started"
        return
    if fq_name in NO_PX4_DECLARATION_ONLY:
        # It declares in its constructor; a Configurator error ends the process.
        _wait(lambda: not process.alive(), DECLARATION_GRACE_S)
        if not process.alive():
            findings[f"{profile}::{fq_name}::exited"] = f"the process exited:\n{process.tail()}"
            coverage[(profile, fq_name)] = "exited"
        else:
            coverage[(profile, fq_name)] = (
                f"declaration phase only: alive {DECLARATION_GRACE_S:.0f} s after its constructor declared; "
                "values and serving need PX4"
            )
        return
    if not process.alive():
        findings[f"{profile}::{fq_name}::exited"] = f"the process exited:\n{process.tail()}"
        coverage[(profile, fq_name)] = "exited"
        return
    configure = _lifecycle_configure(graph, fq_name)
    if configure not in (None, "success") and fq_name not in HARDWARE_AT_CONFIGURE:
        findings[f"{profile}::{fq_name}::configure"] = f"configure: {configure}\n{process.tail()}"
    values = None
    deadline = time.monotonic() + 10.0
    while not values and time.monotonic() < deadline and process.alive():
        values = _managed_parameters(graph, fq_name)
        if not values:
            time.sleep(0.2)
    if values is None:
        findings[f"{profile}::{fq_name}::no-parameter-service"] = (
            f"its parameter services do not answer (configure: {configure}):\n{process.tail()}"
        )
        coverage[(profile, fq_name)] = "no parameter service"
        return
    if not values:
        findings[f"{profile}::{fq_name}::declares-nothing"] = (
            f"the system specification lists it, but it declares no managed parameter (configure: {configure})"
        )
    _check_node(graph, profile, fq_name, default, findings, values)
    peers = CONFIGURE_PEERS.get(entity.entity_id, ())
    kind = "plain node" if configure is None else f"configure {configure}"
    if peers:
        kind += f" (with {', '.join(peers)} active)"
    coverage[(profile, fq_name)] = f"{kind}; {len(values)} parameters checked"


###############################################################################
# Test
###############################################################################


def _tracked_default(family: str) -> dict:
    root = _ament_prefix("iii_drone_configuration") / "share" / "iii_drone_configuration" / "configuration_contract"
    document = yaml.safe_load((root / "tracked_defaults" / family / "default.yaml").read_text(encoding="utf-8"))
    return {k: v for k, v in ((document.get("/**") or {}).get("ros__parameters") or {}).items() if str(k).startswith("/")}


def _families() -> dict:
    import json

    root = _ament_prefix("iii_drone_configuration") / "share" / "iii_drone_configuration" / "configuration_contract"
    rows = json.loads((root / "profiles.json").read_text(encoding="utf-8"))["profiles"]
    return {row["runtime_profile"]: row["parameter_profile"] for row in rows}


@pytest.fixture(scope="module")
def dry_run(tmp_path_factory):
    _require_runtime()
    from iii_drone_supervision import system_spec

    work = tmp_path_factory.mktemp("dry_configure")
    families = _families()
    results: dict[str, dict] = {}
    coverage: dict = {}
    saved = dict(os.environ)
    with _test_domain() as domain:
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        graph = Graph(domain)
        try:
            for profile in PROFILES:
                root = work / profile
                env_updates = {
                    "ROS_DOMAIN_ID": str(domain),
                    "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
                    "CONFIG_BASE_DIR": str(root / "config"),
                    "III_OPERATIONS_ROOT": str(root / "operations"),
                    "III_TUNING_STATE_ROOT": str(root / "tuning"),
                    "III_SYSTEM_RUNTIME_DIR": str(root / "runtime"),
                    "ROS_LOG_DIR": str(root / "ros_log"),
                    "III_SYSTEM_PROFILE": profile,
                    "SIMULATION": "true" if profile in ("sim", "hil") else "false",
                }
                os.environ.update(env_updates)
                for name in ("III_DRONE_SCHEMA_FILE", "III_SYSTEM_PARAMETER_FILE", "WORKSPACE_DIR",
                             "III_CONFIGURATION_MANAGED_PARAMETER_NODES"):
                    os.environ.pop(name, None)
                env = dict(os.environ)
                # A wrapped process gets these from its entity's launch group.
                env["III_SYSTEM_PARAMETER_FILE"] = system_spec.resolve_ros_params_file(profile)
                results[profile] = _run_profile(
                    system_spec, profile, env, work, graph, _tracked_default(families[profile]), coverage,
                )
        finally:
            graph.shutdown()
            os.environ.clear()
            os.environ.update(saved)
    print("\nDry-configure coverage:")
    for key, value in sorted(coverage.items(), key=lambda kv: tuple(map(str, kv[0]))):
        print(f"  {' '.join(map(str, key))}: {value}")
    return results, coverage


@pytest.mark.parametrize("profile", PROFILES)
def test_dry_configure_profile(dry_run, profile):
    results, _ = dry_run
    findings = results[profile]
    new = {k: v for k, v in findings.items() if k not in KNOWN_FAILURES}
    assert not new, "Dry configure failed:\n" + "\n".join(f"  {k}\n      {v}" for k, v in sorted(new.items()))


def test_known_dry_configure_failures_still_occur(dry_run):
    results, _ = dry_run
    found = {key for findings in results.values() for key in findings}
    stale = sorted(set(KNOWN_FAILURES) - found)
    assert not stale, "These KNOWN_FAILURES no longer occur; remove them:\n  " + "\n  ".join(stale)


def test_every_managed_parameter_node_was_covered(dry_run):
    from iii_drone_supervision import system_spec

    _, coverage = dry_run
    for profile in PROFILES:
        for node in system_spec.get_system_profile(profile).managed_parameter_nodes():
            assert (profile, node) in coverage, f"{profile}: {node} was not launched"


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-s", "-q"]))
