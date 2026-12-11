"""Canonical III system specification and launch-description helpers."""

from __future__ import annotations

from contextlib import contextmanager

from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Iterable
import os
import shlex
import shutil

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, SetEnvironmentVariable
from launch_ros.actions import Node
from iii_drone_configuration.schema_utils import resolve_active_parameter_file, seed_runtime_configuration

# Absolute: Configuration's schema consistency test loads this file on its own.
from iii_drone_supervision.recovery import DEFAULT_RESTART_POLICY, RestartPolicy



LaunchFactory = Callable[..., Node]
ServiceCommandFactory = Callable[[str], str]

# When a supervised process (``SystemServiceSpec``) runs. ``boot``: a
# boot-level entity, always running while III is booted. The system manager
# starts it at ``iii system boot`` and stops it at ``iii system shutdown``;
# ``iii system start``, ``stop`` and ``restart`` leave it alone unless it is
# named in ``--select-nodes``; it is restarted with a bounded backoff when it
# exits (or, with ``health_restart_after_sec``, when its heartbeat stays
# away). The DDS agent, the arming authority, the configuration server and
# (opti_track) the OptiTrack pose relay are boot-level. A boot-level entity
# uses no III managed parameters (the Configurator): only managed nodes that
# the spec lists in ``parameter_nodes`` may (test_managed_parameters). The
# configuration server serves the Configurator; it does not use it. The
# others take their settings from the daemon's environment.
# ``start``: a stack service, run from ``iii system start`` to ``iii system
# stop``.
SERVICE_SCOPE_BOOT = "boot"
SERVICE_SCOPE_START = "start"
SERVICE_SCOPES = (SERVICE_SCOPE_BOOT, SERVICE_SCOPE_START)

# `opti_track` is the reduced "flight basics" profile for the OptiTrack lab,
# which has no cable: payload, perception and overview entities run only in
# the cable profiles. The payload may still be mounted; its drivers never start.
_CABLE_PROFILES = ("sim", "real", "hil")

# The configuration server's service id. It is always on while III is booted;
# every entity whose nodes use III managed parameters waits for it.
CONFIGURATION_SERVER = "configuration_server"

# Capabilities: what a mission may need beyond flight control. An entity with
# a capability is optional: when it fails to configure or activate, the start
# continues without it (and without the entities that depend on it), the
# system reports itself degraded with the entity and the reason, and only the
# missions that declare the capability are refused. Control entities (no
# capability) stay required: their failure fails the start as before.
CAPABILITY_PAYLOAD = "payload"
CAPABILITY_PERCEPTION = "perception"
CAPABILITY_OVERVIEW = "overview"
CAPABILITIES = (CAPABILITY_PAYLOAD, CAPABILITY_PERCEPTION, CAPABILITY_OVERVIEW)

# ROS's own log files are disabled: the daemon captures each node's output
# into the open flight's logs/<node>/output.log (docs/flight-data.md).
DISABLE_ROS_FILE_LOGGING = "--disable-external-lib-logs"


def line_buffered_prefix() -> str:
    """``stdbuf -oL -eL``: a C/C++ program's stdout into a pipe is block
    buffered, so its output reached the flight's log late or never (lost at
    SIGTERM). stdbuf line-buffers it and its children (the variables it sets
    are inherited); Python processes get ``PYTHONUNBUFFERED`` instead. Empty
    without stdbuf."""
    return "stdbuf -oL -eL" if shutil.which("stdbuf") else ""


def captured_output() -> dict[str, list[str]]:
    """Launch output config for daemon-launched processes: no launch log
    file and no screen; the daemon receives the output as process I/O events."""
    return {"stdout": [], "stderr": []}


@dataclass(frozen=True)
class ManagedNodeSpec:
    """Lifecycle metadata for a managed entity."""

    node_name: str
    node_namespace: str
    config_depend: dict[str, str] = field(default_factory=dict)
    active_depend: dict[str, str] = field(default_factory=dict)
    service_depend: dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class TopicReadinessSpec:
    """ROS topic heartbeat used to decide whether a daemon service is ready."""

    topic: str
    message_type: str
    timeout_sec: float = 5.0
    stable_for_sec: float = 0.0


@dataclass(frozen=True)
class StatusTopicSpec:
    """A service's own ``diagnostic_msgs/DiagnosticStatus``, whose message the
    status shows as the service's detail (and appends to its readiness reason
    while it is not ready)."""

    topic: str
    stale_after_sec: float = 3.0


@dataclass(frozen=True)
class Px4MessageFormatReadinessSpec:
    """PX4 message-format round trip used by px4_ros2 mode registration."""

    topic_name: str
    timeout_sec: float = 5.0


@dataclass(frozen=True)
class SystemServiceSpec:
    """Daemon-owned process service that is not a lifecycle node."""

    service_id: str
    command_factory: ServiceCommandFactory
    working_directory: str = "$HOME"
    readiness_topics: tuple[TopicReadinessSpec, ...] = ()
    px4_message_format_readiness: tuple[Px4MessageFormatReadinessSpec, ...] = ()
    status_topic: StatusTopicSpec | None = None
    autostart: bool = True
    restart_on_exit: bool = True
    restart_delay_sec: float = 2.0
    # Quick exits in a row double the restart delay up to this.
    restart_backoff_max_sec: float = 30.0
    # Automatic restarts in a row (none ran ``restart_stable_after_sec``)
    # before a stack service gives up (``failed``). A boot-level entity never
    # gives up: it keeps restarting at the longest delay and its health is
    # an error from then on.
    restart_max_attempts: int = 5
    restart_stable_after_sec: float = 60.0
    # Restart a running process whose readiness heartbeat stays away this
    # long (None: never; the agent is unready whenever PX4 is absent).
    health_restart_after_sec: float | None = None
    stop_timeout_sec: float = 5.0
    ready_timeout_sec: float = 5.0
    profiles: tuple[str, ...] = ("sim", "real", "opti_track", "hil")
    scope: str = SERVICE_SCOPE_START
    # Where its source is (workspace-relative paths), scanned by the tests for
    # III managed parameters; ``external`` for a third-party binary instead.
    sources: tuple[str, ...] = ()
    external: bool = False
    # Output lines (regular expressions on the raw bytes) left out of the
    # service's log: per-entity chatter of a third-party binary whose
    # verbosity cannot separate it from the lines that matter.
    output_omit: tuple[bytes, ...] = ()

    @property
    def boot_scoped(self) -> bool:
        return self.scope == SERVICE_SCOPE_BOOT

    def command(self, profile_name: str) -> str:
        return self.command_factory(profile_name)

    def resolved_working_directory(self) -> str:
        return os.path.expandvars(self.working_directory)


@dataclass(frozen=True)
class SystemEntitySpec:
    """Single launchable entity in the system graph."""

    entity_id: str
    launch_factory: LaunchFactory
    managed_node: ManagedNodeSpec | None = None
    service_depend: dict[str, str] = field(default_factory=dict)
    respawn: bool = True
    profiles: tuple[str, ...] = ("sim", "real", "opti_track", "hil")
    # The mission capability this entity provides; None for required entities.
    capability: str | None = None
    # The fully qualified names of the nodes this entity runs that use III
    # managed parameters (the Configurator). Only these are served by the
    # configuration server (``managed_parameter_nodes``).
    parameter_nodes: tuple[str, ...] = ()
    # How the system manager brings it back when it goes down on its own
    # (recovery.py): launch's respawn delay of its process and the lifecycle
    # recovery attempts back off by it.
    restart_policy: RestartPolicy = DEFAULT_RESTART_POLICY

    @property
    def optional(self) -> bool:
        return self.capability is not None


@dataclass(frozen=True)
class SystemProfileSpec:
    """Resolved system profile."""

    name: str
    entities: tuple[SystemEntitySpec, ...]
    services: tuple[SystemServiceSpec, ...] = ()
    monitor_period_ms: int = 1000
    request_state_timeout_ms: int = 30000
    max_threads: int = 10

    def managed_entities(self) -> tuple[SystemEntitySpec, ...]:
        return tuple(entity for entity in self.entities if entity.managed_node is not None)

    def capability_lifecycle_nodes(self) -> tuple[str, ...]:
        """``capability=/namespace/node`` for every optional lifecycle entity.

        The mission executor watches these nodes: a capability is active while
        every node that provides it is ACTIVE. A capability no entity of the
        profile provides (payload in HIL, simulated on the workstation) is not
        listed and the executor treats it as available.
        """
        entries = []
        for entity in self.managed_entities():
            managed = entity.managed_node
            assert managed is not None
            if entity.capability is None:
                continue
            namespace = managed.node_namespace.rstrip("/")
            entries.append(f"{entity.capability}={namespace}/{managed.node_name}")
        return tuple(sorted(entries))

    def capability_supervision_entities(self) -> tuple[str, ...]:
        """``capability=entity`` for the same entities: the subsystem_id under
        which /supervision/system_health reports each. The executor refuses a
        capability as soon as the health says one of them is down, before its
        lifecycle node stops answering ACTIVE."""
        return tuple(sorted(
            f"{entity.capability}={entity.entity_id}"
            for entity in self.managed_entities()
            if entity.capability is not None
        ))

    def entity_map(self) -> dict[str, SystemEntitySpec]:
        return {entity.entity_id: entity for entity in self.entities}

    def service_map(self) -> dict[str, SystemServiceSpec]:
        return {service.service_id: service for service in self.services}

    def managed_parameter_nodes(self) -> tuple[str, ...]:
        """The nodes the configuration server serves III managed parameters to:
        the ``parameter_nodes`` of the profile's managed entities."""
        return tuple(sorted({
            node
            for entity in self.entities
            if entity.managed_node is not None
            for node in entity.parameter_nodes
        }))

    def boot_services(self) -> tuple[SystemServiceSpec, ...]:
        return tuple(service for service in self.services if service.boot_scoped)

    def service_dependencies(self) -> dict[str, dict[str, str]]:
        dependencies = {}
        for entity in self.entities:
            service_depend = dict(entity.service_depend)
            if entity.managed_node is not None:
                service_depend.update(entity.managed_node.service_depend)
            if service_depend:
                dependencies[entity.entity_id] = service_depend
        return dependencies

    def build_supervision_config(self) -> dict:
        managed_nodes = {}
        for entity in self.managed_entities():
            managed = entity.managed_node
            assert managed is not None
            node_entry = {
                "node_name": managed.node_name,
                "node_namespace": managed.node_namespace,
            }
            if managed.config_depend:
                node_entry["config_depend"] = dict(managed.config_depend)
            if managed.active_depend:
                node_entry["active_depend"] = dict(managed.active_depend)
            if entity.capability is not None:
                node_entry["optional"] = True
                node_entry["capability"] = entity.capability
            managed_nodes[entity.entity_id] = node_entry
        return {
            "monitor_period_ms": self.monitor_period_ms,
            "request_state_timeout_ms": self.request_state_timeout_ms,
            "max_threads": self.max_threads,
            "managed_nodes": managed_nodes,
        }


def _workspace_root_from_env() -> Path | None:
    workspace_dir = os.environ.get("WORKSPACE_DIR")
    if workspace_dir:
        return Path(workspace_dir)
    inferred = Path(__file__).resolve().parents[3]
    if (inferred / "src").exists() and (inferred / "setup").exists():
        return inferred
    return None


def resolve_runtime_dir() -> Path:
    runtime_dir = os.environ.get("III_SYSTEM_RUNTIME_DIR")
    if runtime_dir:
        return Path(runtime_dir).expanduser()
    workspace_root = _workspace_root_from_env()
    if workspace_root is not None:
        return workspace_root / "runtime"
    return Path.home() / ".cache" / "iii_drone" / "runtime"


# Within one boot preparation (ros_params_file_memo) every node of a profile
# gets the same parameter file: the configuration is reconciled once, not
# once per node (about 0.8 s each, 7 s of a boot's preparation).
_PARAMS_FILE_MEMO: dict[str, str] | None = None


@contextmanager
def ros_params_file_memo():
    """Resolve each profile's parameter file at most once inside this block."""
    global _PARAMS_FILE_MEMO
    previous = _PARAMS_FILE_MEMO
    _PARAMS_FILE_MEMO = {}
    try:
        yield
    finally:
        _PARAMS_FILE_MEMO = previous


def resolve_ros_params_file(profile_name: str) -> str:
    memo = _PARAMS_FILE_MEMO
    if memo is not None and profile_name in memo:
        return memo[profile_name]
    seed_runtime_configuration(profile_name)
    path = str(resolve_active_parameter_file(profile_name))
    if memo is not None:
        memo[profile_name] = path
    return path


def resolve_node_management_config(filename: str) -> str:
    """The installed copy of a node-management file: the one authoritative path.

    ``share/iii_drone_supervision/node_management_config/`` is what every host
    runs from. On the Pi, ``iii deploy dev --build`` installs it (a copy); in a
    ``--symlink-install`` development build it links to the source file, so an
    edit in ``src/`` is live there too (a new file needs a build to be
    installed). The source tree and ``NODE_MANAGEMENT_CONFIG_DIR`` are no longer
    consulted: they made the workstation read ``src/`` while the Pi read
    ``install/``. The wrapper re-reads this file on every start of its process.
    """
    package_share = Path(get_package_share_directory("iii_drone_supervision"))
    return str(package_share / "node_management_config" / filename)


def _micro_ros_agent_binary() -> str:
    """Resolve the normal developer-installed Micro XRCE agent binary."""
    binary = os.environ.get("III_MICRO_ROS_AGENT_BINARY")
    if binary:
        return binary
    # The field image keeps the provisioned tool under /opt.  The fast
    # developer deployment instead synchronizes the workstation-built agent
    # into the editable workspace install, so it remains part of the same
    # atomic rsync and never needs a second image/provisioning step.
    for candidate in (
        Path("/opt/iii/tools/micro-xrce-agent/bin/MicroXRCEAgent"),
        Path("/home/iii/ws/install/bin/MicroXRCEAgent"),
    ):
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    return "MicroXRCEAgent"


# The Micro XRCE-DDS Agent logs every DDS entity PX4 creates at info: about 90
# lines (topic, publisher, subscriber, datawriter, datareader, participant,
# replier created) at each session start, which alone broke the log-rate
# budget of a short flight (W7 10.5: 82 and 60 lines a minute). Its -v 3
# (warning) would also drop the info lines that matter: the session's
# creation, establishment and loss (create_client, establish_session,
# delete_client, destroy_session). So the agent keeps -v 4 and the entity
# lines at info are left out of its log; its warnings and errors all stay.
MICRO_ROS_AGENT_ENTITY_LINES = (
    rb"\binfo\b.*\b(?:create|delete)_(?:participant|topic|publisher|subscriber|datawriter|datareader|requester|replier)\b"
)


def _micro_ros_agent_command(profile_name: str) -> str:
    override = os.environ.get("III_MICRO_ROS_AGENT_COMMAND")
    if override:
        return override
    # The HIL agent owns only PX4 SITL traffic (UDP 8890). The physical PX4
    # transport is deliberately not run in the HIL profile, so the mission
    # graph is never affected by a physical PX4 reconnect.
    port = os.environ.get("III_MICRO_ROS_AGENT_UDP_PORT", "8890" if profile_name == "hil" else "8888")
    # MicroXRCEAgent's -d option starts an XRCE discovery server; it is not a
    # ROS domain selector. DDS domain selection belongs to ROS_DOMAIN_ID on the
    # Pi and UXRCE_DDS_DOM_ID on PX4, so leave the agent in its normal direct
    # UDP mode.
    # -v 4 (info): the agent's session creation and loss, the PX4 link's
    # diagnostic; 5 and up log every message (logging audit E3). Its per-entity
    # info lines are left out of the log (MICRO_ROS_AGENT_ENTITY_LINES).
    prefix = line_buffered_prefix()
    return f"{prefix + ' ' if prefix else ''}{_micro_ros_agent_binary()} udp4 -p {port} -v 4"


def _arming_authority_command(profile_name: str) -> str:
    """III's arming authority (iii_drone_mission), run directly: no `ros2 run`
    Python wrapper stays resident beside it on the Pi."""
    del profile_name
    executable = Path(get_package_prefix("iii_drone_mission")) / "lib" / "iii_drone_mission" / "arming_authority"
    prefix = line_buffered_prefix()
    return f"{prefix + ' ' if prefix else ''}{shlex.quote(str(executable))} --ros-args {DISABLE_ROS_FILE_LOGGING}"


def _opti_track_pose_relay_command(profile_name: str) -> str:
    """The OptiTrack pose relay (iii_drone_core), run directly like the arming
    authority. A boot-level entity: its settings come from III_OPTI_TRACK_* in
    the daemon's environment (/etc/iii/opti_track.env on the aircraft) and its
    body alignment from its calibration file, never from III managed
    parameters, so it gets no parameter file."""
    del profile_name
    executable = Path(get_package_prefix("iii_drone_core")) / "lib" / "iii_drone_core" / "opti_track_pose_relay"
    return f"{shlex.quote(str(executable))} --ros-args {DISABLE_ROS_FILE_LOGGING}"


# SIM: the coarse simulation clock (iii_drone_simulation sim_assets.launch.py's
# clock_throttle: /clock at most 25 times per simulated second). A Python node
# on simulation time takes it instead of Gazebo's 250 Hz /clock, whose samples
# took most of a core per Python node (the charger/gripper driver: 96 %). C++
# nodes keep /clock: their reference streams stamp and judge in ROS time at up
# to 100 Hz.
COARSE_CLOCK_TOPIC = "/simulation/clock_coarse"


def _node_entity(
    entity_id: str,
    *,
    package: str,
    executable: str,
    namespace: str | None = None,
    name: str | None = None,
    arguments: Iterable[str] = (),
    ros_arguments: Iterable[str] = (),
    managed_node: ManagedNodeSpec | None = None,
    service_depend: dict[str, str] | None = None,
    profiles: tuple[str, ...] = ("sim", "real", "opti_track", "hil"),
    respawn: bool = True,
    sim_time: bool = True,
    capability: str | None = None,
    extra_parameters: Callable[[str], dict] | None = None,
    uses_managed_parameters: bool = False,
    hosted_parameter_nodes: tuple[str, ...] = (),
) -> SystemEntitySpec:
    def factory(profile_name: str, output: str | dict = "", environment: dict[str, str] | None = None) -> Node:
        extra = extra_parameters(profile_name) if extra_parameters is not None else {}
        on_sim_time = sim_time and profile_name == "sim"
        coarse_clock = on_sim_time and executable.endswith(".py")
        return Node(
            package=package,
            executable=executable,
            namespace=namespace,
            name=name,
            arguments=list(arguments),
            remappings=[("/clock", COARSE_CLOCK_TOPIC)] if coarse_clock else None,
            ros_arguments=[*ros_arguments, DISABLE_ROS_FILE_LOGGING],
            parameters=[
                resolve_ros_params_file(profile_name),
                # SIM only: in HIL the onboard nodes run on wall time as on
                # the real drone (Gazebo's real-time factor is 1.0), instead
                # of each taking the 250 Hz /clock (4-5 % of a Pi core apiece).
                {"use_sim_time": on_sim_time},
                *([extra] if extra else []),
            ],
            output=output or captured_output(),
            respawn=respawn,
            # The system manager sets the delay of each further respawn
            # to the entity's recovery backoff (recovery.RestartPolicy).
            respawn_delay=DEFAULT_RESTART_POLICY.initial_delay_sec,
            prefix=line_buffered_prefix() or None,
            # Added to this process' own environment (a copy): the daemon's
            # os.environ never carries one entity's variables.
            additional_env=dict(environment) if environment else None,
        )

    parameter_nodes = (_fq_name(namespace, name or executable),) if uses_managed_parameters else ()
    # Nodes the process creates beside its own that use the Configurator too.
    parameter_nodes += tuple(hosted_parameter_nodes)
    return SystemEntitySpec(
        entity_id=entity_id,
        launch_factory=factory,
        managed_node=managed_node,
        service_depend=_with_configuration_server(service_depend, parameter_nodes),
        respawn=respawn,
        profiles=profiles,
        capability=capability,
        parameter_nodes=parameter_nodes,
    )


def _with_configuration_server(
    service_depend: dict[str, str] | None, parameter_nodes: tuple[str, ...]
) -> dict[str, str]:
    """An entity whose nodes use III managed parameters starts only once the
    configuration server is ready: its nodes find the server when they
    configure, and a start waits for it as for the DDS agent."""
    dependencies = dict(service_depend or {})
    if parameter_nodes:
        dependencies[CONFIGURATION_SERVER] = "ready"
    return dependencies


def _fq_name(namespace: str | None, name: str) -> str:
    return f"{(namespace or '').rstrip('/')}/{name}" if namespace and namespace != "/" else f"/{name}"


def _managed_wrapper_entity(
    entity_id: str,
    *,
    config_file: str,
    managed_node: ManagedNodeSpec,
    profiles: tuple[str, ...],
    respawn: bool = True,
    capability: str | None = None,
    parameter_nodes: tuple[str, ...] = (),
) -> SystemEntitySpec:
    def factory(profile_name: str, output: str | dict = "", environment: dict[str, str] | None = None) -> Node:
        del profile_name
        return Node(
            package="iii_drone_supervision",
            executable="managed_node_wrapper",
            arguments=[resolve_node_management_config(config_file)],
            ros_arguments=[DISABLE_ROS_FILE_LOGGING],
            parameters=[],
            output=output or captured_output(),
            respawn=respawn,
            # The system manager sets the delay of each further respawn
            # to the entity's recovery backoff (recovery.RestartPolicy).
            respawn_delay=DEFAULT_RESTART_POLICY.initial_delay_sec,
            prefix=line_buffered_prefix() or None,
            # Added to this process' own environment (a copy): the daemon's
            # os.environ never carries one entity's variables.
            additional_env=dict(environment) if environment else None,
        )

    return SystemEntitySpec(
        entity_id=entity_id,
        launch_factory=factory,
        managed_node=managed_node,
        service_depend=_with_configuration_server({}, tuple(parameter_nodes)),
        respawn=respawn,
        profiles=profiles,
        capability=capability,
        parameter_nodes=tuple(parameter_nodes),
    )


def _mission_executor_parameters(profile_name: str) -> dict:
    """The executor's capability watch list, from the profile's entities."""
    profile = get_system_profile(profile_name)
    nodes = profile.capability_lifecycle_nodes()
    # An empty list has no ROS parameter type; without the parameter the
    # executor watches nothing and refuses no mission for capabilities.
    if not nodes:
        return {}
    return {
        "capability_lifecycle_nodes": list(nodes),
        "capability_supervision_entities": list(profile.capability_supervision_entities()),
    }


def configuration_server_environment(profile_name: str) -> dict[str, str]:
    """What the configuration server is given: its profile, and the nodes it
    may serve (the managed parameter nodes, comma separated)."""
    return {
        "III_SYSTEM_PROFILE": profile_name,
        "III_CONFIGURATION_MANAGED_PARAMETER_NODES": ",".join(
            get_system_profile(profile_name).managed_parameter_nodes()
        ),
    }


def _configuration_server_command(profile_name: str) -> str:
    """The configuration server (iii_drone_configuration), run directly.

    A service inherits the daemon's environment, not an entity's launch
    environment, so the profile and the managed parameter nodes are set here.
    It reads the profile's living set itself (no --params-file) and runs on
    wall time: its only timers are the reconcile pass and the heartbeat.
    """
    executable = (
        Path(get_package_prefix("iii_drone_configuration"))
        / "lib"
        / "iii_drone_configuration"
        / "configuration_server_node.py"
    )
    environment = " ".join(
        f"{name}={shlex.quote(value)}"
        for name, value in configuration_server_environment(profile_name).items()
    )
    return f"exec env {environment} {shlex.quote(str(executable))} --ros-args {DISABLE_ROS_FILE_LOGGING}"


def _custom_operation_entity(*, profiles: tuple[str, ...]) -> SystemEntitySpec:
    return _managed_wrapper_entity(
        "custom_operation",
        config_file="custom_operation.yaml",
        managed_node=ManagedNodeSpec(
            node_name="custom_operation_manager",
            node_namespace="/managed_nodes",
            active_depend={
                "mission_executor": "active",
            },
            service_depend={"micro_ros_agent": "ready"},
        ),
        profiles=profiles,
        # custom_operation_node runs as /custom_operation (custom_operation.yaml).
        parameter_nodes=("/custom_operation",),
    )


# The charger/gripper driver and its simulated board live in the public
# repository src/magnetic-charger-gripper-ros2 (docs/charger-gripper-safety.md).
# The driver runs in real and in SIM, where it talks protocol 2.1 to the
# simulated board (the charger_gripper_board service) over its pseudo-terminal
# (the sim set's /payload/charger_gripper/serial_port). III adds its bench
# interlock: Core's awareness (on the cable?) and the mission status (a cable
# mode active?) refuse a bench OPEN.
CHARGER_GRIPPER_BENCH_INTERLOCK = "iii_drone_core.payload.bench_interlock:IIIBenchInterlock"
SIM_CHARGER_GRIPPER_BOARD = "charger_gripper_board"
SIM_CHARGER_GRIPPER_BOARD_LINK = "/tmp/magnetic_charger_gripper_sim/board"


def _sim_charger_gripper_board_command(profile_name: str) -> str:
    """The simulated charger/gripper board (magnetic_charger_gripper_sim), run
    directly: protocol 2.1 on a pseudo-terminal at SIM_CHARGER_GRIPPER_BOARD_LINK."""
    del profile_name
    executable = (Path(get_package_prefix("magnetic_charger_gripper_sim")) / "lib" / "magnetic_charger_gripper_sim"
                  / "sim_charger_gripper_board")
    prefix = line_buffered_prefix()
    return (f"{prefix + ' ' if prefix else ''}{shlex.quote(str(executable))} --ros-args "
            f"-p serial_link:={SIM_CHARGER_GRIPPER_BOARD_LINK} -p use_sim_time:=true {DISABLE_ROS_FILE_LOGGING}")


_COMMON_ENTITIES: tuple[SystemEntitySpec, ...] = (
    _node_entity(
        "charger_gripper",
        package="magnetic_charger_gripper",
        executable="charger_gripper_node.py",
        # Plain ROS parameters under /payload/charger_gripper/, served by the
        # configuration server by name like any managed parameter node's.
        uses_managed_parameters=True,
        extra_parameters=lambda _profile: {"bench_interlock": CHARGER_GRIPPER_BENCH_INTERLOCK},
        namespace="/payload/charger_gripper",
        name="charger_gripper",
        managed_node=ManagedNodeSpec(
            node_name="charger_gripper",
            node_namespace="/payload/charger_gripper",
        ),
        profiles=("real",),
        capability=CAPABILITY_PAYLOAD,
    ),
    _node_entity(
        "hough_transformer",
        package="iii_drone_core",
        executable="hough_transformer",
        uses_managed_parameters=True,
        namespace="/perception/hough_transformer",
        name="hough_transformer",
        managed_node=ManagedNodeSpec(
            node_name="hough_transformer",
            node_namespace="/perception/hough_transformer",
            active_depend={"tf": "active"},
        ),
        profiles=_CABLE_PROFILES,
        capability=CAPABILITY_PERCEPTION,
    ),
    _node_entity(
        "pl_dir_computer",
        package="iii_drone_core",
        executable="pl_dir_computer",
        uses_managed_parameters=True,
        namespace="/perception/pl_dir_computer",
        name="pl_dir_computer",
        managed_node=ManagedNodeSpec(
            node_name="pl_dir_computer",
            node_namespace="/perception/pl_dir_computer",
            active_depend={"hough_transformer": "active", "tf": "active"},
        ),
        profiles=_CABLE_PROFILES,
        capability=CAPABILITY_PERCEPTION,
    ),
    _node_entity(
        "pl_mapper",
        package="iii_drone_core",
        executable="pl_mapper",
        uses_managed_parameters=True,
        namespace="/perception/pl_mapper",
        name="pl_mapper",
        managed_node=ManagedNodeSpec(
            node_name="pl_mapper",
            node_namespace="/perception/pl_mapper",
            config_depend={"pl_dir_computer": "config"},
            active_depend={"pl_dir_computer": "active", "tf": "active"},
        ),
        profiles=_CABLE_PROFILES,
        capability=CAPABILITY_PERCEPTION,
    ),
    _node_entity(
        "trajectory_generator",
        package="iii_drone_core",
        executable="trajectory_generator",
        uses_managed_parameters=True,
        namespace="/control/trajectory_generator",
        name="trajectory_generator",
        managed_node=ManagedNodeSpec(
            node_name="trajectory_generator",
            node_namespace="/control/trajectory_generator",
        ),
    ),
    _node_entity(
        "maneuver_controller",
        package="iii_drone_core",
        executable="maneuver_controller",
        uses_managed_parameters=True,
        namespace="/control/maneuver_controller",
        name="maneuver_controller",
        managed_node=ManagedNodeSpec(
            node_name="maneuver_controller",
            node_namespace="/control/maneuver_controller",
            config_depend={
                "trajectory_generator": "active",
            },
            # Control only: the cable maneuvers read pl_mapper's powerline
            # topic when they run, and refuse without it.
            active_depend={
                "trajectory_generator": "active",
                "tf": "active",
            },
        ),
    ),
    _node_entity(
        "powerline_overview_provider",
        package="iii_drone_mission",
        executable="powerline_overview_provider",
        namespace="/mission/powerline_overview_provider",
        name="powerline_overview_provider",
        managed_node=ManagedNodeSpec(
            node_name="powerline_overview_provider",
            node_namespace="/mission/powerline_overview_provider",
            active_depend={"pl_mapper": "active", "tf": "active"},
        ),
        profiles=_CABLE_PROFILES,
        capability=CAPABILITY_OVERVIEW,
    ),
    _node_entity(
        "pylon_overview_provider",
        package="iii_drone_mission",
        executable="pylon_overview_provider",
        namespace="/mission/pylon_overview_provider",
        name="pylon_overview_provider",
        managed_node=ManagedNodeSpec(
            node_name="pylon_overview_provider",
            node_namespace="/mission/pylon_overview_provider",
        ),
        profiles=_CABLE_PROFILES,
        capability=CAPABILITY_OVERVIEW,
    ),
    _node_entity(
        "mission_executor",
        package="iii_drone_mission",
        executable="mission_executor",
        namespace="/mission/mission_executor",
        name="mission_executor",
        managed_node=ManagedNodeSpec(
            node_name="mission_executor",
            node_namespace="/mission/mission_executor",
            # Control only, so missions, custom operations and III Mission
            # come up without payload, perception or overviews. Each mission
            # declares the capabilities it needs; the executor refuses one
            # whose capabilities are not active (capability_lifecycle_nodes).
            config_depend={
                "maneuver_controller": "active",
            },
            service_depend={"micro_ros_agent": "ready"},
        ),
        extra_parameters=_mission_executor_parameters,
        uses_managed_parameters=True,
        # The behavior tree node (TreeProvider) the executor creates in its
        # process has its own Configurator: served like the executor.
        hosted_parameter_nodes=("/mission/behavior_tree/behavior_tree",),
    ),
)


_COMMON_SERVICES: tuple[SystemServiceSpec, ...] = (
    SystemServiceSpec(
        # III's configuration server (docs/configuration-system.md): always on
        # while III is booted, so parameters can be read and written for the
        # booted profile also while the stack is stopped (a value no running
        # node declares is persisted and taken by its node when it starts). A
        # plain ROS node, not a lifecycle node. Every entity whose nodes use
        # III managed parameters waits for its readiness.
        service_id=CONFIGURATION_SERVER,
        command_factory=_configuration_server_command,
        # Published once a second once the living set is loaded, the
        # journal is open and every service is up.
        readiness_topics=(
            TopicReadinessSpec(
                topic="/configuration/configuration_server/heartbeat",
                message_type="std_msgs/msg/Header",
                timeout_sec=3.0,
            ),
        ),
        ready_timeout_sec=60.0,
        # Its heartbeat timer has its own callback group: silence is a hang.
        health_restart_after_sec=15.0,
        # On SIGTERM it finishes the write in progress (up to 15 s) first.
        stop_timeout_sec=20.0,
        scope=SERVICE_SCOPE_BOOT,
        # It serves the Configurator; it never uses it (test_managed_parameters).
        sources=(
            "src/III-Drone-Configuration/iii_drone_configuration/configuration_server_node.py",
            "src/III-Drone-Configuration/iii_drone_configuration/tuning.py",
            "src/III-Drone-Configuration/iii_drone_configuration/schema_utils.py",
            "src/III-Drone-Configuration/iii_drone_configuration/parameter_handler.py",
            "src/III-Drone-Configuration/iii_drone_configuration/installed_contracts.py",
        ),
    ),
    SystemServiceSpec(
        service_id="micro_ros_agent",
        command_factory=_micro_ros_agent_command,
        # vehicle_status (a few Hz) proves the PX4 bridge forwards. The
        # ~100 Hz vehicle_odometry heartbeat was deserialized in Python for
        # the daemon's whole lifetime and kept a core ~30 % busy on the Pi.
        readiness_topics=(
            TopicReadinessSpec(
                topic="/fmu/out/vehicle_status_v1",
                message_type="px4_msgs/msg/VehicleStatus",
                timeout_sec=5.0,
                stable_for_sec=2.0,
            ),
        ),
        # Mission/custom-operation activation performs the authoritative PX4
        # message-format and registration checks.  Do not create a competing
        # readiness writer here: Micro XRCE-DDS can stop forwarding subsequent
        # request writers after the probe succeeds, which prevents the real
        # mode registration gate from completing.
        px4_message_format_readiness=(),
        ready_timeout_sec=120.0,
        # Up from boot: the arming authority's PX4 registration and PX4 log
        # downloads need it without a started stack.
        scope=SERVICE_SCOPE_BOOT,
        # Micro XRCE-DDS Agent: a third-party binary, no III parameters.
        external=True,
        output_omit=(MICRO_ROS_AGENT_ENTITY_LINES,),
    ),
    SystemServiceSpec(
        # III's one arming authority (docs/runtime-launch-and-node-graph.md):
        # one PX4 external arming check that denies arming while any hold is
        # active. A boot service, so stopping or starting the stack and
        # restarting the mission executor never drop its PX4 registration.
        # Ready while its status (about 1 Hz) arrives; PX4's registration is
        # in that status, not in the readiness.
        service_id="arming_authority",
        command_factory=_arming_authority_command,
        readiness_topics=(
            TopicReadinessSpec(
                topic="/arming_authority/status",
                message_type="iii_drone_interfaces/msg/ArmingAuthorityStatus",
                timeout_sec=3.0,
            ),
        ),
        ready_timeout_sec=15.0,
        # It publishes its status every second, PX4 or not: silence is a hang.
        health_restart_after_sec=10.0,
        scope=SERVICE_SCOPE_BOOT,
        # Its settings come from III_ARMING_AUTHORITY_* in the environment,
        # never from III managed parameters.
        sources=(
            "src/III-Drone-Mission/src/arming",
            "src/III-Drone-Mission/include/iii_drone_mission/arming",
        ),
    ),
    SystemServiceSpec(
        # The OptiTrack pose relay (docs/opti-track-lab-readiness.md): PX4's
        # only position source in the lab. A boot service, so stopping or
        # starting the stack never interrupts motion capture to PX4.
        service_id="opti_track_pose_relay",
        command_factory=_opti_track_pose_relay_command,
        # Ready while the relay's 2 Hz heartbeat arrives; the relay publishes it
        # only while it forwards fresh poses to PX4, which needs a valid
        # calibration (Header has no `timestamp`, so readiness is
        # arrival-based). Watching the visual odometry itself (50 Hz by
        # default) would cost the daemon Python deserialization for its whole
        # lifetime. The relay needs nothing from the agent to publish, and the
        # agent picks the odometry topic up whenever it (re)starts, so the two
        # need no start order. `iii system start` waits up to
        # ready_timeout_sec for it before the mission nodes.
        readiness_topics=(
            TopicReadinessSpec(
                topic="/opti_track/pose_relay/fresh",
                message_type="std_msgs/msg/Header",
                timeout_sec=2.0,
                stable_for_sec=2.0,
            ),
        ),
        # Its health (2 Hz) says what it does: "forwarding: ...", or
        # "not calibrated: <reason>; pose stream: ...".
        status_topic=StatusTopicSpec(topic="/opti_track/pose_relay/health"),
        ready_timeout_sec=120.0,
        # No health restart: the heartbeat is away whenever it does not
        # forward (no motion capture, no calibration), which is no hang.
        profiles=("opti_track",),
        scope=SERVICE_SCOPE_BOOT,
        sources=(
            "src/III-Drone-Core/src/utils/opti_track_pose_relay_node",
            "src/III-Drone-Core/include/iii_drone_core/utils/opti_track_pose_relay_node",
            "src/III-Drone-Core/src/utils/opti_track_pose_relay.cpp",
            "src/III-Drone-Core/src/utils/opti_track_calibration_file.cpp",
            "src/III-Drone-Core/src/utils/opti_track_body_alignment.cpp",
            "src/III-Drone-Core/include/iii_drone_core/utils/opti_track_pose_relay.hpp",
            "src/III-Drone-Core/include/iii_drone_core/utils/opti_track_calibration_file.hpp",
            "src/III-Drone-Core/include/iii_drone_core/utils/opti_track_body_alignment.hpp",
        ),
    ),
    SystemServiceSpec(
        # The simulated charger/gripper board (magnetic_charger_gripper_sim):
        # protocol 2.1 on a pseudo-terminal for the driver, the Gazebo latch and
        # PX4's simulated battery charge. A boot service, like a powered board:
        # stopping or restarting the stack (the driver) leaves it, its frame
        # counter and its parameters alone. Ready while its 1 Hz state arrives.
        service_id=SIM_CHARGER_GRIPPER_BOARD,
        command_factory=_sim_charger_gripper_board_command,
        readiness_topics=(
            TopicReadinessSpec(
                topic="/payload/charger_gripper/sim_board/state",
                message_type="std_msgs/msg/String",
                timeout_sec=3.0,
            ),
        ),
        ready_timeout_sec=30.0,
        health_restart_after_sec=10.0,
        profiles=("sim",),
        scope=SERVICE_SCOPE_BOOT,
        # Its settings are its own plain ROS parameters, never III managed ones.
        sources=("src/magnetic-charger-gripper-ros2/magnetic_charger_gripper_sim",),
    ),
)


_PROFILE_ENTITIES: dict[str, tuple[SystemEntitySpec, ...]] = {
    "sim": (
        _managed_wrapper_entity(
            "tf",
            config_file="tf_sim_launch.yaml",
            managed_node=ManagedNodeSpec(
                node_name="tf_sim_launch_manager",
                node_namespace="/managed_nodes",
            ),
            profiles=("sim",),
            # The launch's drone_frame_broadcaster (iii_drone_core).
            parameter_nodes=("/drone_frame_broadcaster/drone_frame_broadcaster",),
        ),
        _managed_wrapper_entity(
            "sim_assets",
            config_file="sim_assets_launch.yaml",
            managed_node=ManagedNodeSpec(
                node_name="sim_assets_launch_manager",
                node_namespace="/managed_nodes",
            ),
            profiles=("sim",),
            # The simulated cable world the sim perception sees.
            capability=CAPABILITY_PERCEPTION,
        ),
        _node_entity(
            "charger_gripper",
            package="magnetic_charger_gripper",
            executable="charger_gripper_node.py",
            uses_managed_parameters=True,
            extra_parameters=lambda _profile: {"bench_interlock": CHARGER_GRIPPER_BENCH_INTERLOCK},
            namespace="/payload/charger_gripper",
            name="charger_gripper",
            managed_node=ManagedNodeSpec(
                node_name="charger_gripper",
                node_namespace="/payload/charger_gripper",
            ),
            # The simulated board's link exists once its service is ready.
            service_depend={SIM_CHARGER_GRIPPER_BOARD: "ready"},
            profiles=("sim",),
            capability=CAPABILITY_PAYLOAD,
        ),
        _custom_operation_entity(profiles=("sim",)),
    ),
    "real": (
        _managed_wrapper_entity(
            "tf",
            config_file="tf_real_launch.yaml",
            managed_node=ManagedNodeSpec(
                node_name="tf_real_launch_manager",
                node_namespace="/managed_nodes",
            ),
            profiles=("real",),
            parameter_nodes=("/drone_frame_broadcaster/drone_frame_broadcaster",),
        ),
        _managed_wrapper_entity(
            "cable_camera",
            config_file="cable_camera.yaml",
            managed_node=ManagedNodeSpec(
                node_name="cable_camera_manager",
                node_namespace="/managed_nodes",
            ),
            profiles=("real",),
            capability=CAPABILITY_PERCEPTION,
        ),
        _node_entity(
            "mmwave",
            package="iwr6843aop_pub",
            executable="pcl_pub",
            namespace="/sensor/mmwave",
            name="mmwave",
            managed_node=ManagedNodeSpec(
                node_name="mmwave",
                node_namespace="/sensor/mmwave",
            ),
            profiles=("real",),
            capability=CAPABILITY_PERCEPTION,
        ),
        _custom_operation_entity(profiles=("real",)),
    ),
    "opti_track": (
        # Reduced "flight basics" graph: control, mission and runtime only.
        # The Pi owns world->drone from PX4 odometry, which PX4 fuses from
        # the opti_track_pose_relay boot entity's motion-capture pose.
        _managed_wrapper_entity(
            "tf",
            config_file="tf_real_launch.yaml",
            managed_node=ManagedNodeSpec(
                node_name="tf_real_launch_manager",
                node_namespace="/managed_nodes",
            ),
            profiles=("opti_track",),
            parameter_nodes=("/drone_frame_broadcaster/drone_frame_broadcaster",),
        ),
        _custom_operation_entity(profiles=("opti_track",)),
    ),
    "hil": (
        # HIL sensors and payload statics are workstation-owned DDS peers.
        # The Pi owns the dynamic world->drone transform sourced from PX4
        # odometry; the workstation's Gazebo ground-truth copy is disabled.
        _managed_wrapper_entity(
            "tf",
            config_file="tf_real_launch.yaml",
            managed_node=ManagedNodeSpec(
                node_name="tf_real_launch_manager",
                node_namespace="/managed_nodes",
            ),
            profiles=("hil",),
            parameter_nodes=("/drone_frame_broadcaster/drone_frame_broadcaster",),
        ),
        _custom_operation_entity(profiles=("hil",)),
    ),
}


def _validate_profile(profile: SystemProfileSpec) -> None:
    managed_ids = {entity.entity_id for entity in profile.managed_entities()}
    entity_map = profile.entity_map()
    for entity in profile.managed_entities():
        managed = entity.managed_node
        assert managed is not None
        if entity.capability is not None and entity.capability not in CAPABILITIES:
            raise ValueError(f"Entity '{entity.entity_id}' has unknown capability '{entity.capability}'.")
        for dependency_id in (*managed.config_depend, *managed.active_depend):
            if dependency_id not in managed_ids:
                raise ValueError(
                    f"Entity '{entity.entity_id}' depends on lifecycle node "
                    f"'{dependency_id}', which profile '{profile.name}' does not run."
                )
            # A required entity on an optional one would let a missing
            # peripheral fail the start again.
            if not entity.optional and entity_map[dependency_id].optional:
                raise ValueError(
                    f"Required entity '{entity.entity_id}' depends on optional entity "
                    f"'{dependency_id}' ({entity_map[dependency_id].capability}) in profile '{profile.name}'."
                )

    service_ids = set(profile.service_map())
    for service in profile.services:
        if service.scope not in SERVICE_SCOPES:
            raise ValueError(f"Service '{service.service_id}' has unknown scope '{service.scope}'.")
    for node_id, dependencies in profile.service_dependencies().items():
        for service_id, required_state in dependencies.items():
            if service_id not in service_ids:
                raise ValueError(f"Entity '{node_id}' depends on unknown service '{service_id}'.")
            if required_state not in {"running", "ready"}:
                raise ValueError(
                    f"Entity '{node_id}' depends on service '{service_id}' "
                    f"with unsupported state '{required_state}'."
                )


def get_system_profile(profile_name: str) -> SystemProfileSpec:
    normalized = profile_name.strip().lower()
    if normalized not in {"sim", "real", "opti_track", "hil"}:
        raise ValueError(f"Unknown system profile: {profile_name}")

    entities = list(_COMMON_ENTITIES)
    if normalized == "sim":
        entities.extend(_PROFILE_ENTITIES["sim"])
        entity_overrides = {
            "hough_transformer": {"active_depend": {"sim_assets": "active", "tf": "active"}},
            "pl_dir_computer": {"active_depend": {"hough_transformer": "active", "tf": "active", "sim_assets": "active"}},
            "pl_mapper": {"active_depend": {"pl_dir_computer": "active", "tf": "active", "sim_assets": "active"}},
        }
    elif normalized == "real":
        entities.extend(_PROFILE_ENTITIES["real"])
        entity_overrides = {
            "hough_transformer": {"active_depend": {"cable_camera": "active", "tf": "active"}},
            "pl_dir_computer": {"active_depend": {"hough_transformer": "active", "tf": "active"}},
            "pl_mapper": {"active_depend": {"pl_dir_computer": "active", "tf": "active", "mmwave": "active"}},
        }
    elif normalized == "opti_track":
        entities.extend(_PROFILE_ENTITIES["opti_track"])
        # The executor starts only once PX4 is fed motion-capture poses.
        # custom_operation activates through the executor, so it shares the
        # gate; otherwise starting it would pull the executor in ungated, and
        # a relay restart would leave it active on a stopped executor.
        pose_gate = {"micro_ros_agent": "ready", "opti_track_pose_relay": "ready"}
        entity_overrides = {
            # No perception, payload or overview entities run here.
            "mission_executor": {
                "service_depend": pose_gate,
            },
            "custom_operation": {"service_depend": pose_gate},
        }
    else:
        entities.extend(_PROFILE_ENTITIES["hil"])
        entity_overrides = {
            # HIL sensor publishers are workstation-owned; aircraft TF is
            # managed on the Pi from PX4 odometry like other aircraft profiles.
            "hough_transformer": {"active_depend": {"tf": "active"}},
            "pl_dir_computer": {"active_depend": {"hough_transformer": "active", "tf": "active"}},
            "pl_mapper": {"active_depend": {"pl_dir_computer": "active", "tf": "active"}},
        }

    entities = [
        entity for entity in entities
        if normalized in entity.profiles
    ]

    adjusted_entities = []
    for entity in entities:
        if entity.entity_id in entity_overrides and entity.managed_node is not None:
            override = entity_overrides[entity.entity_id]
            managed = entity.managed_node
            adjusted_entities.append(
                SystemEntitySpec(
                    entity_id=entity.entity_id,
                    launch_factory=entity.launch_factory,
                    respawn=entity.respawn,
                    profiles=entity.profiles,
                    capability=entity.capability,
                    managed_node=ManagedNodeSpec(
                        node_name=managed.node_name,
                        node_namespace=managed.node_namespace,
                        config_depend=dict(override.get("config_depend", managed.config_depend)),
                        active_depend=dict(override.get("active_depend", managed.active_depend)),
                        service_depend=dict(override.get("service_depend", managed.service_depend)),
                    ),
                    service_depend=dict(entity.service_depend),
                    parameter_nodes=entity.parameter_nodes,
                    restart_policy=entity.restart_policy,
                )
            )
        else:
            adjusted_entities.append(entity)

    services = tuple(
        service for service in _COMMON_SERVICES
        if normalized in service.profiles
    )

    profile = SystemProfileSpec(
        name=normalized,
        entities=tuple(adjusted_entities),
        services=services,
    )
    _validate_profile(profile)
    return profile


def build_system_launch_description(profile_name: str) -> LaunchDescription:
    """The whole graph as one launch description, for a direct ``ros2 launch``.

    Only the system daemon captures node output into flight data; a direct
    launch shows it on the screen.
    """
    profile = get_system_profile(profile_name)
    return LaunchDescription(
        [build_entity_launch_group(profile.name, entity, output="screen") for entity in profile.entities]
    )


def build_entity_launch_group(
    profile_name: str, entity: SystemEntitySpec, *, output: str | dict = ""
) -> GroupAction:
    action = entity.launch_factory(profile_name, output=output) if output else entity.launch_factory(profile_name)
    active_parameter_file = resolve_ros_params_file(profile_name)
    environment_actions = [
        SetEnvironmentVariable("III_SYSTEM_PROFILE", profile_name),
        SetEnvironmentVariable("III_SYSTEM_PARAMETER_FILE", active_parameter_file),
    ]
    if profile_name == "sim":
        environment_actions.append(
            SetEnvironmentVariable("GZ_IP", os.environ.get("III_SYSTEM_GZ_IP", "127.0.0.1"))
        )
    return GroupAction([*environment_actions, action])
