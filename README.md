# III-Drone-Supervision

`iii_drone_supervision` is the workspace bringup and runtime-management package for the III system.
It owns the canonical system-management path:

- the authoritative launch-time system graph
- the daemon-managed service graph
- the lifecycle dependency graph used for managed start/stop/restart operations
- the background system-manager daemon used by `iii system ...`
- the derived tmux session/view model used for operator visibility

## Documentation Map

- [Architecture](docs/architecture.md)
- [Operator Flows](docs/operator-flows.md)

## Package Role

This package is responsible for five related concerns:

1. `Launch topology`
   The canonical process/node set for each runtime profile is declared in [`iii_drone_supervision/system_spec.py`](iii_drone_supervision/system_spec.py).

2. `Daemon-managed services`
   Non-lifecycle services are declared in the system specification and owned directly by the daemon: the boot-level `configuration_server`, `micro_ros_agent` and `arming_authority` (always on while III is booted) and, in `opti_track`, the boot-level `opti_track_pose_relay`.

3. `Lifecycle orchestration`
   Dependency-aware configure/activate/deactivate/cleanup behavior is handled by the supervision logic in [`iii_drone_supervision/supervisor.py`](iii_drone_supervision/supervisor.py).

4. `Runtime management`
   [`iii_drone_supervision/system_manager.py`](iii_drone_supervision/system_manager.py) owns `LaunchService`, process-state tracking, lifecycle operations, and status aggregation.

5. `Daemon + operator interface`
   [`iii_drone_supervision/system_daemon.py`](iii_drone_supervision/system_daemon.py) exposes the system manager over a Unix socket. The III CLI consumes that API and materializes a tmux session from [`iii_drone_supervision/tmux_spec.py`](iii_drone_supervision/tmux_spec.py).

## Runtime Model

Operational flow:

1. Source a workspace profile from `setup/`, typically `setup/setup_dev.bash`.
2. Start the runtime through the CLI:
   - `iii system boot`
3. The CLI ensures the background system daemon is running.
4. The daemon loads the requested profile, instantiates the canonical launch graph through the ROS 2 launch API, creates the supervision model for managed nodes, and prepares daemon-managed services.
5. The CLI derives a tmux session from the tmux view specification and opens panes that show status/log streams rather than per-node startup commands.
6. Use:
   - `iii system start`
   - `iii system service start <service_id>`
   - `iii system service stop <service_id>`
   - `iii system service restart <service_id>`
   - `iii system stop`
   - `iii system restart`
   - `iii system status`
   - `iii system logs <entity_id>`

Direct launch without the daemon is supported through:

```bash
ros2 launch iii_drone_supervision system.launch.py profile:=sim
```

That path launches the canonical process graph, but it does not provide the daemon’s socket API, unified status view, or tmux integration.

## Module Map

### Canonical System Description

- `system_spec.py`
  Defines `SystemEntitySpec`, `SystemServiceSpec`, `ManagedNodeSpec`, and `SystemProfileSpec`. This is the source of truth for:
  - which entities exist
  - which daemon-managed services exist
  - which profiles include them
  - launch factories
  - service commands and readiness checks
  - lifecycle metadata and dependency edges
  - per-entity and per-service log directories

- `launch/system.launch.py`
  Direct ROS 2 launch entrypoint for the canonical system graph.

### Runtime Management

- `system_manager.py`
  Long-lived runtime controller that:
  - owns a `LaunchService`
  - builds the active launch description from the chosen profile
  - owns daemon-managed services such as `micro_ros_agent`
  - tracks process start/exit state
  - instantiates `Supervisor`
  - exposes boot/start/stop/restart/shutdown/status operations

- `service_manager.py`
  Process-control and readiness-monitoring support for daemon-owned services. Services are regular processes with restart, log, status, and readiness support; they are not ROS lifecycle nodes.

- `system_daemon.py`
  Background daemon that exposes the system manager over a Unix socket with a small JSON request/response protocol.

### Lifecycle Supervision

- `supervisor.py`
  Core lifecycle/dependency engine used by the system manager.

- `managed_node_client.py`
  Client abstraction for interacting with lifecycle-managed nodes.

### Managed External Process Support

- `managed_node_wrapper.py`
  Wraps arbitrary processes or nested launch fragments behind lifecycle semantics.

- `managed_process.py`
  Low-level process execution and monitoring support.

- `process_management_configuration.py`
  Loads and validates per-process management configuration.

- `node_management_config/*.yaml`
  Command/monitor definitions for wrapped processes such as TF bringup and simulation sensors.
  The wrapper reads the installed copy (`share/iii_drone_supervision/node_management_config/`)
  and re-reads it before every start of the managed process, so a warm or cold restart of
  the entity uses the current file (see the workspace `docs/supervision-and-process-management.md`).

### Operator View Definition

- `tmux_spec.py`
  Defines the tmux view model. This is intentionally separate from the runtime graph so operator layout can evolve without becoming part of the launch/lifecycle schema.

## Configuration Model

There are two relevant configuration layers in this package.

### 1. Canonical system specification

`system_spec.py` is the main source of runtime truth. For each entity it can define:

- stable `entity_id`
- launch factory
- optional lifecycle-managed node identity
- respawn policy
- profile membership

For each daemon-managed service it can define:

- stable `service_id`
- command factory
- working directory
- restart policy
- readiness topic checks
- profile membership

Profiles currently supported:

- `sim`
- `real`
- `hil`
- `opti_track`: the reduced "flight basics" graph for the OptiTrack lab, which
  has no cable. It runs TF, trajectory generator, maneuver controller, mission
  executor, and custom operations, plus the boot-level `configuration_server`,
  `micro_ros_agent`, `arming_authority` and `opti_track_pose_relay`.
  Payload, perception, sensor, and corridor overview entities never start,
  whether or not the payload is mounted.

Profile-specific differences are encoded as conditional entities and dependency overrides (lifecycle and service dependencies) inside the canonical system specification instead of separate top-level launch descriptions.

**Optional capability entities.** Payload (`charger_gripper`), perception (`cable_camera`, `mmwave`, `sim_assets`, `hough_transformer`, `pl_dir_computer`, `pl_mapper`) and overview (`powerline_overview_provider`, `pylon_overview_provider`) entities carry a `capability` and are optional; control entities are required, and a required entity may not depend on an optional one. The mission executor depends only on `maneuver_controller` (which depends on `trajectory_generator` and `tf`), so missions, custom operations and III Mission come up without any peripheral. When an optional entity fails to configure or activate, or never offers its lifecycle services, the supervisor skips it and the optional entities that depend on it, records each with its capability and reason (`Supervisor.degraded_nodes()`), and the start succeeds. `iii system status`, the start result (`degraded_entities`), the runtime snapshot (`managed_nodes` label `degraded`) and `/supervision/system_health` (`SYSTEM_STATE_DEGRADED`, still `system_active`) report them; the next `iii system start` retries them. The executor receives the profile's optional lifecycle nodes as `capability_lifecycle_nodes` and refuses only the missions that need a capability that is down.

**Lifecycle states that change on their own.** A node can leave ACTIVE without the supervisor asking (a wrapper whose process exits or whose monitor topic goes quiet deactivates itself). `ManagedNodeClient` subscribes to each node's `transition_event` and updates its cached state at once; because transition events are not latched, the daemon's supervisor also sends every node one non-blocking get_state every `STATE_REFRESH_PERIOD_S` (8 s; at most one request per node in flight, dropped after 5 s, paused during lifecycle operations). `SystemManager.lifecycle_drift()` reports each entity wanted active whose node is not ACTIVE outside an operation: `iii system status` shows its real state and, for an optional entity, a degraded entry with the state's source and age; the runtime snapshot labels it `degraded` (optional) or `inactive` (required); the open flight gets `node_not_active` / `node_active`. Entities the last start left degraded keep that reason.

**Automatic recovery** (`recovery.py`; docs/supervision-and-process-management.md section 10). An entity wanted active that goes down on its own is brought back by the daemon. Three signals feed `RecoveryTracker`, the most specific reason winning: the wrapper's process health (`ManagedProcess.health()` gives `(ok, reason)`: `exited with rc N`, `killed by SIGx`, `topic X silent 3.4 s (limit 2 s), pid alive`, a failing `check_field`; the wrapper logs it as an ERROR and publishes a transient-local `diagnostic_msgs/DiagnosticStatus` on `/supervision/process_health` before it deactivates), the process's exit (launch respawns it; the respawn delay follows the backoff), and lifecycle drift. Attempts follow the entity's `RestartPolicy` (2 s doubling to 30 s, 5 in a row, a recovery that holds 60 s ends the episode); the daemon runs each due attempt when idle as a `recover` lifecycle operation (`Automatic recovery (<entity>, attempt n of 5)`, source `auto-recovery`, no arming hold): wait for the process and the lifecycle services, `Supervisor.start(select_nodes=[entity], keep_dependents_active=True)`, verify ACTIVE and alive. After 5 the entity is `failed` (health `ERROR`) until `iii system restart --select-nodes <entity>`. While one is down the health (republished every second while booted) is never ready and lists the recovery reasons first; `status` and `runtime_status` carry `recovery`; the flight gets `recovery_scheduled`, `recovery_attempt`, `node_recovered`, `recovery_failed`; the daemon's journal a WARN (ERROR for `recovery_failed`) line each. Operator starts, stops, restarts and shutdowns reset it. Daemon services restart with the same backoff; a stack service gives up after `restart_max_attempts` (5) restarts in a row, a boot-level entity never does but its health is an error from then on.

### 2. Process-wrapper configuration

The package also carries:

- `node_management_config/*.yaml`

These files define wrapped external processes and nested launch fragments used by the canonical system specification.

## Process, Lifecycle, And Tmux Boundaries

Responsibility split:

- `system_spec.py`
  Owns runtime topology, daemon-managed service metadata, and lifecycle metadata.

- `tmux_spec.py`
  Owns operator presentation only.

- `system_manager.py`
  Owns process runtime, daemon-managed services, lifecycle orchestration and status.

- `flight_data/`
  Owns flight data ([`docs/flight-data.md`](../../docs/flight-data.md)): flights and their cuts, the per-flight rosbag, node logs, the journal copy, the PX4 link, clock and log downloads, retention ([`flight_data/controller.py`](iii_drone_supervision/flight_data/controller.py) wires it into the daemon).

- `tools/III-Drone-CLI`
  Owns the terminal UI surface and tmux session creation.

This separation is intentional:

- tmux should not be responsible for launching individual nodes
- launch should remain the authoritative runtime graph
- daemon-managed services should be controlled by the daemon, not by tmux or simulation helper scripts
- lifecycle transitions should remain under supervision logic
- the CLI should talk to the daemon rather than directly to ROS services for basic system-management flows

## Logs And Visibility

Node output is flight data ([`docs/flight-data.md`](../../docs/flight-data.md)). From III boot to shutdown a flight is always open, and the daemon writes each entity's and service's captured output (with `RUN START`/`RUN END` separators) into it, switching to the next flight at each cut:

```text
<workspace>/flight-data/<profile>/<UTC date>/<flight id>/
  flight.yaml, timeline.jsonl, rosbag/, px4/
  logs/<entity>/output.log      every III node's and service's output (bounded)
  logs/ros2_bag/output.log      the flight's ros2 bag record
  logs/journal/runtime_api.log, logs/journal/system_daemon.log
```

ROS's own log files are disabled (`--disable-external-lib-logs` on every launched node, the wrapped `ros2 run` commands and the daemon itself) and launched processes neither write the launch log file nor the screen: the captured output holds the same lines. Without an open flight (before boot, after shutdown) output goes to `<runtime dir>/logs/<entity>/output.log`. `III_FLIGHT_DATA_ROOT` moves the tree for isolated harnesses.

The daemon's `log_dir` returns `<open flight>/logs/<entity>`; `status`, `runtime_status` and `boot` report the open flight as `log_session_id` (its id) and `log_session_dir` (its `logs/` folder), null without a flight. `{"command": "flight_data_status"}` (answered at once) and `flight_data` in the `status` reply carry the open flight, recording, PX4 link, PX4 logs and storage. `{"command": "flight_data_px4_download", "flights": [...]}` (answered at once; `iii flight-data pull`) downloads those flights' PX4 logs still on PX4, refused (`PX4_LOG_DOWNLOAD_REFUSED`) unless the aircraft is disarmed and landed and III's PX4 arming check in the mission executor confirms it refuses arming meanwhile (`flight_data/arming_lock.py`). `{"command": "px4_reboot", "force": false, "check": false}` (answered at once; `iii px4 reboot`) reboots the flight controller through the PX4 link (`flight_data/px4_reboot.py`), refused (`PX4_REBOOT_REFUSED`, with each refusal's code, reason and resolution) unless PX4 reports disarmed and landed (`force` overrides only a state PX4 has not reported), no mission or custom operation is active, no PX4 log downloads, no lifecycle command is queued or running and III's flight stack is stopped; `px4_reboot_status` (and `px4_reboot` in the flight data status) follows it, and `boot`, `start` and `restart` are refused while it runs (`PX4_REBOOT_IN_PROGRESS`).

On `real` and `opti_track` the daemon refuses the whole-stack `stop` and `restart`, every `shutdown` and stopping or restarting `micro_ros_agent` or `arming_authority` while PX4 reports the aircraft armed or in the air (`LIFECYCLE_REFUSED_IN_FLIGHT`; `force` overrides only a state PX4 has not reported), and stopping `arming_authority` while another owner holds arming (`ARMING_AUTHORITY_IN_USE`); `{"command": "lifecycle_check", "operation": ...}` answers that rule at once, also for `daemon_stop` and `daemon_restart` (`lifecycle_gate.py`; docs/supervision-and-process-management.md 7.1). Boot, start and selected-node commands are never refused. Every lifecycle command holds arming while it runs (`system_daemon/lifecycle/<n>`, ending at the command's timeout).

While a PX4 log downloads, `boot`, `start`, `restart`, `shutdown` and `kill_session` are refused with `{"ok": false, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS", "error": "<file, progress, time left>", "px4_log": {...}}` (they would stop the arming check that holds the aircraft on the ground); `kill_session` exists only for this check (the CLI asks before it kills the tmux session).

**After a flight** III keeps running: a cut only lists PX4's logs into the flight that ended (`on_px4`). A cold full `restart` keeps the open flight; `shutdown` closes it; the daemon's stop closes it as `daemon_stop` and its next start opens a `daemon_start` flight.

The CLI uses daemon-reported log directories for:

- `iii system logs <entity_id>`
- tmux panes that follow per-entity logs

Each pane observes daemon-owned runtime logs instead of spawning a node directly.

## Development Notes

- Keep new process topology in `system_spec.py`, not in tmux definitions or handwritten shell launch scripts.
- Keep tmux presentation changes in `tmux_spec.py`.
- If you add a new managed entity, update:
  - system profile definitions
  - lifecycle dependencies if applicable
  - tmux presentation if it should appear in the default operator layout
  - tests for profile resolution and daemon routing
- If you add a daemon-managed service, update:
  - service definitions in `system_spec.py`
  - service dependencies for lifecycle nodes that require it
  - tmux presentation if operators should watch it by default
  - daemon/CLI tests for service routing
- Prefer direct tests of the system specification and daemon API over large integration-only assertions.

## Tests

Package-level tests cover runtime-management behavior, including:

- supervision graph logic
- canonical profile resolution
- launch-group generation
- tmux-spec consistency
- daemon command routing

Typical package-only command:

```bash
python3 -m pytest src/III-Drone-Supervision/test -q
```

## License

MIT, see [LICENSE](LICENSE).
