"""Daemon-owned III system manager built on ROS 2 launch and lifecycle APIs."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from threading import Lock, Thread
import time
import os
import signal
import traceback
import uuid

from launch import LaunchDescription, LaunchService
from launch.actions import GroupAction, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart
from launch.actions import RegisterEventHandler
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from lifecycle_msgs.msg import State

from .service_manager import ServiceProcess
from .supervisor import Supervisor
from .system_spec import DISABLE_ROS_FILE_LOGGING, get_system_profile, resolve_ros_params_file
from .tmux_spec import get_tmux_session_spec

try:
    from iii_drone_interfaces.msg import SubsystemHealthStatus, SystemHealthStatus
except Exception:  # pragma: no cover - allows host-side unit tests before interfaces are built
    SubsystemHealthStatus = None
    SystemHealthStatus = None


SYSTEM_HEALTH_TOPIC = "/supervision/system_health"


def system_health_qos() -> QoSProfile:
    """Retain the current system state for runtime clients that start later."""
    qos = QoSProfile(depth=1)
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return qos


@dataclass
class EntityRuntimeState:
    entity_id: str
    alive: bool = False
    start_count: int = 0
    exit_count: int = 0
    generation: int = 0
    pid: int | None = None
    desired_active: bool = False
    recovery_in_progress: bool = False


# The boot identity the daemon gives every service it starts (see _build_services).
BOOT_ID_ENV = "III_SYSTEM_BOOT_ID"


class SystemManager:
    """Owns launch runtime, lifecycle orchestration, and CLI-facing status."""

    def __init__(self):
        self._lock = Lock()
        self._booted = False
        self._profile_name: str | None = None

        self._launch_service: LaunchService | None = None
        self._launch_task: asyncio.Task | None = None
        self._node: Node | None = None
        self._executor: MultiThreadedExecutor | None = None
        self._executor_thread: Thread | None = None
        self._supervisor: Supervisor | None = None

        self._entity_states: dict[str, EntityRuntimeState] = {}
        self._launch_generation = 0
        self._service_runtimes: dict[str, ServiceProcess] = {}
        # The flight data module (flight_data.controller): the open flight's
        # node logs and timeline. None runs without flight data.
        self._flight_data = None

        self._ensure_ros_runtime()

    def _ensure_ros_runtime(self) -> None:
        if not rclpy.ok():
            # The daemon's own ROS log file is disabled like the nodes'.
            rclpy.init(args=["--ros-args", DISABLE_ROS_FILE_LOGGING])

        if getattr(self, "_node", None) is None:
            self._node = Node("system_manager", namespace="/supervision")
            self._health_publisher = None
            self._setup_health_publisher()

        if getattr(self, "_executor_thread", None) is not None and self._executor_thread.is_alive():
            return

        if getattr(self, "_executor", None) is not None:
            try:
                self._executor.shutdown(timeout_sec=0.1)
            except Exception:
                pass

        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._node)

        def spin_executor() -> None:
            while rclpy.ok() and self._executor is not None:
                try:
                    self._executor.spin()
                    return
                except Exception as exc:
                    print(
                        f"[system_manager] ROS executor spin failed: {type(exc).__name__}: {exc}",
                        flush=True,
                    )
                    traceback.print_exc()
                    time.sleep(0.2)

        self._executor_thread = Thread(target=spin_executor, daemon=True)
        self._executor_thread.start()

    def _setup_health_publisher(self) -> None:
        if SystemHealthStatus is None or self._node is None:
            return
        self._health_publisher = self._node.create_publisher(
            SystemHealthStatus,
            SYSTEM_HEALTH_TOPIC,
            system_health_qos(),
        )

    def publish_health_status(self) -> None:
        publisher = getattr(self, "_health_publisher", None)
        if publisher is None:
            return
        try:
            publisher.publish(self.health_status_message())
        except Exception as exc:  # pragma: no cover - defensive runtime path
            print(f"[system_manager] failed to publish health status: {exc}", flush=True)

    def _return_with_health(self, result: dict) -> dict:
        self.publish_health_status()
        return result

    @property
    def booted(self) -> bool:
        return self._booted

    def _build_launch_description(self, profile_name: str, generation: int) -> LaunchDescription:
        profile = get_system_profile(profile_name)
        entities = []
        self._entity_states = {}
        active_parameter_file = resolve_ros_params_file(profile_name)

        for entity in profile.entities:
            self._entity_states[entity.entity_id] = EntityRuntimeState(entity_id=entity.entity_id)

            target_action = entity.launch_factory(profile_name)
            action = GroupAction(
                [
                    SetEnvironmentVariable("III_SYSTEM_PROFILE", profile_name),
                    SetEnvironmentVariable("III_SYSTEM_PARAMETER_FILE", active_parameter_file),
                    # Each line reaches the flight's log at once (a pipe is
                    # block buffered); C/C++ output: stdbuf (system_spec).
                    SetEnvironmentVariable("PYTHONUNBUFFERED", "1"),
                    target_action,
                ]
            )
            entities.append(action)
            entities.append(
                RegisterEventHandler(
                    OnProcessStart(
                        target_action=target_action,
                        on_start=self._make_process_started_callback(entity.entity_id, generation),
                    )
                )
            )
            entities.append(
                RegisterEventHandler(
                    OnProcessIO(
                        target_action=target_action,
                        on_stdout=self._make_process_io_callback(entity.entity_id, generation, "stdout"),
                        on_stderr=self._make_process_io_callback(entity.entity_id, generation, "stderr"),
                    )
                )
            )
            entities.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=target_action,
                        on_exit=self._make_process_exited_callback(entity.entity_id, generation),
                    )
                )
            )

        return LaunchDescription(entities)

    def _build_services(self, profile_name: str) -> None:
        profile = get_system_profile(profile_name)
        # One identity per boot, the same for every start of a service in it
        # (III_SYSTEM_BOOT_ID): the configuration server tells its first start
        # in a new boot, where every node process reads the active set anew,
        # from an automatic restart within the boot.
        self._boot_id = uuid.uuid4().hex
        for service in profile.services:
            service_id = service.service_id
            self._service_runtimes[service_id] = ServiceProcess(
                service,
                profile_name,
                self._node,
                lambda text, service_id=service_id: self._write_entity_log(service_id, text),
                environment={BOOT_ID_ENV: self._boot_id},
                on_event=self._service_event,
            )

    def _service_event(self, name: str, fields: dict) -> None:
        """A service's exit or automatic restart: the open flight's timeline."""
        self._flight_event(name, **fields)
        self.publish_health_status()

    def _boot_service_ids(self) -> set[str]:
        """The boot-level entities: processes that run whenever III is booted."""
        return {
            service_id
            for service_id, service in getattr(self, "_service_runtimes", {}).items()
            if getattr(getattr(service, "spec", None), "boot_scoped", False)
        }

    def _split_selection(self, select_nodes: list[str]) -> tuple[list[str], list[str]]:
        """(boot-level entities named, the rest): boot-level entities are acted
        on only when named."""
        boot = self._boot_service_ids()
        named = [node for node in select_nodes if node in boot]
        return named, [node for node in select_nodes if node not in boot]

    def _start_boot_services(self, *, reason: str) -> dict:
        """Start the boot-level entities that do not run (never waits for readiness)."""
        results = {}
        for service_id in sorted(self._boot_service_ids()):
            service = self._service_runtimes[service_id]
            result = service.start()
            results[service_id] = result
            if result.get("success") and not result.get("already_running"):
                self._flight_event("node_started", node=service_id, reason=reason)
            elif not result.get("success"):
                print(f"[system_manager] boot entity {service_id} did not start: {result.get('error')}", flush=True)
        return results

    def _act_on_boot_services(self, service_ids: list[str], action: str, *, reason: str) -> dict:
        """Start, stop or restart boot-level entities named in --select-nodes."""
        results = {}
        for service_id in service_ids:
            service = self._service_runtimes[service_id]
            result = getattr(service, action)()
            results[service_id] = result
            if action in ("stop", "restart") and result.get("success") and not result.get("already_stopped"):
                self._flight_event("node_stopped", node=service_id, reason=reason)
            if action in ("start", "restart") and result.get("success") and not result.get("already_running"):
                self._flight_event("node_started", node=service_id, reason=reason)
        return results

    # -- flight data -------------------------------------------------------------

    def set_flight_data(self, flight_data) -> None:
        """The flight data module: node logs and timeline events."""
        self._flight_data = flight_data

    def _flight_call(self, method: str, *args, **kwargs):
        """Call the flight data module; its failures never reach the system."""
        flight_data = getattr(self, "_flight_data", None)
        if flight_data is None:
            return None
        try:
            return getattr(flight_data, method)(*args, **kwargs)
        except Exception as exc:  # pragma: no cover - defensive runtime path
            print(f"[system_manager] flight data {method} failed: {exc}", flush=True)
            return None

    def _write_entity_log(self, entity_id: str, text: str | bytes) -> None:
        """An entity's output: the open flight's logs/<entity>/output.log."""
        self._flight_call("write_log", entity_id, text)

    def _flight_event(self, name: str, **fields) -> None:
        self._flight_call("event", name, **fields)

    def _log_location(self) -> dict:
        """The open flight whose logs/ holds the entities' output."""
        flight = self._flight_call("open_flight")
        if not flight:
            return {"log_session_id": None, "log_session_dir": None}
        flight_id, logs_dir = flight
        return {"log_session_id": flight_id, "log_session_dir": logs_dir}

    def process_roots(self) -> dict[str, int]:
        """``{entity or service id: pid}`` of every live process III runs.

        The flight data module names them in each flight (``processes_running``,
        a header in each process's log) and samples their resources.
        """
        roots: dict[str, int] = {}
        with self._lock:
            for entity_id, state in getattr(self, "_entity_states", {}).items():
                if state.alive and state.pid:
                    roots[entity_id] = int(state.pid)
            services = dict(getattr(self, "_service_runtimes", {}))
        for service_id, service in services.items():
            try:
                pid = service.running_pid
            except Exception:
                pid = None
            if pid:
                roots[service_id] = int(pid)
        return roots

    def running_entities(self) -> set[str]:
        """Managed nodes wanted active with a live process, and live services."""
        running = set()
        with self._lock:
            if not self._booted:
                return running
            for entity_id, state in self._entity_states.items():
                if state.alive and state.desired_active:
                    running.add(entity_id)
            services = dict(self._service_runtimes)
        boot = self._boot_service_ids()
        for service_id, service in services.items():
            if service_id in boot:
                # Boot-level: they run while III is booted, not with the stack.
                continue
            try:
                if service.alive:
                    running.add(service_id)
            except Exception:
                running.add(service_id)
        return running

    @staticmethod
    def _run_separator(kind: str, *, entity_id: str, generation: int, pid: int, returncode: int | None = None) -> str:
        timestamp = time.strftime("%Y-%m-%d %H:%M:%S %z", time.localtime())
        line = "=" * 88
        fields = f"entity={entity_id} generation={generation} pid={pid}"
        if returncode is not None:
            fields += f" returncode={returncode}"
        return f"\n{line}\n[system_manager] RUN {kind}: {fields} time={timestamp}\n{line}\n"

    def _make_process_started_callback(self, entity_id: str, generation: int):
        def callback(event, context):
            del context
            header = self._run_separator("START", entity_id=entity_id, generation=generation, pid=event.pid)
            recover_after_respawn = False
            with self._lock:
                state = self._entity_states[entity_id]
                respawned = state.start_count > 0
                recover_after_respawn = respawned and state.desired_active
                state.generation = generation
                state.pid = event.pid
                state.alive = True
                state.start_count += 1
                state.recovery_in_progress = recover_after_respawn
            self._write_entity_log(entity_id, header)
            if respawned:
                self._flight_event("node_started", node=entity_id, reason="process respawned", pid=event.pid)
            else:
                # Its process runs from now on (activated later, at the start):
                # the flight expects its log (docs/flight-data.md).
                self._flight_event("process_started", node=entity_id, pid=event.pid)
            # A new process starts unconfigured, whatever its predecessor was.
            self._invalidate_lifecycle_state(entity_id)
            if recover_after_respawn:
                Thread(
                    target=self._recover_respawned_entity,
                    args=(entity_id, generation, event.pid),
                    daemon=True,
                ).start()
            self.publish_health_status()
            return None

        return callback

    def _invalidate_lifecycle_state(self, entity_id: str) -> None:
        supervisor = getattr(self, "_supervisor", None)
        invalidate = getattr(supervisor, "invalidate_node_state", None)
        if invalidate is not None:
            invalidate(entity_id)

    def _recover_respawned_entity(self, entity_id: str, generation: int, pid: int) -> None:
        """Restore an unexpectedly respawned lifecycle node to its desired Active state."""
        deadline = time.monotonic() + 45.0
        result_message = ""

        try:
            while time.monotonic() < deadline:
                with self._lock:
                    state = self._entity_states.get(entity_id)
                    still_current = bool(
                        state
                        and state.alive
                        and state.generation == generation
                        and state.pid == pid
                        and state.desired_active
                    )
                if not still_current:
                    result_message = "automatic lifecycle recovery cancelled because the respawned process is no longer desired"
                    return

                ready, _ = self._wait_for_lifecycle_nodes([entity_id], timeout_sec=2.0)
                if ready:
                    assert self._supervisor is not None
                    # Its dependents kept running while it was down; bringing
                    # them down for its bringup (as at boot) left them down:
                    # a crashed perception node took mission_executor and
                    # maneuver_controller with it (HIL 2026-10-05).
                    success, managed = self._supervisor.start(
                        activate=True,
                        select_nodes=[entity_id],
                        ignore_dependencies=False,
                        keep_dependents_active=True,
                    )
                    result_message = (
                        f"automatic lifecycle recovery {'succeeded' if success else 'failed'} "
                        f"for respawned entity {entity_id}: {managed}"
                    )
                    return

                time.sleep(0.5)

            result_message = f"automatic lifecycle recovery timed out for respawned entity {entity_id}"
        except Exception as exc:  # pragma: no cover - defensive runtime path
            result_message = (
                f"automatic lifecycle recovery raised {type(exc).__name__} "
                f"for respawned entity {entity_id}: {exc}"
            )
        finally:
            with self._lock:
                state = self._entity_states.get(entity_id)
                if state is not None and state.generation == generation and state.pid == pid:
                    state.recovery_in_progress = False
            if result_message:
                line = f"[system_manager] {result_message}"
                self._write_entity_log(entity_id, line + "\n")
                print(line, flush=True)
            self.publish_health_status()

    def _set_desired_active(self, entity_ids: list[str], desired_active: bool) -> None:
        states = getattr(self, "_entity_states", {})
        lock = getattr(self, "_lock", None)

        def update_states() -> None:
            for entity_id in entity_ids:
                state = states.get(entity_id)
                if state is not None:
                    state.desired_active = desired_active

        if lock is None:
            update_states()
        else:
            with lock:
                update_states()

    def _make_process_io_callback(self, entity_id: str, generation: int, stream_name: str):
        del generation, stream_name

        def callback(event):
            self._write_entity_log(entity_id, event.text)
            return None

        return callback

    def _make_process_exited_callback(self, entity_id: str, generation: int):
        def callback(event, context):
            del context
            footer = self._run_separator(
                "END",
                entity_id=entity_id,
                generation=generation,
                pid=event.pid,
                returncode=event.returncode,
            )
            self._write_entity_log(entity_id, footer)
            with self._lock:
                state = self._entity_states[entity_id]
                if state.generation != generation or state.pid != event.pid:
                    return None
                state.alive = False
                state.pid = None
                state.exit_count += 1
                booted = getattr(self, "_booted", False)
            self._invalidate_lifecycle_state(entity_id)
            if booted:
                self._flight_event(
                    "node_stopped", node=entity_id, reason=f"process exited (return code {event.returncode})"
                )
            self.publish_health_status()
            return None

        return callback

    def boot(self, profile_name: str, *, reason: str | None = None) -> dict:
        """Launch the profile's entities; flight data opens a flight (III boot).

        ``reason`` is kept for callers; flights record their own start reason.
        """
        del reason
        self._ensure_ros_runtime()
        with self._lock:
            if self._booted:
                if self._profile_name != profile_name:
                    raise RuntimeError(
                        f"System is already booted with profile {self._profile_name}; "
                        f"shut it down before booting profile {profile_name}."
                    )
                return {
                    "booted": True,
                    "profile": self._profile_name,
                    "tmux": self.tmux_session_spec(),
                    **self._log_location(),
                }

            profile = get_system_profile(profile_name)
            previous_profile = self._profile_name
            self._profile_name = profile.name
            self._launch_generation += 1
            generation = self._launch_generation
            # The flight opens before anything is launched, so every node's
            # output lands in it.
            self._flight_call("on_boot", profile.name)
            # Everything that can fail comes before the launch runs, so a
            # failed boot leaves nothing behind and can be tried again (the
            # daemon's auto-boot retries).
            supervisor = None
            try:
                launch_service = LaunchService()
                launch_description = self._build_launch_description(profile.name, generation)
                self._build_services(profile.name)
                supervisor = Supervisor(
                    profile.build_supervision_config(),
                    monitor_node_states=False,
                    node=self._node,
                )
                launch_service.include_launch_description(launch_description)
                loop = asyncio.get_running_loop()
            except BaseException:
                self._discard_partial_boot(supervisor, previous_profile)
                raise
            self._launch_service = launch_service
            self._launch_task = loop.create_task(launch_service.run_async())
            self._supervisor = supervisor
            self._supervisor.state_change_callback = self._on_lifecycle_state_observed
            self._supervisor.state_sweep_callback = self._report_lifecycle_drift
            self._reported_drift = set()
            self._booted = True

        # Boot-level entities (the DDS agent, the arming authority) run from
        # now until the shutdown; start, stop and restart leave them alone.
        boot_services = self._start_boot_services(reason="system boot")

        time.sleep(1.0)

        return self._return_with_health({
            "booted": True,
            "profile": self._profile_name,
            "tmux": self.tmux_session_spec(),
            "boot_entities": boot_services,
            **self._log_location(),
        })

    def _discard_partial_boot(self, supervisor, previous_profile: str | None) -> None:
        """Undo what a failed boot built before its launch ran (lock held)."""
        for service in getattr(self, "_service_runtimes", {}).values():
            try:
                service.destroy()
            except Exception as exc:  # pragma: no cover - defensive cleanup
                print(f"[system_manager] discarding a service of the failed boot failed: {exc}", flush=True)
        self._service_runtimes = {}
        if supervisor is not None:
            try:
                supervisor.destroy()
            except Exception as exc:  # pragma: no cover - defensive cleanup
                print(f"[system_manager] discarding the supervisor of the failed boot failed: {exc}", flush=True)
        self._profile_name = previous_profile

    def _require_booted(self) -> None:
        if not self._booted or self._supervisor is None:
            raise RuntimeError("System is not booted.")

    def _service_statuses(self) -> dict[str, dict]:
        statuses = {}
        for service_id, service in getattr(self, "_service_runtimes", {}).items():
            snapshot = service.snapshot()
            statuses[service_id] = {
                "alive": snapshot.alive,
                "ready": snapshot.ready,
                "starts": snapshot.start_count,
                "exits": snapshot.exit_count,
                "pid": snapshot.pid,
                "generation": snapshot.generation,
                "last_returncode": snapshot.last_returncode,
                "reason": snapshot.ready_reason,
                "command": snapshot.command,
                "scope": getattr(getattr(service, "spec", None), "scope", "start"),
                **(service.restart_state() if hasattr(service, "restart_state") else {}),
            }
        return statuses

    def _start_profile_services(self, selected_nodes: list[str], *, wait_ready: bool = True) -> dict:
        profile_name = getattr(self, "_profile_name", None)
        if profile_name is None or not getattr(self, "_service_runtimes", {}):
            return {}

        profile = get_system_profile(profile_name)
        dependencies = profile.service_dependencies()
        required_service_ids = set()

        if selected_nodes:
            for node_id in selected_nodes:
                required_service_ids.update(dependencies.get(node_id, {}).keys())
        else:
            required_service_ids.update(service.service_id for service in profile.services if service.autostart)
        # Boot-level entities run from the boot on: a start never starts,
        # stops or restarts them (it only waits for their readiness). A
        # selected start waits for those its nodes need while they are still
        # starting (the configuration server right after the boot or an
        # automatic restart); the whole-system start waits for every blocking
        # one (_wait_for_service_blocks).
        boot_service_ids = self._boot_service_ids()
        if wait_ready and selected_nodes:
            for service_id in sorted(required_service_ids & boot_service_ids):
                service = self._service_runtimes.get(service_id)
                if service is not None and hasattr(service, "wait_while_starting"):
                    service.wait_while_starting()
        required_service_ids -= boot_service_ids

        started = {}
        for service_id in sorted(required_service_ids):
            service = self._service_runtimes.get(service_id)
            if service is None:
                started[service_id] = {"success": False, "error": f"Unknown service: {service_id}"}
                continue

            start_result = service.start()
            if wait_ready:
                service.wait_ready(service.spec.ready_timeout_sec)
            snapshot = service.snapshot()
            started[service_id] = {
                **start_result,
                "alive": snapshot.alive,
                "ready": snapshot.ready,
                "reason": snapshot.ready_reason,
            }

        return started

    def _wait_for_service_blocks(self, blocked_nodes: dict[str, dict[str, str]], service_results: dict) -> dict:
        service_ids = {
            service_id
            for service_errors in blocked_nodes.values()
            for service_id in service_errors
            if service_id in getattr(self, "_service_runtimes", {})
        }
        for service_id in sorted(service_ids):
            service = self._service_runtimes[service_id]
            boot_level = service_id in self._boot_service_ids()
            if boot_level and not service.snapshot().alive:
                # Stopped by hand ('iii system service stop'): nothing to wait for.
                existing = service_results.get(service_id, {})
                service_results[service_id] = {
                    **existing,
                    "alive": False,
                    "ready": False,
                    "reason": f"boot entity {service_id} is not running; start it with "
                    f"'iii system service start {service_id}'",
                }
                continue
            service.wait_ready(service.spec.ready_timeout_sec)
            snapshot = service.snapshot()
            if snapshot.alive and not snapshot.ready and not boot_level:
                restart_result = service.restart()
                service.wait_ready(service.spec.ready_timeout_sec)
                snapshot = service.snapshot()
                service_results.setdefault(service_id, {})["readiness_restart"] = restart_result
            existing = service_results.get(service_id, {})
            service_results[service_id] = {
                **existing,
                "alive": snapshot.alive,
                "ready": snapshot.ready,
                "reason": snapshot.ready_reason,
            }
        return service_results

    def _nodes_blocked_by_services(self, selected_nodes: list[str]) -> dict[str, dict[str, str]]:
        profile_name = getattr(self, "_profile_name", None)
        if profile_name is None or not getattr(self, "_service_runtimes", {}):
            return {}

        profile = get_system_profile(profile_name)
        dependencies = profile.service_dependencies()
        considered_nodes = selected_nodes or list(profile.build_supervision_config()["managed_nodes"].keys())
        statuses = self._service_statuses()
        blocked: dict[str, dict[str, str]] = {}

        for node_id in considered_nodes:
            for service_id, required_state in dependencies.get(node_id, {}).items():
                service_status = statuses.get(service_id)
                if service_status is None:
                    blocked.setdefault(node_id, {})[service_id] = "service is not loaded"
                    continue
                if required_state == "running":
                    if not service_status["alive"]:
                        blocked.setdefault(node_id, {})[service_id] = service_status["reason"]
                elif required_state == "ready":
                    if not service_status["ready"]:
                        blocked.setdefault(node_id, {})[service_id] = service_status["reason"]
                else:
                    blocked.setdefault(node_id, {})[service_id] = f"unsupported required state: {required_state}"

        return blocked

    @staticmethod
    def _format_service_blocks(blocked_nodes: dict[str, dict[str, str]]) -> str:
        parts = []
        for node_id, service_errors in sorted(blocked_nodes.items()):
            service_text = ", ".join(
                f"{service_id}: {reason}" for service_id, reason in sorted(service_errors.items())
            )
            parts.append(f"{node_id} blocked by {service_text}")
        return "; ".join(parts)

    def _wait_for_lifecycle_nodes(self, node_keys: list[str], timeout_sec: float = 15.0) -> tuple[bool, list[str]]:
        assert self._supervisor is not None
        try:
            return self._supervisor.wait_for_managed_nodes(node_keys=node_keys, timeout_sec=timeout_sec)
        except TypeError:
            return self._supervisor.wait_for_managed_nodes()

    def _on_lifecycle_state_observed(self, entity_id: str, previous, new, source: str) -> None:
        """A managed node changed state outside a supervisor operation."""
        del entity_id, previous, new, source
        self._report_lifecycle_drift()

    def _report_lifecycle_drift(self) -> None:
        """Record entities that left ACTIVE on their own, and came back, once each.

        Runs on every state change the supervisor did not make and after each
        periodic state sweep. A node wanted active that leaves ACTIVE (a
        wrapper whose process died or stopped publishing deactivates itself)
        goes into the open flight (``node_not_active``) and the entity's log;
        its return (``node_active``) too. The health status is republished
        when the set changes.
        """
        lock = getattr(self, "_drift_report_lock", None)
        if lock is None:
            self._drift_report_lock = lock = Lock()
        with lock:
            drift = self._compute_lifecycle_drift()
            if drift is None:
                return
            reported = getattr(self, "_reported_drift", set())
            appeared = sorted(set(drift) - reported)
            cleared = sorted(reported - set(drift))
            self._reported_drift = set(drift)
        for entity_id in appeared:
            details = drift[entity_id]
            message = (
                f"[system_manager] {entity_id} is not ACTIVE although nothing stopped it: {details['reason']}; "
                f"`iii system restart --select-nodes {entity_id}` brings it back"
            )
            self._write_entity_log(entity_id, message + "\n")
            print(message, flush=True)
            self._flight_event(
                "node_not_active", node=entity_id, state=details["state"], source=details["source"]
            )
        observations = {}
        if cleared:
            observe = getattr(getattr(self, "_supervisor", None), "lifecycle_observations", None)
            observations = observe() if observe is not None else {}
        for entity_id in cleared:
            state, source, _age = observations.get(entity_id, (None, "none", None))
            # Leaving the set because it is no longer wanted active is not a return.
            if getattr(state, "id", None) == State.PRIMARY_STATE_ACTIVE:
                self._flight_event("node_active", node=entity_id, source=source)
        if appeared or cleared:
            self.publish_health_status()

    def lifecycle_drift(self) -> dict[str, dict[str, str]]:
        """Entities wanted active whose node is not ACTIVE outside any lifecycle operation.

        ``{id: {"state", "source", "age_s", "reason"}}``. The state is the
        supervisor's cache, kept current by transition events and the periodic
        non-blocking get_state sweep, so a node that left ACTIVE on its own is
        not reported active (2026-12-08: the camera wrapper). Empty while an
        operation runs or settles (its intermediate states are expected) and
        for nodes whose state is unknown (no answer yet; a dead process is
        reported by its exit).
        """
        return self._compute_lifecycle_drift() or {}

    def _compute_lifecycle_drift(self) -> dict[str, dict[str, str]] | None:
        """lifecycle_drift(), or None while the supervisor's operations settle."""
        supervisor = getattr(self, "_supervisor", None)
        observations = getattr(supervisor, "lifecycle_observations", None)
        if observations is None:
            return {}
        settled = getattr(supervisor, "lifecycle_settled", None)
        if settled is not None and not settled():
            return None
        try:
            observed = observations()
        except Exception:  # pragma: no cover - status must not fail
            return {}
        with self._lock:
            wanted = {
                key for key, state in self._entity_states.items()
                if state.alive and state.desired_active and not state.recovery_in_progress
            }
        # An optional entity the last start could not bring up is already
        # degraded with that start's reason.
        wanted -= set(self.degraded_entities())
        drift = {}
        for key, (state, source, age) in observed.items():
            state_id = getattr(state, "id", State.PRIMARY_STATE_UNKNOWN)
            if key not in wanted or state_id in (State.PRIMARY_STATE_ACTIVE, State.PRIMARY_STATE_UNKNOWN):
                continue
            label = getattr(state, "label", "") or f"id={state_id}"
            age_text = "" if age is None else f" {age:.0f} s ago"
            drift[key] = {
                "state": label,
                "source": source,
                "age_s": "" if age is None else f"{age:.1f}",
                "reason": f"{label} (per {source}{age_text}), not active as wanted",
            }
        return drift

    def _optional_node_ids(self) -> set[str]:
        """Entities that provide a mission capability (system_spec)."""
        profile_name = getattr(self, "_profile_name", None)
        if not profile_name:
            return set()
        profile = get_system_profile(profile_name)
        return {entity.entity_id for entity in profile.managed_entities() if entity.optional}

    def _wait_for_required_lifecycle_nodes(
        self, node_keys: list[str], timeout_sec: float
    ) -> tuple[bool, list[str]]:
        """Like _wait_for_lifecycle_nodes, but an optional entity that never
        offers its lifecycle services does not fail the wait: the bringup
        records it as degraded."""
        ready, missing = self._wait_for_lifecycle_nodes(node_keys, timeout_sec=timeout_sec)
        if not ready and missing and set(missing) <= self._optional_node_ids():
            return True, []
        return ready, missing

    def degraded_entities(self) -> dict[str, dict[str, str]]:
        """Optional entities the last start left down: {id: {capability, reason}}."""
        supervisor = getattr(self, "_supervisor", None)
        degraded = getattr(supervisor, "degraded_nodes", None)
        if degraded is None:
            return {}
        try:
            return degraded()
        except Exception:  # pragma: no cover - status must not fail
            return {}

    def _degraded_and_drifted_entities(self) -> dict[str, dict[str, str]]:
        """degraded_entities() plus the optional entities that left ACTIVE since."""
        degraded = self.degraded_entities()
        drift = self.lifecycle_drift()
        if not drift:
            return degraded
        optional = self._optional_node_ids()
        capabilities = {}
        profile_name = getattr(self, "_profile_name", None)
        if profile_name:
            capabilities = {
                entity.entity_id: entity.capability
                for entity in get_system_profile(profile_name).managed_entities()
                if entity.optional
            }
        for key, details in drift.items():
            if key in optional and key not in degraded:
                degraded[key] = {"capability": capabilities.get(key) or "", "reason": details["reason"]}
        return degraded

    def start(self, *, activate: bool, select_nodes: list[str], include_dependencies: bool) -> dict:
        """Start the stack; boot-level entities only when named in ``select_nodes``."""
        self._ensure_ros_runtime()
        self._require_booted()
        named_boot, rest = self._split_selection(select_nodes)
        if not named_boot:
            return self._start_stack(
                activate=activate, select_nodes=select_nodes, include_dependencies=include_dependencies
            )
        boot_results = self._act_on_boot_services(named_boot, "start", reason="system start (named)")
        boot_ok = all(item.get("success") for item in boot_results.values())
        if not rest:
            return self._return_with_health({
                "success": boot_ok,
                "managed_nodes": [],
                "services": boot_results,
                "blocked_nodes": {},
                **({} if boot_ok else {"error": "A named boot entity did not start (see its log)."}),
            })
        result = self._start_stack(activate=activate, select_nodes=rest, include_dependencies=include_dependencies)
        result["services"] = {**(result.get("services") or {}), **boot_results}
        result["success"] = bool(result.get("success")) and boot_ok
        return result

    def _start_stack(self, *, activate: bool, select_nodes: list[str], include_dependencies: bool) -> dict:
        assert self._supervisor is not None

        service_results = self._start_profile_services(select_nodes, wait_ready=bool(select_nodes))
        blocked_nodes = self._nodes_blocked_by_services(select_nodes)
        if select_nodes and blocked_nodes:
            return {
                "success": False,
                "managed_nodes": [],
                "services": service_results,
                "blocked_nodes": blocked_nodes,
                "error": "Selected nodes are blocked by unavailable services: "
                + self._format_service_blocks(blocked_nodes),
            }

        effective_select_nodes = select_nodes
        forced_dependency_expansion = False
        prestarted_managed: list[dict] = []
        prestart_failed = False
        prestart_error: str | None = None
        if not select_nodes and blocked_nodes:
            initial_blocked_nodes = set(blocked_nodes)
            all_nodes = self.managed_node_ids()
            unblocked_nodes = [node_id for node_id in all_nodes if node_id not in initial_blocked_nodes]
            forced_dependency_expansion = True
            if unblocked_nodes:
                ready, missing_nodes = self._wait_for_required_lifecycle_nodes(unblocked_nodes, timeout_sec=45.0)
                if not ready:
                    prestart_failed = True
                    prestart_error = (
                        "Deferred unblocked-node startup while waiting for service dependencies; "
                        "lifecycle services not yet available from: " + ", ".join(sorted(missing_nodes))
                    )
                else:
                    success, started = self._supervisor.start(
                        activate=activate,
                        select_nodes=unblocked_nodes,
                        ignore_dependencies=False,
                    )
                    prestarted_managed.extend(started)
                    if not success:
                        prestart_failed = True
                        prestart_error = self._format_start_failure(
                            activate=activate,
                            ignored_nodes=initial_blocked_nodes,
                            selected_nodes=set(unblocked_nodes),
                        )

            self._wait_for_service_blocks(blocked_nodes, service_results)
            blocked_nodes = self._nodes_blocked_by_services([])

            if blocked_nodes:
                return {
                    "success": False,
                    "managed_nodes": prestarted_managed,
                    "services": service_results,
                    "blocked_nodes": blocked_nodes,
                    "error": "Managed nodes are blocked by unavailable services after waiting: "
                    + self._format_service_blocks(blocked_nodes),
                }

            delayed_nodes = [node_id for node_id in all_nodes if node_id in initial_blocked_nodes]
            if prestart_failed:
                effective_select_nodes = all_nodes
            elif delayed_nodes:
                effective_select_nodes = delayed_nodes
            else:
                result = {
                    "success": True,
                    "managed_nodes": prestarted_managed,
                    "services": service_results,
                    "blocked_nodes": {},
                }
                self._set_desired_active(all_nodes, activate)
                self._note_started(prestarted_managed, service_results, activate=activate)
                return self._return_with_health(result)

        ready, missing_nodes = self._wait_for_required_lifecycle_nodes(effective_select_nodes, timeout_sec=60.0)
        if not ready:
            return {
                "success": False,
                "managed_nodes": [],
                "services": service_results,
                "blocked_nodes": blocked_nodes,
                "error": "Timed out waiting for lifecycle services from: " + ", ".join(sorted(missing_nodes)),
            }
        success, managed = self._supervisor.start(
            activate=activate,
            select_nodes=effective_select_nodes,
            ignore_dependencies=not (include_dependencies or forced_dependency_expansion),
        )
        if forced_dependency_expansion:
            managed = [*prestarted_managed, *managed]
        result = {
            "success": success,
            "managed_nodes": managed,
            "services": service_results,
            "blocked_nodes": blocked_nodes,
        }
        if not success:
            result["error"] = self._format_start_failure(
                activate=activate,
                ignored_nodes=set(blocked_nodes),
                selected_nodes=set(effective_select_nodes) if effective_select_nodes else None,
            )
            if prestart_error:
                result["prestart_error"] = prestart_error
        elif prestart_error:
            result["warning"] = "Initial unblocked-node startup failed before service dependencies became ready; retried full startup after services were ready."
            result["prestart_error"] = prestart_error
        degraded = self.degraded_entities()
        if degraded:
            result["degraded_entities"] = degraded
        if success:
            desired_nodes = [
                node["key"]
                for node in managed
                if isinstance(node, dict) and isinstance(node.get("key"), str)
            ]
            if not desired_nodes:
                desired_nodes = select_nodes
            self._set_desired_active(desired_nodes, activate)
        self._note_started(managed if success else [], service_results, activate=activate)
        return self._return_with_health(result)

    @staticmethod
    def _managed_keys(managed: list) -> list[str]:
        keys = []
        for node in managed or []:
            key = node.get("key") if isinstance(node, dict) else None
            if isinstance(key, str) and key not in keys:
                keys.append(key)
        return keys

    def _note_started(self, managed: list, service_results: dict, *, activate: bool, reason: str = "system start") -> None:
        """node_started timeline events for started services and activated nodes."""
        for service_id, service_result in sorted((service_results or {}).items()):
            if isinstance(service_result, dict) and service_result.get("success") and not service_result.get("already_running"):
                self._flight_event("node_started", node=service_id, reason=reason)
        if activate:
            for key in self._managed_keys(managed):
                self._flight_event("node_started", node=key, reason=reason)

    def stop(
        self,
        *,
        cleanup: bool,
        select_nodes: list[str],
        include_dependencies: bool,
        reason: str | None = None,
    ) -> dict:
        """Stop managed nodes (and, for the whole system, its services).

        ``reason`` goes into the open flight's ``node_stopped`` events.
        """
        self._ensure_ros_runtime()
        self._require_booted()
        named_boot, rest = self._split_selection(select_nodes)
        if not named_boot:
            return self._stop_stack(
                cleanup=cleanup, select_nodes=select_nodes, include_dependencies=include_dependencies, reason=reason
            )
        boot_results = self._act_on_boot_services(named_boot, "stop", reason=reason or "system stop (named)")
        if not rest:
            return self._return_with_health({"success": True, "managed_nodes": [], "services": boot_results})
        result = self._stop_stack(
            cleanup=cleanup, select_nodes=rest, include_dependencies=include_dependencies, reason=reason
        )
        result["services"] = {**(result.get("services") or {}), **boot_results}
        return result

    def _stop_stack(
        self,
        *,
        cleanup: bool,
        select_nodes: list[str],
        include_dependencies: bool,
        reason: str | None = None,
    ) -> dict:
        assert self._supervisor is not None
        desired_nodes = select_nodes or self.managed_node_ids()
        self._set_desired_active(desired_nodes, False)
        self._supervisor._get_node_states()
        success, managed = self._supervisor.stop(
            cleanup=cleanup,
            select_nodes=select_nodes,
            ignore_dependencies=not include_dependencies,
        )
        result = {"success": success, "managed_nodes": managed}
        stop_reason = reason or "system stop"
        for key in self._managed_keys(managed):
            self._flight_event("node_stopped", node=key, reason=stop_reason)
        if not success:
            result["error"] = self._format_stop_failure(cleanup=cleanup)
        elif not select_nodes:
            service_results = {}
            boot = self._boot_service_ids()
            for service_id, service in sorted(getattr(self, "_service_runtimes", {}).items()):
                if service_id in boot:
                    continue  # boot-level: stopped only by the shutdown or by name
                service_results[service_id] = service.stop()
                if isinstance(service_results[service_id], dict) and not service_results[service_id].get("already_stopped"):
                    self._flight_event("node_stopped", node=service_id, reason=stop_reason)
            result["services"] = service_results
        return self._return_with_health(result)

    async def restart(self, *, cold: bool, select_nodes: list[str], include_dependencies: bool) -> dict:
        self._require_booted()
        if cold and not select_nodes:
            profile_name = self._profile_name or os.environ.get("III_SYSTEM_PROFILE", "sim")
            # A restart is not III's shutdown: the open flight continues.
            shutdown_result = await self.shutdown_runtime(
                select_nodes=[],
                include_dependencies=include_dependencies,
                reason="system restart",
                end_flight=False,
            )
            if not shutdown_result.get("success"):
                shutdown_result.setdefault("error", "System shutdown failed during cold full restart.")
                return shutdown_result

            boot_result = self.boot(profile_name, reason="system restart")
            if not boot_result.get("booted"):
                return {
                    "success": False,
                    "shutdown": shutdown_result,
                    "boot": boot_result,
                    "error": "System boot failed during cold full restart.",
                }

            await asyncio.sleep(1.0)
            loop = asyncio.get_running_loop()
            start_timeout_sec = float(os.environ.get("III_SYSTEM_FULL_RESTART_START_TIMEOUT_SEC", "240"))
            start_deadline = time.monotonic() + start_timeout_sec
            start_attempts: list[dict] = []
            start_result: dict = {}
            while True:
                start_result = await loop.run_in_executor(
                    None,
                    lambda: self.start(
                        activate=True,
                        select_nodes=[],
                        include_dependencies=include_dependencies,
                    ),
                )
                start_attempts.append({
                    "success": bool(start_result.get("success")),
                    "error": start_result.get("error"),
                    "blocked_nodes": start_result.get("blocked_nodes", {}),
                })
                if start_result.get("success"):
                    break
                if time.monotonic() >= start_deadline:
                    break
                error_text = str(start_result.get("error", ""))
                if (
                    "Timed out waiting for lifecycle services" not in error_text
                    and "blocked by unavailable services" not in error_text
                    and "blocked by" not in error_text
                ):
                    break
                time.sleep(2.0)

            start_result["shutdown"] = shutdown_result
            start_result["boot"] = boot_result
            start_result["cold_runtime_restart"] = True
            start_result["start_attempts"] = start_attempts
            if not start_result.get("success") and start_attempts:
                start_result.setdefault(
                    "error",
                    f"Cold full restart did not reach active state within {start_timeout_sec}s.",
                )
            return start_result

        stop_result = self.stop(
            cleanup=cold,
            select_nodes=select_nodes,
            include_dependencies=include_dependencies,
            reason="system restart",
        )
        if not stop_result["success"]:
            return stop_result
        process_restart_result = {}
        if cold and select_nodes:
            process_restart_result = await self._restart_launch_processes(select_nodes)
            if not process_restart_result.get("success", True):
                return {
                    **stop_result,
                    "success": False,
                    "process_restart": process_restart_result,
                    "error": process_restart_result.get("error", "Failed to restart selected launch processes."),
                }
        return self.start(
            activate=True,
            select_nodes=select_nodes,
            include_dependencies=include_dependencies,
        ) | ({"process_restart": process_restart_result} if process_restart_result else {})

    async def _restart_launch_processes(self, entity_ids: list[str], timeout_sec: float = 20.0) -> dict:
        """Force launch-owned process replacement for selected cold restarts.

        Lifecycle cleanup does not reload a rebuilt executable. The launch service
        owns the OS process and respawns entities that have respawn enabled, so a
        selected cold restart must also terminate the launch process and wait for a
        new PID before lifecycle activation.  Kill every selected process before
        waiting: a wrapper may turn SIGTERM into a clean exit that launch will not
        respawn, and serial waits can exhaust the shared deadline before later
        entities have even been signalled.
        """
        restarted: dict[str, dict] = {}
        deadline = time.monotonic() + timeout_sec
        pending: dict[str, int] = {}

        for entity_id in entity_ids:
            with self._lock:
                state = self._entity_states.get(entity_id)
                old_pid = state.pid if state is not None else None
                was_alive = bool(state and state.alive and old_pid)

            if not was_alive or old_pid is None:
                restarted[entity_id] = {
                    "success": True,
                    "skipped": True,
                    "reason": "launch process was not alive",
                }
                continue

            pending[entity_id] = old_pid
            try:
                os.kill(old_pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

        while pending and time.monotonic() < deadline:
            completed = []
            for entity_id, old_pid in pending.items():
                with self._lock:
                    current = self._entity_states.get(entity_id)
                    current_pid = current.pid if current is not None else None
                    current_alive = bool(current and current.alive)
                if current_alive and current_pid is not None and current_pid != old_pid:
                    restarted[entity_id] = {
                        "success": True,
                        "old_pid": old_pid,
                        "new_pid": current_pid,
                    }
                    completed.append(entity_id)
            for entity_id in completed:
                pending.pop(entity_id)
            if pending:
                # Launch process-exit/start handlers run on this event loop and
                # update ``_entity_states``. Yield so respawns can be observed.
                await asyncio.sleep(0.1)

        for entity_id, old_pid in pending.items():
            restarted[entity_id] = {
                "success": False,
                "old_pid": old_pid,
                "new_pid": None,
                "error": f"Timed out waiting for launch process respawn for {entity_id}",
            }

        success = all(item.get("success", False) for item in restarted.values())
        result = {"success": success, "entities": restarted}
        if not success:
            result["error"] = "Timed out waiting for selected launch process respawn."
        return result

    @staticmethod
    def _pid_is_alive(pid: int) -> bool:
        if pid <= 1:
            return False
        try:
            with open(f"/proc/{pid}/stat", encoding="utf-8") as stat_file:
                stat_fields = stat_file.read().split()
            if len(stat_fields) >= 3 and stat_fields[2] == "Z":
                return False
            os.kill(pid, 0)
        except (FileNotFoundError, ProcessLookupError):
            return False
        except PermissionError:
            return True
        return True

    async def _reap_launch_entity_processes(
        self,
        entity_pids: dict[str, int],
        *,
        terminate_timeout_sec: float = 2.0,
        kill_timeout_sec: float = 1.0,
    ) -> dict:
        """Ensure launch-owned entity processes are gone before a new boot."""

        pending = {
            entity_id: pid
            for entity_id, pid in entity_pids.items()
            if self._pid_is_alive(pid)
        }
        forced_termination = sorted(pending)
        for pid in pending.values():
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

        deadline = time.monotonic() + terminate_timeout_sec
        while pending and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
            pending = {
                entity_id: pid
                for entity_id, pid in pending.items()
                if self._pid_is_alive(pid)
            }

        for pid in pending.values():
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

        kill_deadline = time.monotonic() + kill_timeout_sec
        while pending and time.monotonic() < kill_deadline:
            await asyncio.sleep(0.05)
            pending = {
                entity_id: pid
                for entity_id, pid in pending.items()
                if self._pid_is_alive(pid)
            }

        return {
            "success": not pending,
            "forced_termination": forced_termination,
            "survivors": pending,
        }

    async def shutdown_runtime(
        self,
        *,
        select_nodes: list[str],
        include_dependencies: bool,
        reason: str | None = None,
        end_flight: bool = True,
    ) -> dict:
        """Shut the launched runtime down; III's shutdown closes the open
        flight (``end_flight``; a restart keeps it)."""
        del reason
        self._ensure_ros_runtime()
        if not self._booted:
            if end_flight:
                # A flight a daemon start opened ends here too.
                self._flight_call("on_shutdown")
            return self._return_with_health({"success": True, "message": "System runtime is not booted."})

        assert self._supervisor is not None
        with self._lock:
            launch_entity_pids = {
                entity_id: state.pid
                for entity_id, state in self._entity_states.items()
                if state.generation == self._launch_generation and state.alive and state.pid is not None
            }
        self._set_desired_active(self.managed_node_ids(), False)
        self._supervisor.shutdown(
            select_nodes=select_nodes,
            ignore_dependencies=not include_dependencies,
        )
        if self._launch_service is not None:
            shutdown_coroutine = self._launch_service.shutdown()
            if shutdown_coroutine is not None:
                await shutdown_coroutine
        if self._launch_task is not None:
            try:
                await asyncio.wait_for(self._launch_task, timeout=10.0)
            except asyncio.TimeoutError:
                self._launch_task.cancel()
                await asyncio.gather(self._launch_task, return_exceptions=True)
        process_cleanup = await self._reap_launch_entity_processes(launch_entity_pids)
        if self._supervisor is not None:
            self._supervisor.destroy()
        for service in self._service_runtimes.values():
            service.destroy()
        with self._lock:
            self._booted = False
            self._launch_service = None
            self._launch_task = None
            self._supervisor = None
            self._service_runtimes = {}
            for state in self._entity_states.values():
                state.alive = False
                state.pid = None
        if end_flight:
            self._flight_call("on_shutdown")
        result = {
            "success": bool(process_cleanup["success"]),
            "process_cleanup": process_cleanup,
        }
        if not process_cleanup["success"]:
            result["error"] = "Launch entity processes remained alive after forced shutdown."
        return self._return_with_health(result)

    def managed_node_ids(self) -> list[str]:
        profile_name = self._profile_name or os.environ.get("III_SYSTEM_PROFILE", "sim")
        return list(get_system_profile(profile_name).build_supervision_config()["managed_nodes"].keys())

    def service_ids(self) -> list[str]:
        profile_name = self._profile_name or os.environ.get("III_SYSTEM_PROFILE", "sim")
        return [service.service_id for service in get_system_profile(profile_name).services]

    @staticmethod
    def _state_label(state: State) -> str:
        label = getattr(state, "label", "")
        if label:
            return label
        return f"id={getattr(state, 'id', 'unknown')}"

    def _format_start_failure(
        self,
        *,
        activate: bool,
        ignored_nodes: set[str] | None = None,
        selected_nodes: set[str] | None = None,
    ) -> str:
        assert self._supervisor is not None
        ignored_nodes = ignored_nodes or set()
        states = self._supervisor._get_node_states()
        if activate:
            failed = {
                key: self._state_label(state)
                for key, state in states.items()
                if key not in ignored_nodes
                and (selected_nodes is None or key in selected_nodes)
                and state.id != State.PRIMARY_STATE_ACTIVE
            }
            target = "ACTIVE"
        else:
            failed = {
                key: self._state_label(state)
                for key, state in states.items()
                if key not in ignored_nodes
                and (selected_nodes is None or key in selected_nodes)
                and state.id not in (State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE)
            }
            target = "configured"

        if not failed:
            return "System start failed, but all managed node states reached the requested target. Check `iii system logs daemon`."

        failed_text = ", ".join(f"{key}={state}" for key, state in sorted(failed.items()))
        return (
            f"System start failed before all managed nodes reached {target}. "
            f"Nodes not at target: {failed_text}. "
            "Check the node pane or run `iii system logs <node>` and `iii system logs daemon`."
        )

    def _format_stop_failure(self, *, cleanup: bool) -> str:
        assert self._supervisor is not None
        states = self._supervisor._get_node_states()
        if cleanup:
            failed = {
                key: self._state_label(state)
                for key, state in states.items()
                if state.id not in (State.PRIMARY_STATE_UNCONFIGURED, State.PRIMARY_STATE_FINALIZED)
            }
            target = "UNCONFIGURED"
        else:
            failed = {
                key: self._state_label(state)
                for key, state in states.items()
                if state.id == State.PRIMARY_STATE_ACTIVE
            }
            target = "not ACTIVE"

        if not failed:
            return "System stop failed, but all managed node states reached the requested target. Check `iii system logs daemon`."

        failed_text = ", ".join(f"{key}={state}" for key, state in sorted(failed.items()))
        return (
            f"System stop failed before all managed nodes reached {target}. "
            f"Nodes not at target: {failed_text}. "
            "Check the node pane or run `iii system logs <node>` and `iii system logs daemon`."
        )

    def status(self) -> dict:
        self._ensure_ros_runtime()
        managed_nodes: dict[str, str] = {}
        if self._booted and self._supervisor is not None:
            # Lifecycle operations verify and cache every resulting state.
            # Status is an operator polling path and must not synchronously
            # round-trip to every ROS lifecycle service. Process liveness and
            # recovery are reported separately below.
            # Transition events and the supervisor's periodic non-blocking
            # get_state sweep keep the cache current (a node that leaves a
            # state on its own is seen), without a round trip here.
            states = self._supervisor.cached_node_states()
            for key, state in states.items():
                managed_nodes[key] = state.label
        return {
            "booted": self._booted,
            "profile": self._profile_name,
            **self._log_location(),
            "managed_nodes": managed_nodes,
            # Optional entities (a mission capability) the last start could
            # not bring up, or that left ACTIVE on their own since, with the
            # reason; the missions that need their capability are refused,
            # everything else runs.
            "degraded_entities": self._degraded_and_drifted_entities() if self._booted else {},
            "services": self._service_statuses(),
            "processes": {
                key: {
                    "alive": state.alive,
                    "start_count": state.start_count,
                    "exit_count": state.exit_count,
                    "desired_active": state.desired_active,
                    "recovery_in_progress": state.recovery_in_progress,
                }
                for key, state in self._entity_states.items()
            },
        }

    def runtime_snapshot(self) -> dict:
        """Return non-blocking readiness state for command gating and health."""
        with self._lock:
            booted = self._booted
            profile = self._profile_name
            process_states = {
                key: {
                    "alive": state.alive,
                    "start_count": state.start_count,
                    "exit_count": state.exit_count,
                    "desired_active": state.desired_active,
                    "recovery_in_progress": state.recovery_in_progress,
                }
                for key, state in self._entity_states.items()
            }

        services = self._service_statuses()
        degraded = self._degraded_and_drifted_entities() if booted else {}
        # A required node wanted active that is not (it left ACTIVE on its
        # own) is inactive, whatever its process does.
        drifted = self.lifecycle_drift() if booted else {}
        managed_nodes = {
            key: (
                "degraded"
                if key in degraded
                else "active"
                if state["alive"]
                and state["desired_active"]
                and not state["recovery_in_progress"]
                and key not in drifted
                else "inactive"
            )
            for key, state in process_states.items()
        }
        # A degraded optional entity does not stop the system from running:
        # control, custom operations and the missions that do not need its
        # capability work without it.
        nodes_active = bool(managed_nodes) and all(
            label in ("active", "degraded") for label in managed_nodes.values()
        )
        services_ready = all(service.get("ready") for service in services.values())
        return {
            "booted": booted,
            "profile": profile,
            **self._log_location(),
            "active": bool(booted and nodes_active and services_ready),
            "managed_nodes": managed_nodes,
            "degraded_entities": degraded,
            "lifecycle_drift": drifted,
            "services": services,
            "processes": process_states,
        }

    def health_status_message(self):
        if SystemHealthStatus is None or SubsystemHealthStatus is None:
            raise RuntimeError("iii_drone_interfaces health messages are unavailable")

        status = self.runtime_snapshot()
        services = status.get("services", {})
        processes = status.get("processes", {})
        managed_nodes = status.get("managed_nodes", {})
        degraded_entities = status.get("degraded_entities", {}) or {}
        lifecycle_drift = status.get("lifecycle_drift", {}) or {}
        subsystems = []
        degraded_reasons = []

        for service_id, service_status in sorted(services.items()):
            subsystem = SubsystemHealthStatus()
            subsystem.subsystem_id = service_id
            subsystem.label = service_id
            subsystem.ready = bool(service_status.get("ready"))
            subsystem.degraded = not subsystem.ready
            subsystem.status = (
                SubsystemHealthStatus.STATUS_OK
                if subsystem.ready
                else SubsystemHealthStatus.STATUS_DEGRADED
            )
            subsystem.reason = service_status.get("reason") or ""
            if subsystem.reason and subsystem.degraded:
                subsystem.degraded_reasons = [subsystem.reason]
                degraded_reasons.append(f"{service_id}: {subsystem.reason}")
            subsystem.owner = "supervision"
            subsystems.append(subsystem)

        for entity_id, process_status in sorted(processes.items()):
            subsystem = SubsystemHealthStatus()
            subsystem.subsystem_id = entity_id
            subsystem.label = entity_id
            subsystem.ready = bool(process_status.get("alive"))
            subsystem.degraded = not subsystem.ready
            subsystem.status = (
                SubsystemHealthStatus.STATUS_OK
                if subsystem.ready
                else SubsystemHealthStatus.STATUS_UNAVAILABLE
            )
            subsystem.reason = "" if subsystem.ready else "process is not alive"
            degraded_entity = degraded_entities.get(entity_id)
            if degraded_entity:
                capability = degraded_entity.get("capability") or "optional"
                subsystem.ready = False
                subsystem.degraded = True
                subsystem.status = SubsystemHealthStatus.STATUS_DEGRADED
                subsystem.reason = f"{capability} unavailable: {degraded_entity.get('reason', '')}"
                degraded_reasons.append(f"{entity_id}: {subsystem.reason}")
            elif entity_id in lifecycle_drift:
                subsystem.ready = False
                subsystem.degraded = True
                subsystem.status = SubsystemHealthStatus.STATUS_DEGRADED
                subsystem.reason = f"lifecycle state {lifecycle_drift[entity_id].get('reason', '')}"
                degraded_reasons.append(f"{entity_id}: {subsystem.reason}")
            if subsystem.reason:
                subsystem.degraded_reasons = [subsystem.reason]
            subsystem.owner = "supervision"
            subsystems.append(subsystem)

        msg = SystemHealthStatus()
        if self._node is not None:
            msg.stamp = self._node.get_clock().now().to_msg()
        msg.profile = status.get("profile") or os.environ.get("III_SYSTEM_PROFILE", "unknown")
        msg.daemon_ready = True
        msg.runtime_booted = bool(status.get("booted"))
        msg.system_active = bool(managed_nodes) and all(
            label in ("active", "degraded") for label in managed_nodes.values()
        )
        msg.managed_node_count = len(managed_nodes)
        msg.active_managed_node_count = sum(1 for label in managed_nodes.values() if label == "active")
        msg.service_count = len(services)
        msg.ready_service_count = sum(1 for service in services.values() if service.get("ready"))
        msg.subsystems = subsystems

        if not msg.runtime_booted:
            degraded_reasons.append("system is not booted")
        if services and msg.ready_service_count != msg.service_count:
            degraded_reasons.append("one or more daemon-managed services are not ready")
        inactive_count = sum(1 for label in managed_nodes.values() if label == "inactive")
        if inactive_count:
            degraded_reasons.append("one or more managed nodes are not active")

        msg.ready = msg.runtime_booted and not degraded_reasons
        msg.degraded = bool(degraded_reasons)
        msg.degraded_reasons = degraded_reasons
        if not msg.runtime_booted:
            msg.system_state = SystemHealthStatus.SYSTEM_STATE_STOPPED
        elif msg.ready:
            msg.system_state = SystemHealthStatus.SYSTEM_STATE_READY
        elif msg.degraded:
            msg.system_state = SystemHealthStatus.SYSTEM_STATE_DEGRADED
        else:
            msg.system_state = SystemHealthStatus.SYSTEM_STATE_RUNNING
        return msg

    def tmux_session_spec(self) -> dict:
        profile_name = self._profile_name or os.environ.get("III_SYSTEM_PROFILE", "sim")
        spec = get_tmux_session_spec(profile_name)
        windows = []
        for window in spec.windows:
            panes = []
            for pane in window.panes:
                if pane.mode == "logs" and pane.target is not None:
                    command = f"iii system logs {pane.target} --follow"
                elif pane.mode == "status":
                    command = "iii system status --watch"
                else:
                    command = pane.command or "bash"
                panes.append({"title": pane.title, "command": command})
            windows.append({"name": window.name, "layout": window.layout, "panes": panes})
        return {
            "session_name": spec.session_name,
            "startup_window": spec.startup_window,
            "windows": windows,
        }

    def log_dir(self, entity_id: str) -> str:
        """``logs/<entity>`` of the open flight (``output.log`` in it)."""
        known = set(self._entity_states) | set(getattr(self, "_service_runtimes", {}))
        if not known:
            profile_name = self._profile_name or os.environ.get("III_SYSTEM_PROFILE", "sim")
            profile = get_system_profile(profile_name)
            known = set(profile.entity_map()) | set(profile.service_map())
        known.add("ros2_bag")
        if entity_id not in known:
            raise KeyError(f"Unknown entity: {entity_id}")
        log_dir = self._flight_call("log_dir", entity_id)
        if log_dir is None:
            raise KeyError(f"No flight data logs for {entity_id}")
        return log_dir

    def service_start(self, service_id: str) -> dict:
        self._require_booted()
        if service_id not in self._service_runtimes:
            raise KeyError(f"Unknown service: {service_id}")
        result = self._service_runtimes[service_id].start()
        if result.get("success") and not result.get("already_running"):
            self._flight_event("node_started", node=service_id, reason="service start")
        snapshot = self._service_runtimes[service_id].snapshot()
        return self._return_with_health({
            **result,
            "service": service_id,
            "alive": snapshot.alive,
            "ready": snapshot.ready,
            "reason": snapshot.ready_reason,
        })

    def service_stop(self, service_id: str) -> dict:
        self._require_booted()
        if service_id not in self._service_runtimes:
            raise KeyError(f"Unknown service: {service_id}")
        result = self._service_runtimes[service_id].stop()
        if result.get("success") and not result.get("already_stopped"):
            self._flight_event("node_stopped", node=service_id, reason="service stop")
        snapshot = self._service_runtimes[service_id].snapshot()
        return self._return_with_health({
            **result,
            "service": service_id,
            "alive": snapshot.alive,
            "ready": snapshot.ready,
            "reason": snapshot.ready_reason,
        })

    def service_restart(self, service_id: str) -> dict:
        self._require_booted()
        if service_id not in self._service_runtimes:
            raise KeyError(f"Unknown service: {service_id}")
        assert self._supervisor is not None
        profile = get_system_profile(self._profile_name or os.environ.get("III_SYSTEM_PROFILE", "sim"))
        dependencies = profile.service_dependencies()
        states = self._supervisor._get_node_states()
        active_dependents = sorted(
            node_id
            for node_id, requirements in dependencies.items()
            if service_id in requirements
            and node_id in states
            and states[node_id].id == State.PRIMARY_STATE_ACTIVE
        )

        dependent_stop: dict = {"success": True, "managed_nodes": []}
        if active_dependents:
            success, managed = self._supervisor.stop(
                cleanup=False,
                select_nodes=active_dependents,
                ignore_dependencies=True,
            )
            dependent_stop = {"success": success, "managed_nodes": managed}
            if not success:
                return self._return_with_health({
                    "success": False,
                    "service": service_id,
                    "dependent_nodes": active_dependents,
                    "dependent_stop": dependent_stop,
                    "error": "Failed to deactivate service-dependent nodes before restart.",
                })

        service = self._service_runtimes[service_id]
        result = service.restart()
        service.wait_ready(service.spec.ready_timeout_sec)
        snapshot = service.snapshot()
        dependent_start: dict = {"success": True, "managed_nodes": []}
        if result.get("success") and snapshot.ready and active_dependents:
            ready, missing_nodes = self._wait_for_lifecycle_nodes(active_dependents, timeout_sec=60.0)
            if ready:
                success, managed = self._supervisor.start(
                    activate=True,
                    select_nodes=active_dependents,
                    ignore_dependencies=False,
                )
                dependent_start = {"success": success, "managed_nodes": managed}
            else:
                dependent_start = {
                    "success": False,
                    "managed_nodes": [],
                    "missing_nodes": missing_nodes,
                }

        success = bool(result.get("success") and snapshot.ready and dependent_start["success"])
        return self._return_with_health({
            **result,
            "success": success,
            "service": service_id,
            "alive": snapshot.alive,
            "ready": snapshot.ready,
            "reason": snapshot.ready_reason,
            "dependent_nodes": active_dependents,
            "dependent_stop": dependent_stop,
            "dependent_start": dependent_start,
            **({"error": "Service or dependent-node recovery did not reach ready/active state."} if not success else {}),
        })

    def close(self) -> None:
        if self._booted:
            if self._launch_service is not None:
                self._launch_service.shutdown(force_sync=True)
            if self._supervisor is not None:
                self._supervisor.destroy()
            for service in self._service_runtimes.values():
                service.destroy()
            self._booted = False
            self._service_runtimes = {}
        if self._executor is not None and self._node is not None:
            self._executor.remove_node(self._node)
            self._executor.shutdown(timeout_sec=1.0)
            self._executor = None
        if self._executor_thread is not None:
            self._executor_thread.join(timeout=1.0)
            self._executor_thread = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        if rclpy.ok():
            rclpy.shutdown()
