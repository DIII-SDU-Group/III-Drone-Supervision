"""Daemon-owned III system manager built on ROS 2 launch and lifecycle APIs."""

from __future__ import annotations

import asyncio
from contextlib import contextmanager
from dataclasses import dataclass
from threading import Event, Lock, Thread
import time
import os
import signal
import uuid

from launch import LaunchDescription, LaunchService
from launch.actions import GroupAction
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart
from launch.actions import RegisterEventHandler
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from lifecycle_msgs.msg import State

from .lifecycle_progress import NULL_REPORTER
from .managed_process import ManagedProcess
from .recovery import (
    DEFAULT_RESTART_POLICY,
    DOWN_STATES,
    FAULT_DRIFT,
    FAULT_HEALTH,
    FAULT_PROCESS,
    PROCESS_HEALTH_TOPIC,
    STATE_FAILED,
    STATE_PENDING,
    STATE_RECOVERING,
    RecoveryTracker,
    daemon_log,
    process_health_qos,
)
from . import process_sweep
from .service_manager import ServiceProcess
from .supervisor import Supervisor
from .system_spec import (
    DISABLE_ROS_FILE_LOGGING,
    get_system_profile,
    resolve_ros_params_file,
    resolve_runtime_dir,
    ros_params_file_memo,
)
from .tmux_spec import get_tmux_session_spec
from .log_setup import get_logger

# A step that runs longer than this reports that it still runs (the progress stream).
STEP_HEARTBEAT_S = 5.0

try:
    from iii_drone_interfaces.msg import SubsystemHealthStatus, SystemHealthStatus
except Exception:  # pragma: no cover - allows host-side unit tests before interfaces are built
    SubsystemHealthStatus = None
    SystemHealthStatus = None

try:
    from diagnostic_msgs.msg import DiagnosticStatus
except Exception:  # pragma: no cover - host-side unit tests without diagnostic_msgs
    DiagnosticStatus = None


LOGGER = get_logger("iii.system_manager")

SYSTEM_HEALTH_TOPIC = "/supervision/system_health"
# The health is republished this often (and on every change), so a reader
# never holds an old state for long (2026-12-08: published only on change).
HEALTH_PERIOD_S = 1.0
# How long a recovery attempt waits for the entity's respawned process.
RECOVERY_PROCESS_WAIT_S = 20.0
RECOVERY_LIFECYCLE_WAIT_S = 30.0

# How long a boot waits for its node processes to start and its boot-level
# entities to be ready before it returns. One not ready by then is reported
# as still coming up (``waiting``), not as failed: ``iii system start`` waits
# for it up to its own readiness deadline. A process that exits is failed.
BOOT_SETTLE_ENV = "III_SYSTEM_BOOT_SETTLE_SEC"
DEFAULT_BOOT_SETTLE_SEC = 20.0

SERVICE_LABELS = {
    "configuration_server": "Configuration server",
    "micro_ros_agent": "DDS agent (micro_ros_agent)",
    "arming_authority": "Arming authority",
}

# (operation, transition) -> (doing, done) words of a node's step.
TRANSITION_WORDS = {
    ("bringup", "config"): ("configuring", "configured"),
    ("bringup", "active"): ("activating", "active"),
    ("bringdown", "active"): ("deactivating", "inactive"),
    ("bringdown", "config"): ("cleaning up", "unconfigured"),
    ("shutdown", "shutdown"): ("shutting down", "finalized"),
}


def service_label(service_id: str) -> str:
    return SERVICE_LABELS.get(service_id, service_id)


def boot_settle_seconds() -> float:
    try:
        return max(0.0, float(os.environ.get(BOOT_SETTLE_ENV, DEFAULT_BOOT_SETTLE_SEC)))
    except ValueError:  # silent: not a valid value; the fallback stands in
        return DEFAULT_BOOT_SETTLE_SEC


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
        self._executor: SingleThreadedExecutor | None = None
        self._executor_thread: Thread | None = None
        self._supervisor: Supervisor | None = None

        self._entity_states: dict[str, EntityRuntimeState] = {}
        self._launch_generation = 0
        self._service_runtimes: dict[str, ServiceProcess] = {}
        # The flight data module (flight_data.controller): the open flight's
        # node logs and timeline. None runs without flight data.
        self._flight_data = None
        # Entities that went down on their own and their recovery (recovery.py).
        self._recovery = RecoveryTracker()
        # entity id -> its launch action (the respawn delay follows the backoff).
        self._launch_actions: dict = {}
        self._restart_policies: dict = {}
        # entity id -> the last process health its wrapper reported.
        self._process_health: dict[str, dict] = {}
        # "/namespace/node" of every managed node -> entity id.
        self._node_entities: dict[str, str] = {}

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
            except Exception:  # silent: teardown or cleanup, best effort
                pass

        # One thread: no callback of this node waits on another (lifecycle
        # and service calls wait on daemon threads, and their responses run
        # here). rclpy's MultiThreadedExecutor, one thread per CPU, held the
        # daemon's GIL for up to seconds at a time (2026-12-11, N63).
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        def spin_executor() -> None:
            last_failure = None
            while rclpy.ok() and self._executor is not None:
                try:
                    self._executor.spin()
                    return
                except Exception as exc:
                    # Retried every 0.2 s: the traceback once per failure text.
                    failure = f"{type(exc).__name__}: {exc}"
                    if failure != last_failure:
                        LOGGER.exception("ROS executor spin failed: %s; spinning again", failure)
                    last_failure = failure
                    time.sleep(0.2)

        self._executor_thread = Thread(target=spin_executor, daemon=True)
        self._executor_thread.start()

    def _setup_health_publisher(self) -> None:
        if self._node is None:
            return
        group = MutuallyExclusiveCallbackGroup()
        self._health_group = group
        if DiagnosticStatus is not None:
            self._process_health_subscription = self._node.create_subscription(
                DiagnosticStatus,
                PROCESS_HEALTH_TOPIC,
                self._on_process_health,
                process_health_qos(),
                callback_group=group,
            )
        if SystemHealthStatus is None:
            return
        self._health_publisher = self._node.create_publisher(
            SystemHealthStatus,
            SYSTEM_HEALTH_TOPIC,
            system_health_qos(),
        )

    def _start_health_timer(self) -> None:
        """While III is booted the health is republished every second (unbooted, only on change)."""
        node = getattr(self, "_node", None)
        if node is None or getattr(self, "_health_publisher", None) is None:
            return
        if getattr(self, "_health_timer", None) is None:
            self._health_timer = node.create_timer(
                HEALTH_PERIOD_S, self._health_tick, callback_group=getattr(self, "_health_group", None)
            )

    def _stop_health_timer(self) -> None:
        timer = getattr(self, "_health_timer", None)
        self._health_timer = None
        if timer is None:
            return
        try:
            timer.cancel()
            if self._node is not None:
                self._node.destroy_timer(timer)
        except Exception:  # pragma: no cover - defensive runtime path
            pass  # silent: teardown or cleanup, best effort

    def _health_tick(self) -> None:
        """Every second: the respawn delays follow the recovery backoff, and the health is republished."""
        try:
            self._update_respawn_delays()
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.warning("updating the respawn delays failed: %s", exc)
        self.publish_health_status()

    def publish_health_status(self) -> None:
        publisher = getattr(self, "_health_publisher", None)
        if publisher is None:
            return
        try:
            publisher.publish(self.health_status_message())
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.warning(f"failed to publish health status: {exc}")

    def _return_with_health(self, result: dict) -> dict:
        self.publish_health_status()
        return result

    @property
    def booted(self) -> bool:
        return self._booted

    # -- lifecycle progress --------------------------------------------------------

    @property
    def _progress(self):
        """The running lifecycle operation's reporter (the daemon sets ``progress``), else a no-op."""
        return getattr(self, "progress", None) or NULL_REPORTER

    def _declare_node_steps(self, node_keys) -> None:
        progress = self._progress
        if not progress:
            return
        for key in node_keys:
            progress.step(key, key, None, entity=key)

    def _on_transition(self, key: str, operation: str, transition: str, phase: str, detail: str | None) -> None:
        """A node transition of a supervisor operation: the node's step."""
        progress = self._progress
        if not progress:
            return
        meta = progress.phase_meta()
        doing, done = TRANSITION_WORDS.get((operation, transition), (transition, transition))
        if phase == "begin":
            progress.step(key, key, "running", doing, entity=key)
        elif phase in ("done", "already"):
            final = meta.get("operation") == operation and meta.get("final_transition") == transition
            text = done if phase == "done" else f"already {done}"
            progress.step(key, key, "done" if final else "running", text, entity=key)
        elif phase == "failed":
            if operation == "shutdown":
                # Its process is stopped with the launch right after; the
                # process cleanup step says whether that worked.
                progress.step(key, key, "skipped", f"{detail or 'shutdown failed'}; its process is stopped with the launch",
                              entity=key)
            else:
                progress.step(key, key, "failed", detail or f"{doing} failed", entity=key)

    def _report_service(self, service_id: str, service, *, final: bool, still_coming_up: str = "failed") -> str:
        """A service's step from its snapshot; returns its state.

        ``final``: the wait for it ended. A service still starting then is
        ``still_coming_up`` (``waiting`` after a boot, ``failed`` after a start's
        deadline).
        """
        progress = self._progress
        try:
            snapshot = service.snapshot()
        except Exception as exc:  # pragma: no cover - reporting must not fail an operation
            if progress:
                progress.step(f"service:{service_id}", service_label(service_id), "failed" if final else "running",
                              f"its state could not be read: {exc}", entity=service_id)
            return "unknown"
        state = getattr(snapshot, "state", None)
        if state is None:
            state = "ready" if snapshot.ready else "starting" if snapshot.alive else "stopped"
        detail = getattr(snapshot, "state_detail", None) or getattr(snapshot, "ready_reason", None)
        if not progress:
            return state
        label = service_label(service_id)
        key = f"service:{service_id}"
        if state == "ready":
            progress.step(key, label, "done", "ready", entity=service_id)
        elif state == "starting":
            progress.step(key, label, still_coming_up if final else "running", detail, entity=service_id)
        elif state in ("not_ready", "exited"):
            progress.step(key, label, "failed" if final else "running", detail, entity=service_id)
        else:
            progress.step(key, label, "failed" if final else "running", detail or "not running", entity=service_id)
        return state

    @contextmanager
    def _watching_service(self, service_id: str, service):
        """While a blocking wait for a service runs, keep its step's detail current."""
        progress = self._progress
        if not progress:
            yield
            return
        self._report_service(service_id, service, final=False)
        stop = Event()

        def refresh() -> None:
            while not stop.wait(1.0):
                self._report_service(service_id, service, final=False)

        thread = Thread(target=refresh, daemon=True)
        thread.start()
        try:
            yield
        finally:
            stop.set()
            thread.join(timeout=2.0)

    def _runtime_token(self) -> str:
        """This runtime's process marker (process_sweep): the runtime directory,
        the same across daemon restarts, so leftovers of an earlier daemon are found too."""
        token = getattr(self, "_supervised_token", None)
        if not token:
            token = str(resolve_runtime_dir().expanduser().resolve())
            self._supervised_token = token
        return token

    def _build_launch_description(self, profile_name: str, generation: int) -> LaunchDescription:
        profile = get_system_profile(profile_name)
        runtime_token = self._runtime_token()
        entities = []
        entity_states = {}
        launch_actions = {}
        node_entities = {}
        active_parameter_file = resolve_ros_params_file(profile_name)

        for entity in profile.entities:
            entity_states[entity.entity_id] = EntityRuntimeState(entity_id=entity.entity_id)
            managed_node = getattr(entity, "managed_node", None)
            if managed_node is not None:
                namespace = "/" + managed_node.node_namespace.strip("/")
                node_entities[f"{namespace.rstrip('/')}/{managed_node.node_name}"] = entity.entity_id

            # The entity's process environment, added to a copy of the
            # daemon's: SetEnvironmentVariable would set the daemon's own
            # os.environ while the launch runs, and a process the daemon
            # starts meanwhile (the flight recorder) would inherit it.
            environment = {
                "III_SYSTEM_PROFILE": profile_name,
                "III_SYSTEM_PARAMETER_FILE": active_parameter_file,
                # Each line reaches the flight's log at once (a pipe is
                # block buffered); C/C++ output: stdbuf (system_spec).
                "PYTHONUNBUFFERED": "1",
                # Every process of the entity, the wrapped one included: the
                # post-shutdown sweep finds what nothing tracks any more.
                **process_sweep.supervised_environment(runtime_token, entity.entity_id),
            }
            target_action = entity.launch_factory(profile_name, environment=environment)
            launch_actions[entity.entity_id] = target_action
            action = GroupAction([target_action])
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

        # Swapped in whole: status readers never see a half-built map.
        self._launch_actions = launch_actions
        self._restart_policies = {
            entity.entity_id: getattr(entity, "restart_policy", DEFAULT_RESTART_POLICY) for entity in profile.entities
        }
        self._node_entities = node_entities
        self._process_health = {}
        self.recovery.reset()
        lock = getattr(self, "_lock", None)
        if lock is None:
            self._entity_states = entity_states
        else:
            with lock:
                self._entity_states = entity_states
        return LaunchDescription(entities)

    def _build_services(self, profile_name: str) -> None:
        profile = get_system_profile(profile_name)
        # One identity per boot, the same for every start of a service in it
        # (III_SYSTEM_BOOT_ID): the configuration server tells its first start
        # in a new boot, where every node process reads the active set anew,
        # from an automatic restart within the boot.
        self._boot_id = uuid.uuid4().hex
        services = dict(getattr(self, "_service_runtimes", {}) or {})
        for service in profile.services:
            service_id = service.service_id
            services[service_id] = ServiceProcess(
                service,
                profile_name,
                self._node,
                lambda text, service_id=service_id: self._write_entity_log(service_id, text),
                environment={
                    BOOT_ID_ENV: self._boot_id,
                    **process_sweep.supervised_environment(self._runtime_token(), service_id),
                },
                on_event=self._service_event,
            )
        # Swapped in whole: status readers never iterate a growing map.
        self._service_runtimes = services

    def _service_event(self, name: str, fields: dict) -> None:
        """A service's exit, automatic restart, recovery or giving up: the open
        flight's timeline and the daemon's journal."""
        self._flight_event(name, **fields)
        service_id = fields.get("node", "")
        if name == "node_stopped":
            daemon_log("warn", f"service {service_id} went down: {fields.get('reason')}"
                       + (f"; restarting in {fields['restart_in_s']} s" if fields.get("restart_in_s") is not None else ""))
        elif name == "node_started":
            daemon_log("warn", f"service {service_id} {fields.get('reason')} (pid {fields.get('pid')}, automatic "
                       f"restart {fields.get('attempt')} of {fields.get('max_attempts')} in a row)")
        elif name == "node_recovered":
            daemon_log("info", f"service {service_id} recovered: ready again after {fields.get('reason')}")
        elif name == "recovery_failed":
            daemon_log("error", f"service {service_id}: {fields.get('detail')} ({fields.get('reason')})")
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
        progress = self._progress
        for service_id in sorted(self._boot_service_ids()):
            service = self._service_runtimes[service_id]
            progress.step(f"service:{service_id}", service_label(service_id), "running", "starting its process",
                          entity=service_id)
            result = service.start()
            results[service_id] = result
            if result.get("success") and not result.get("already_running"):
                self._flight_event("node_started", node=service_id, reason=reason)
                progress.step(f"service:{service_id}", None, "running", f"process started (pid {result.get('pid')})")
            elif result.get("success"):
                progress.step(f"service:{service_id}", None, "running", f"already running (pid {result.get('pid')})")
            else:
                LOGGER.warning(f"boot entity {service_id} did not start: {result.get('error')}")
                progress.step(f"service:{service_id}", None, "failed",
                              f"its process did not start: {result.get('error')}")
        return results

    def _act_on_boot_services(self, service_ids: list[str], action: str, *, reason: str) -> dict:
        """Start, stop or restart boot-level entities named in --select-nodes."""
        results = {}
        progress = self._progress
        words = {"start": ("starting", "started"), "stop": ("stopping", "stopped"), "restart": ("restarting", "restarted")}
        for service_id in service_ids:
            service = self._service_runtimes[service_id]
            doing, done = words.get(action, (action, action))
            progress.step(f"service:{service_id}", service_label(service_id), "running", doing, entity=service_id)
            result = getattr(service, action)()
            results[service_id] = result
            if not result.get("success"):
                progress.step(f"service:{service_id}", None, "failed", f"{action} failed: {result.get('error')}")
            elif action == "stop":
                progress.step(f"service:{service_id}", None, "done",
                              "already stopped" if result.get("already_stopped") else done)
            else:
                progress.step(f"service:{service_id}", None, "done",
                              f"{'already running' if result.get('already_running') else done} (pid {result.get('pid')})")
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
            LOGGER.warning(f"flight data {method} failed: {exc}")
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
                # Wanted active: the daemon configures and activates the new
                # process now (its exit already scheduled the attempt).
                self._fault(entity_id, f"process respawned (pid {event.pid})", FAULT_PROCESS, due_now=True)
            self.publish_health_status()
            return None

        return callback

    # -- automatic recovery (recovery.py) -------------------------------------------

    @property
    def recovery(self) -> RecoveryTracker:
        tracker = getattr(self, "_recovery", None)
        if tracker is None:
            tracker = self._recovery = RecoveryTracker()
        return tracker

    def _restart_policy(self, entity_id: str):
        return (getattr(self, "_restart_policies", None) or {}).get(entity_id, DEFAULT_RESTART_POLICY)

    def _report_recovery(self, event: dict | None) -> None:
        """A recovery event: the open flight's timeline, the entity's log and the daemon's journal."""
        if not event:
            return
        fields = dict(event)
        name = fields.pop("event")
        entity_id = fields.get("node", "")
        level = "info"
        if name == "recovery_scheduled":
            level = "warn"
            text = (f"{entity_id} is down ({fields.get('reason')}); automatic recovery attempt "
                    f"{fields.get('attempt')} of {fields.get('max_attempts')} in {fields.get('delay_s')} s")
            if fields.get("previous_error"):
                text += f" (the previous attempt failed: {fields['previous_error']})"
        elif name == "recovery_attempt":
            level = "warn"
            text = (f"{entity_id}: automatic recovery attempt {fields.get('attempt')} of "
                    f"{fields.get('max_attempts')} ({fields.get('reason')})")
        elif name == "node_recovered":
            text = (f"{entity_id} recovered by automatic attempt {fields.get('attempt')} after "
                    f"{fields.get('down_s')} s down ({fields.get('reason')})")
        else:
            level = "error"
            text = (f"{entity_id} stays down: automatic recovery gave up after {fields.get('attempts')} "
                    f"attempts ({fields.get('reason')}; {fields.get('last_result')}); restart it with "
                    f"`iii system restart --select-nodes {entity_id}`")
        daemon_log(level, text)
        self._write_entity_log(entity_id, f"[system_manager] {level.upper()}: {text}\n")
        self._flight_event(name, **fields)

    @property
    def daemon_stopping(self) -> bool:
        """The system daemon is stopping (SIGTERM, ``begin_daemon_stop``)."""
        return bool(getattr(self, "_daemon_stopping", False))

    def begin_daemon_stop(self) -> None:
        """The daemon got SIGTERM: from now on an exit is its own stop.

        Called first, before anything is stopped: no unexpected-exit handling,
        no automatic recovery or restart (entities and boot-level services);
        exits are ``node_stopped`` with reason ``daemon stop``.
        """
        self._daemon_stopping = True
        for service in list((getattr(self, "_service_runtimes", None) or {}).values()):
            begin = getattr(service, "begin_daemon_stop", None)
            if callable(begin):
                try:
                    begin()
                except Exception as exc:  # pragma: no cover - defensive runtime path
                    LOGGER.warning("marking a service for the daemon stop failed: %s", exc)

    def _fault(self, entity_id: str, reason: str, specificity: int, *, due_now: bool = False) -> None:
        """An entity wanted active went down on its own."""
        if self.daemon_stopping:
            return
        event = self.recovery.fault(
            entity_id, reason, specificity=specificity, policy=self._restart_policy(entity_id), due_now=due_now
        )
        self._report_recovery(event)

    def _reset_recovery(self, entity_ids=None) -> None:
        """The operator acted on these entities (all when None): no automatic recovery is left for them."""
        self.recovery.reset(list(entity_ids) if entity_ids else None)
        self._update_respawn_delays()

    def _set_respawn_delay(self, entity_id: str, delay: float) -> None:
        """Launch's delay before the next respawn of the entity's process (Jazzy keeps it private)."""
        action = (getattr(self, "_launch_actions", None) or {}).get(entity_id)
        attribute = "_ExecuteLocal__respawn_delay"
        if action is None or not hasattr(action, attribute):
            return
        if getattr(action, attribute) != delay:
            setattr(action, attribute, float(delay))

    def _update_respawn_delays(self) -> None:
        tracker = self.recovery
        for entity_id in list((getattr(self, "_launch_actions", None) or {})):
            self._set_respawn_delay(entity_id, tracker.respawn_delay(entity_id, self._restart_policy(entity_id)))

    def recovery_due(self) -> list[str]:
        """Entities whose next recovery attempt is due (the daemon runs them when idle)."""
        if not getattr(self, "_booted", False) or getattr(self, "_supervisor", None) is None or self.daemon_stopping:
            return []
        return self.recovery.due()

    def recovery_status(self) -> dict:
        """``{entity: {state, reason, detail, attempt, max_attempts, ...}}`` (``status`` and ``runtime_snapshot``)."""
        if not getattr(self, "_booted", False):
            return {}
        return self.recovery.snapshot()

    def next_recovery_attempt(self, entity_id: str) -> tuple[int, int, str]:
        """(attempt, max attempts, reason) of the entity's pending attempt, for the operation's title."""
        entry = self.recovery.snapshot().get(entity_id) or {}
        return (
            int(entry.get("next_attempt") or entry.get("attempt", 0) + 1),
            int(entry.get("max_attempts") or self._restart_policy(entity_id).max_attempts),
            str(entry.get("reason") or ""),
        )

    def _on_process_health(self, message) -> None:
        """A wrapper's process health (``/supervision/process_health``): why it deactivated itself."""
        entity_id = (getattr(self, "_node_entities", None) or {}).get(str(getattr(message, "name", "")))
        if entity_id is None:
            return
        values = {str(item.key): str(item.value) for item in getattr(message, "values", [])}
        level = getattr(message, "level", None)
        ok = level == getattr(DiagnosticStatus, "OK", 0)
        stopped = level == getattr(DiagnosticStatus, "STALE", 3)
        reason = str(getattr(message, "message", "") or "")
        with self._lock:
            state = self._entity_states.get(entity_id)
            booted = getattr(self, "_booted", False)
            wanted = bool(booted and state is not None and state.desired_active and state.alive)
            wrapper_pid = values.get("wrapper_pid")
            # A sample of an earlier wrapper process (transient local) is history.
            current = state is not None and (not wrapper_pid or str(state.pid) == wrapper_pid)
        if not current:
            return
        self.__dict__.setdefault("_process_health", {})[entity_id] = {
            "ok": ok, "reason": reason, "kind": values.get("kind", ""), "at": time.time(),
            # The wrapped process group while it runs (start_new_session: pgid == pid).
            "process_pid": (values.get("process_pid") or None) if ok else None,
        }
        if ok or stopped or not wanted:
            self.publish_health_status()
            return
        self._write_entity_log(entity_id, f"[system_manager] its wrapper deactivated it: {reason}\n")
        self._fault(entity_id, reason, FAULT_HEALTH)
        self.publish_health_status()

    def _kill_orphaned_process_group(self, entity_id: str) -> None:
        """A wrapper that died (SIGKILL, crash) leaves its wrapped process group
        running; its respawn would start a second one. Kill the group it last
        reported running."""
        health = (getattr(self, "_process_health", None) or {}).get(entity_id) or {}
        pgid = health.get("process_pid")
        if not health.get("ok") or not pgid:
            return
        health["process_pid"] = None
        try:
            os.killpg(int(pgid), signal.SIGKILL)
        except (ProcessLookupError, PermissionError, ValueError):  # silent: the process is already gone
            return
        message = f"its wrapper exited; killed the process group {pgid} it left running"
        daemon_log("warn", f"{entity_id}: {message}")
        self._write_entity_log(entity_id, f"[system_manager] {message}\n")

    def _foreign_runtimes(self) -> int:
        """Other III system managers visible in this ROS graph.

        SIM 2026-12-10: several runtimes shared ROS domain 0; the supervisor of
        one sent configure to the identically named ACTIVE wrappers of another
        (rclpy's exception ended them, their wrapped launches outlived them) and
        each runtime's transition events updated the other's cached states.
        """
        node = getattr(self, "_node", None)
        if node is None:
            return 0
        try:
            names = node.get_node_names_and_namespaces()
        except Exception:  # silent: an unreadable graph is not a finding
            return 0
        managers = sum(1 for name, namespace in names
                       if name == "system_manager" and namespace.rstrip("/") == "/supervision")
        return max(0, managers - 1)

    def _report_foreign_runtimes(self, progress) -> int:
        """Report another runtime in this ROS graph loudly (the boot goes on)."""
        foreign = self._foreign_runtimes()
        if not foreign:
            return 0
        domain = os.environ.get("ROS_DOMAIN_ID") or "0"
        message = (
            f"{foreign} other III runtime(s) share ROS domain {domain}: their lifecycle requests "
            "reach this runtime's nodes; give each runtime its own ROS_DOMAIN_ID"
        )
        daemon_log("error", message)
        self._flight_event("foreign_runtime", ros_domain_id=domain, count=foreign)
        progress.step("isolation", "Check that no other III runtime shares the ROS graph", "failed", message)
        return foreign

    def _sweep_processes_left_by_wrapper(self, entity_id: str, wrapper_pid: int) -> None:
        """A wrapper that died left its wrapped processes (their own session)
        running, reported or not: end every process it started (marker
        III_SUPERVISED_WRAPPER_PID) before the respawn starts another set."""
        token = getattr(self, "_supervised_token", None)
        if not token or not wrapper_pid:
            return

        def run() -> None:
            result = process_sweep.sweep(token, entity_id=entity_id, wrapper_pid=wrapper_pid)
            if not result["leftovers"]:
                return
            message = (
                f"its wrapper (pid {wrapper_pid}) exited; ended the processes it left running: "
                f"{process_sweep.describe(result['leftovers'])}"
                + (f"; STILL RUNNING after SIGKILL: {process_sweep.describe(result['survivors'])}"
                   if result["survivors"] else "")
            )
            daemon_log("warn", f"{entity_id}: {message}")
            self._write_entity_log(entity_id, f"[system_manager] {message}\n")

        # The launch's exit handler runs on the event loop: never wait there.
        Thread(target=run, name=f"sweep-{entity_id}", daemon=True).start()

    def _sweep_leftover_processes(self, when: str) -> dict:
        """End every process of this runtime that is still running and report
        each one loudly. ``when``: "after the shutdown" or "before the boot"."""
        token = getattr(self, "_supervised_token", None)
        if not token:
            return {"leftovers": [], "survivors": []}
        result = process_sweep.sweep(token)
        if result["leftovers"]:
            message = (
                f"{len(result['leftovers'])} III process(es) still running {when}; ended them: "
                f"{process_sweep.describe(result['leftovers'])}"
            )
            daemon_log("error", message)
            if result["survivors"]:
                daemon_log("error", "still running after SIGKILL: " + process_sweep.describe(result["survivors"]))
            for entity_id in sorted({item["entity"] for item in result["leftovers"]}):
                self._write_entity_log(entity_id, f"[system_manager] process(es) left running {when} were ended\n")
            self._flight_event(
                "processes_left_running",
                when=when,
                processes=[{k: item[k] for k in ("entity", "pid", "command")} for item in result["leftovers"]],
                survivors=[item["pid"] for item in result["survivors"]],
            )
        return result

    def run_recovery_attempt(self, entity_id: str) -> dict:
        """One automatic recovery attempt (the daemon runs it as a ``recover`` operation).

        Waits for the entity's process (launch respawns it) and its lifecycle
        services, brings it up with its dependencies without bringing down
        the nodes depending on it (they kept running), then verifies it is
        ACTIVE and its process alive.
        """
        progress = self._progress
        tracker = self.recovery
        begun = tracker.begin_attempt(entity_id)
        if begun is None:
            return {"success": True, "entity": entity_id, "skipped": "no recovery attempt is pending"}
        self._report_recovery(begun)
        attempt = begun["attempt"]
        progress.phase(f"Recover {entity_id}", operation="bringup", final_transition="active")
        progress.step("fault", "Why it went down", "done", begun["reason"], entity=entity_id)
        error = None
        try:
            with self._lock:
                state = self._entity_states.get(entity_id)
                wanted = bool(self._booted and state is not None and state.desired_active)
            if not wanted:
                tracker.reset([entity_id])
                progress.step("fault", None, "skipped", "no longer wanted active (stopped meanwhile)")
                return {"success": True, "entity": entity_id, "skipped": "no longer wanted active"}
            error = self._recover_entity(entity_id)
        except Exception as exc:  # pragma: no cover - defensive runtime path
            LOGGER.exception("automatic recovery attempt of %s failed", entity_id)
            error = f"{type(exc).__name__}: {exc}"
        if error is None:
            event = tracker.attempt_succeeded(entity_id)
            self._report_recovery(event)
            progress.step("verify", "Verify the node", "done", f"{entity_id} is ACTIVE again")
            result = {"success": True, "entity": entity_id, "attempt": attempt}
        else:
            event = tracker.attempt_failed(entity_id, error)
            self._report_recovery(event)
            progress.step("verify", "Verify the node", "failed", error)
            if event and event.get("event") == "recovery_failed":
                progress.warn(f"{entity_id}: automatic recovery gave up after {event.get('attempts')} attempts")
            result = {"success": False, "entity": entity_id, "attempt": attempt, "error": error}
        self._update_respawn_delays()
        return self._return_with_health(result)

    def _recover_entity(self, entity_id: str) -> str | None:
        """Bring the entity back; None when it is ACTIVE with a live process, else why not."""
        progress = self._progress
        progress.step("process", "Its process", "running", "waiting for its process", entity=entity_id)
        deadline = time.monotonic() + self._restart_policy(entity_id).max_delay_sec + RECOVERY_PROCESS_WAIT_S
        while True:
            with self._lock:
                state = self._entity_states.get(entity_id)
                alive, pid = bool(state and state.alive), (state.pid if state else None)
                wanted = bool(state and state.desired_active)
            if alive or not wanted or time.monotonic() >= deadline:
                break
            time.sleep(0.2)
        if not wanted:
            progress.step("process", None, "skipped", "no longer wanted active")
            return "stopped by the operator meanwhile"
        if not alive:
            progress.step("process", None, "failed", "its process did not come back")
            return "its process did not come back"
        progress.step("process", None, "done", f"pid {pid}")
        ready, missing = self._wait_for_lifecycle_nodes([entity_id], timeout_sec=RECOVERY_LIFECYCLE_WAIT_S)
        if not ready:
            return f"its lifecycle services did not answer within {RECOVERY_LIFECYCLE_WAIT_S:.0f} s"
        self._declare_node_steps([entity_id])
        assert self._supervisor is not None
        # Act on the node's state now, not on the observation that scheduled
        # the attempt: SIM 2026-12-10, a get_state answer "unconfigured" for
        # an ACTIVE maneuver_controller made attempts send configure to ACTIVE
        # nodes, and an rclpy wrapper ended on the refused transition, a
        # cascade through the whole graph.
        refresh = getattr(self._supervisor, "refresh_node_state", None)
        current = refresh(entity_id) if callable(refresh) else None
        if getattr(current, "id", None) == State.PRIMARY_STATE_ACTIVE:
            health = (getattr(self, "_process_health", None) or {}).get(entity_id)
            if health is None or health.get("ok"):
                with self._lock:
                    state = self._entity_states.get(entity_id)
                    alive_now = bool(state and state.alive)
                if alive_now:
                    progress.step("verify", "Verify the node", "done", "ACTIVE when read again; nothing to do")
                    return None
        activation_started = time.time()
        # Its dependents kept running while it was down; bringing them down
        # for its bringup (as at boot) left them down: a crashed perception
        # node took mission_executor and maneuver_controller with it (HIL
        # 2026-10-05).
        success, _managed = self._supervisor.start(
            activate=True,
            select_nodes=[entity_id],
            ignore_dependencies=False,
            keep_dependents_active=True,
        )
        degraded = self.degraded_entities().get(entity_id)
        if degraded:
            return f"activation failed: {degraded.get('reason')}"
        if not success:
            return "its activation failed (its log has the cause)"
        with self._lock:
            state = self._entity_states.get(entity_id)
            alive_now = bool(state and state.alive)
        if not alive_now:
            return "its process exited during the activation"
        cached = {}
        cached_states = getattr(self._supervisor, "cached_node_states", None)
        if cached_states is not None:
            cached = cached_states()
        node_state = cached.get(entity_id)
        if node_state is not None and getattr(node_state, "id", None) not in (
            State.PRIMARY_STATE_ACTIVE, State.PRIMARY_STATE_UNKNOWN
        ):
            return f"{getattr(node_state, 'label', '') or 'not active'} after its activation"
        health = (getattr(self, "_process_health", None) or {}).get(entity_id)
        # Its wrapper went down again already (a report newer than this activation).
        if health is not None and not health.get("ok") and health.get("at", 0) > activation_started:
            return f"its wrapper reports: {health.get('reason')}"
        return None

    def _invalidate_lifecycle_state(self, entity_id: str) -> None:
        supervisor = getattr(self, "_supervisor", None)
        invalidate = getattr(supervisor, "invalidate_node_state", None)
        if invalidate is not None:
            invalidate(entity_id)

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
                wanted = booted and state.desired_active
            self._invalidate_lifecycle_state(entity_id)
            self._kill_orphaned_process_group(entity_id)
            self._sweep_processes_left_by_wrapper(entity_id, event.pid)
            # Within an operation that brings it up, the node failed.
            self._progress.entity_exited(entity_id, f"its process exited (return code {event.returncode})")
            if booted and self.daemon_stopping:
                # Exited during the daemon's stop: its stop, not a crash (no recovery).
                self._flight_event(
                    "node_stopped", node=entity_id, reason=f"daemon stop (return code {event.returncode})"
                )
                return None
            if booted:
                self._flight_event(
                    "node_stopped", node=entity_id, reason=f"process exited (return code {event.returncode})"
                )
            if wanted:
                # Launch respawns it; the attempt activates the new process.
                self._fault(entity_id, f"process {ManagedProcess.exit_text(event.returncode)}", FAULT_PROCESS)
                self._set_respawn_delay(
                    entity_id, self.recovery.respawn_delay(entity_id, self._restart_policy(entity_id))
                )
            self.publish_health_status()
            return None

        return callback

    async def boot(self, profile_name: str, *, reason: str | None = None) -> dict:
        """Launch the profile's entities; flight data opens a flight (III boot).

        Runs on the daemon's event loop (the launch service runs there) and
        never blocks it or holds the state lock across slow work: opening the
        flight, building the launch graph and the supervisor run in a worker
        thread, so ``runtime_status`` and the launch's own process callbacks
        are answered throughout (2026-12-08: ``runtime_status`` timed out
        after 2 s during every boot because this held the lock). The boot then
        waits up to ``III_SYSTEM_BOOT_SETTLE_SEC`` for the node processes to
        start and the boot-level entities to be ready and reports each.

        ``reason`` is kept for callers; flights record their own start reason.
        """
        del reason
        self._ensure_ros_runtime()
        progress = self._progress
        progress.phase("Boot")
        with self._lock:
            if self._booted:
                if self._profile_name != profile_name:
                    raise RuntimeError(
                        f"System is already booted with profile {self._profile_name}; "
                        f"shut it down before booting profile {profile_name}."
                    )
                already = True
            else:
                already = False
                profile = get_system_profile(profile_name)
                previous_profile = self._profile_name
                self._profile_name = profile.name
                self._launch_generation += 1
                generation = self._launch_generation
        if already:
            progress.step("booted", "III", "done", f"already booted with profile {profile_name}")
            progress.result(f"III was already booted ({profile_name}).")
            return {
                "booted": True,
                "profile": self._profile_name,
                "tmux": self.tmux_session_spec(),
                **self._log_location(),
            }

        # The flight opens before anything is launched, so every node's
        # output lands in it.
        progress.step("flight", "Open the flight record", "running")
        await self._in_thread_reporting("flight", self._flight_call, "on_boot", profile.name)
        flight = self._flight_call("open_flight")
        progress.step("flight", None, "done", f"flight {flight[0]}" if flight else "no flight data in this daemon")
        # Everything that can fail comes before the launch runs, so a failed
        # boot leaves nothing behind and can be tried again (the daemon's
        # auto-boot retries).
        self._report_foreign_runtimes(progress)
        progress.step("leftovers", "Check that nothing of an earlier run is left", "running")
        self._runtime_token()
        leftovers = await asyncio.to_thread(self._sweep_leftover_processes, "before the boot")
        progress.step("leftovers", None, "done",
                      f"ended {len(leftovers['leftovers'])} leftover process(es)" if leftovers["leftovers"]
                      else "nothing left")
        progress.step("prepare", "Prepare the launch graph and the supervisor", "running")
        supervisor = None
        try:
            launch_description, supervisor = await self._in_thread_reporting(
                "prepare", self._prepare_boot, profile.name, generation
            )
            launch_service = LaunchService()
            launch_service.include_launch_description(launch_description)
            loop = asyncio.get_running_loop()
        except BaseException as exc:
            with self._lock:
                self._discard_partial_boot(supervisor, previous_profile)
            progress.step("prepare", None, "failed", f"{type(exc).__name__}: {exc}")
            raise
        with self._lock:
            self._launch_service = launch_service
            self._launch_task = loop.create_task(launch_service.run_async())
            self._supervisor = supervisor
            self._supervisor.state_change_callback = self._on_lifecycle_state_observed
            self._supervisor.state_sweep_callback = self._report_lifecycle_drift
            self._supervisor.transition_observer = self._on_transition
            self._reported_drift = set()
            self._booted = True
            entity_ids = sorted(self._entity_states)
        progress.step("prepare", None, "done",
                      f"{len(entity_ids)} node processes, {len(self._service_runtimes)} services")
        self._start_health_timer()

        # Boot-level entities (the DDS agent, the arming authority) run from
        # now until the shutdown; start, stop and restart leave them alone.
        boot_services = await asyncio.to_thread(self._start_boot_services, reason="system boot")
        await self._settle_boot(entity_ids, generation)

        return self._return_with_health({
            "booted": True,
            "profile": self._profile_name,
            "tmux": self.tmux_session_spec(),
            "boot_entities": boot_services,
            **self._log_location(),
        })

    async def _in_thread_reporting(self, step_key: str, function, *args):
        """Run ``function`` in a worker thread; a step still running says so every few seconds.

        The progress stream (and a client following it) sees a long step move
        (``running for 12 s``) instead of a silent daemon.
        """
        progress = self._progress
        task = asyncio.ensure_future(asyncio.to_thread(function, *args))
        started = time.monotonic()
        while True:
            done, _pending = await asyncio.wait({task}, timeout=STEP_HEARTBEAT_S)
            if done:
                return task.result()
            progress.step(step_key, None, "running", f"running for {time.monotonic() - started:.0f} s",
                          only_if=("running",))

    def _prepare_boot(self, profile_name: str, generation: int):
        """The launch graph, the services and the supervisor of a boot (a worker thread)."""
        with ros_params_file_memo():
            launch_description = self._build_launch_description(profile_name, generation)
            self._build_services(profile_name)
        supervisor = Supervisor(
            get_system_profile(profile_name).build_supervision_config(),
            monitor_node_states=False,
            node=self._node,
        )
        return launch_description, supervisor

    async def _settle_boot(self, entity_ids: list[str], generation: int) -> None:
        """Wait (bounded) for the node processes and the boot-level entities; report each.

        Never fails the boot: a process that has not started or a boot-level
        entity that is not ready yet is ``waiting`` (``iii system start`` waits
        for them); one that exited is ``failed``.
        """
        progress = self._progress
        deadline = time.monotonic() + boot_settle_seconds()
        boot_ids = sorted(self._boot_service_ids())
        total = len(entity_ids)
        if total:
            progress.step("processes", "Start the node processes", "running", f"0 of {total} started")
        last_started = -1
        while True:
            with self._lock:
                states = {key: self._entity_states.get(key) for key in entity_ids}
            started = [key for key, state in states.items() if state is not None and state.start_count > 0
                       and state.generation == generation]
            exited = [key for key, state in states.items() if state is not None and state.exit_count > 0
                      and not state.alive]
            if total and len(started) != last_started and not exited:
                last_started = len(started)
                progress.step("processes", None, "running", f"{len(started)} of {total} started")
            service_states = {
                service_id: self._report_service(service_id, self._service_runtimes[service_id], final=False)
                for service_id in boot_ids
                if service_id in getattr(self, "_service_runtimes", {})
            }
            processes_settled = len(started) == total
            # An exited one is restarted automatically: wait for it until the deadline.
            services_settled = all(state in ("ready", "stopped") for state in service_states.values())
            now = time.monotonic()
            if (processes_settled and services_settled) or now >= deadline:
                break
            await asyncio.sleep(0.25)
        if total:
            if exited:
                progress.step("processes", None, "failed",
                              f"{len(started)} of {total} started; exited: {', '.join(sorted(exited))}")
            elif len(started) == total:
                progress.step("processes", None, "done", f"all {total} started")
            else:
                missing = sorted(set(entity_ids) - set(started))
                progress.step("processes", None, "waiting",
                              f"{len(started)} of {total} started; still starting: {', '.join(missing)}")
        for service_id in boot_ids:
            service = getattr(self, "_service_runtimes", {}).get(service_id)
            if service is not None:
                self._report_service(service_id, service, final=True, still_coming_up="waiting")
        waiting = [step for step in progress.steps().values() if step.get("state") == "waiting"]
        if waiting:
            progress.warn(
                "Still coming up after the boot: "
                + "; ".join(f"{step['label']} ({step.get('detail') or 'starting'})" for step in waiting)
                + ". iii system start waits for them."
            )

    def _discard_partial_boot(self, supervisor, previous_profile: str | None) -> None:
        """Undo what a failed boot built before its launch ran (lock held)."""
        for service in getattr(self, "_service_runtimes", {}).values():
            try:
                service.destroy()
            except Exception as exc:  # pragma: no cover - defensive cleanup
                LOGGER.warning(f"discarding a service of the failed boot failed: {exc}")
        self._service_runtimes = {}
        if supervisor is not None:
            try:
                supervisor.destroy()
            except Exception as exc:  # pragma: no cover - defensive cleanup
                LOGGER.warning(f"discarding the supervisor of the failed boot failed: {exc}")
        self._profile_name = previous_profile

    def _require_booted(self) -> None:
        if not self._booted or self._supervisor is None:
            raise RuntimeError("System is not booted.")

    @staticmethod
    def _state_fields(snapshot) -> dict:
        """A service snapshot's honest state (``state``, ``state_detail``) for a reply."""
        state = getattr(snapshot, "state", None)
        if state is None:
            return {}
        return {"state": state, "state_detail": getattr(snapshot, "state_detail", None)}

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
                # ready | starting | not_ready | stopped | exited: only the last two are failures.
                "state": getattr(snapshot, "state", None)
                or ("ready" if snapshot.ready else "starting" if snapshot.alive else "stopped"),
                "state_detail": getattr(snapshot, "state_detail", None),
                # The service's own status (the pose relay: forwarding or not calibrated).
                "detail": getattr(snapshot, "status_detail", None),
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
                    with self._watching_service(service_id, service):
                        service.wait_while_starting()
                    self._report_service(service_id, service, final=True)
        required_service_ids -= boot_service_ids

        started = {}
        progress = self._progress
        for service_id in sorted(required_service_ids):
            service = self._service_runtimes.get(service_id)
            if service is None:
                started[service_id] = {"success": False, "error": f"Unknown service: {service_id}"}
                progress.step(f"service:{service_id}", service_id, "failed", "unknown service", entity=service_id)
                continue

            progress.step(f"service:{service_id}", service_label(service_id), "running", "starting its process",
                          entity=service_id)
            start_result = service.start()
            if not start_result.get("success", True):
                progress.step(f"service:{service_id}", None, "failed",
                              f"its process did not start: {start_result.get('error')}")
            elif wait_ready:
                with self._watching_service(service_id, service):
                    service.wait_ready(service.spec.ready_timeout_sec)
                self._report_service(service_id, service, final=True)
            else:
                # Waited for later (_wait_for_service_blocks) with the nodes it blocks.
                self._report_service(service_id, service, final=False)
            snapshot = service.snapshot()
            started[service_id] = {
                **start_result,
                "alive": snapshot.alive,
                "ready": snapshot.ready,
                "reason": snapshot.ready_reason,
                **self._state_fields(snapshot),
            }

        return started

    def _wait_for_service_blocks(self, blocked_nodes: dict[str, dict[str, str]], service_results: dict) -> dict:
        service_ids = {
            service_id
            for service_errors in blocked_nodes.values()
            for service_id in service_errors
            if service_id in getattr(self, "_service_runtimes", {})
        }
        progress = self._progress
        for service_id in sorted(service_ids):
            service = self._service_runtimes[service_id]
            boot_level = service_id in self._boot_service_ids()
            if boot_level and not service.snapshot().alive:
                # Stopped by hand ('iii system service stop'): nothing to wait for.
                existing = service_results.get(service_id, {})
                reason = (f"boot entity {service_id} is not running; start it with "
                          f"'iii system service start {service_id}'")
                service_results[service_id] = {
                    **existing,
                    "alive": False,
                    "ready": False,
                    "reason": reason,
                }
                progress.step(f"service:{service_id}", service_label(service_id), "failed", reason,
                              entity=service_id)
                continue
            with self._watching_service(service_id, service):
                service.wait_ready(service.spec.ready_timeout_sec)
            snapshot = service.snapshot()
            if snapshot.alive and not snapshot.ready and not boot_level:
                progress.step(f"service:{service_id}", service_label(service_id), "running",
                              f"not ready within {service.spec.ready_timeout_sec:.0f} s "
                              f"({snapshot.ready_reason}); restarting it once", entity=service_id)
                restart_result = service.restart()
                with self._watching_service(service_id, service):
                    service.wait_ready(service.spec.ready_timeout_sec)
                snapshot = service.snapshot()
                service_results.setdefault(service_id, {})["readiness_restart"] = restart_result
            self._report_service(service_id, service, final=True)
            existing = service_results.get(service_id, {})
            service_results[service_id] = {
                **existing,
                "alive": snapshot.alive,
                "ready": snapshot.ready,
                "reason": snapshot.ready_reason,
                **self._state_fields(snapshot),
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

    def _wait_for_lifecycle_nodes(self, node_keys: list[str], timeout_sec: float = 15.0,
                                  on_wait=None) -> tuple[bool, list[str]]:
        assert self._supervisor is not None
        if on_wait is not None:
            try:
                return self._supervisor.wait_for_managed_nodes(
                    node_keys=node_keys, timeout_sec=timeout_sec, on_wait=on_wait
                )
            except TypeError:  # silent: not a valid value; the fallback stands in
                pass
        try:
            return self._supervisor.wait_for_managed_nodes(node_keys=node_keys, timeout_sec=timeout_sec)
        except TypeError:  # silent: not a valid value; the fallback stands in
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
                "the daemon recovers it automatically"
            )
            self._write_entity_log(entity_id, message + "\n")
            LOGGER.warning("%s", message.removeprefix("[system_manager] "))
            self._flight_event(
                "node_not_active", node=entity_id, state=details["state"], source=details["source"]
            )
            self._fault(entity_id, f"lifecycle state {details['reason']}", FAULT_DRIFT)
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
            return {}  # silent: a status read never fails; the fallback stands in
        down = self.recovery.down()
        with self._lock:
            # An entity in automatic recovery is reported with its recovery.
            wanted = {
                key for key, state in self._entity_states.items()
                if state.alive and state.desired_active and not state.recovery_in_progress and key not in down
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
        self, node_keys: list[str], timeout_sec: float, *, early: bool = False
    ) -> tuple[bool, list[str]]:
        """Like _wait_for_lifecycle_nodes, but an optional entity that never
        offers its lifecycle services does not fail the wait: the bringup
        records it as degraded."""
        progress = self._progress
        count = (len(node_keys) if node_keys else len(self.managed_node_ids())) if progress else 0
        # ``early``: the nodes no service blocks, started while the services
        # come up; not answering yet is retried after them, no failure.
        step_key = "lifecycle_services_early" if early else "lifecycle_services"
        label = "Node lifecycle services (nodes needing no service)" if early else "Node lifecycle services"
        progress.step(step_key, label, "running", f"waiting for {count} nodes to answer")
        reported = {"missing": None}

        def on_wait(missing: list[str]) -> None:
            if missing != reported["missing"]:
                reported["missing"] = list(missing)
                progress.step(step_key, None, "running",
                              f"{count - len(missing)} of {count} answer; waiting for: {', '.join(sorted(missing))}")

        ready, missing = self._wait_for_lifecycle_nodes(
            node_keys, timeout_sec=timeout_sec, on_wait=on_wait if progress else None
        )
        if not ready and missing and set(missing) <= self._optional_node_ids():
            progress.step(step_key, None, "done",
                          f"all required nodes answer; optional nodes without an answer: {', '.join(sorted(missing))}")
            return True, []
        if ready:
            progress.step(step_key, None, "done", f"all {count} answer")
        elif early:
            progress.step(step_key, None, "skipped",
                          f"not all answer yet ({', '.join(sorted(missing))}); started with the rest once the "
                          "services are ready")
        else:
            progress.step(step_key, None, "failed",
                          f"no answer after {timeout_sec:.0f} s from: {', '.join(sorted(missing))}")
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
            return {}  # silent: a status read never fails; the fallback stands in

    def _degraded_and_drifted_entities(self) -> dict[str, dict[str, str]]:
        """degraded_entities() plus the optional entities that left ACTIVE since
        (in automatic recovery or not); the recovery's reason comes first."""
        degraded = self.degraded_entities()
        drift = self.lifecycle_drift()
        down = self.recovery_status()
        down = {key: entry for key, entry in down.items() if entry.get("state") in DOWN_STATES}
        if not drift and not down:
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
        for key, entry in down.items():
            if key in optional:
                degraded[key] = {"capability": capabilities.get(key) or "", "reason": entry["detail"],
                                 "recovery": entry["state"]}
        for key, details in drift.items():
            if key in optional and key not in degraded:
                degraded[key] = {"capability": capabilities.get(key) or "", "reason": details["reason"]}
        return degraded

    def start(self, *, activate: bool, select_nodes: list[str], include_dependencies: bool,
              phase: str = "Start") -> dict:
        """Start the stack; boot-level entities only when named in ``select_nodes``.

        ``phase`` names this start's steps in the lifecycle progress.
        """
        self._ensure_ros_runtime()
        self._require_booted()
        # The operator's start takes over from any automatic recovery.
        self._reset_recovery(select_nodes)
        self._progress.phase(phase, operation="bringup", final_transition="active" if activate else "config")
        named_boot, rest = self._split_selection(select_nodes)
        if not named_boot:
            self._declare_start_nodes(select_nodes, include_dependencies)
            result = self._start_stack(
                activate=activate, select_nodes=select_nodes, include_dependencies=include_dependencies
            )
            self._verify_started(result, activate=activate)
            return result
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
        self._declare_start_nodes(rest, include_dependencies)
        result = self._start_stack(activate=activate, select_nodes=rest, include_dependencies=include_dependencies)
        self._verify_started(result, activate=activate)
        result["services"] = {**(result.get("services") or {}), **boot_results}
        result["success"] = bool(result.get("success")) and boot_ok
        return result

    def _declare_start_nodes(self, select_nodes: list[str], include_dependencies: bool) -> None:
        """The nodes a start acts on, as pending steps (more appear as the supervisor reaches them)."""
        if not self._progress:
            return
        keys = list(select_nodes) or self.managed_node_ids()
        closure = getattr(getattr(self, "_supervisor", None), "_dependency_closure", None)
        if select_nodes and include_dependencies and closure is not None:
            try:
                keys = closure(list(select_nodes))
            except Exception:  # pragma: no cover - only the declaration
                pass  # silent: a status read never fails; the fallback stands in
        self._declare_node_steps(keys)

    def _verify_started(self, result: dict, *, activate: bool) -> None:
        """After a start: every node step says what the node really is.

        A node whose process exited, or that is not ACTIVE although its
        transitions succeeded, is failed; a degraded optional node is failed
        with its reason (the operation warns); a node a service blocked is
        failed with the service's reason.
        """
        progress = self._progress
        if not progress:
            return
        for key, services in sorted((result.get("blocked_nodes") or {}).items()):
            reasons = ", ".join(f"{service_id}: {reason}" for service_id, reason in sorted(services.items()))
            progress.step(key, key, "failed", f"blocked by {reasons}", entity=key)
        try:
            degraded = self.degraded_entities()
        except Exception:  # pragma: no cover - status must not fail
            degraded = {}
        for key, entry in sorted(degraded.items()):
            capability = entry.get("capability") or "its capability"
            progress.step(key, key, "failed", f"degraded (optional): {entry.get('reason')}", entity=key)
            progress.warn(f"{key} is degraded: missions needing {capability} are refused ({entry.get('reason')})")
        with self._lock:
            alive = {key: state.alive for key, state in self._entity_states.items()}
        cached = {}
        supervisor = getattr(self, "_supervisor", None)
        if activate and supervisor is not None and hasattr(supervisor, "cached_node_states"):
            try:
                cached = supervisor.cached_node_states()
            except Exception:  # pragma: no cover - status must not fail
                cached = {}
        steps = progress.steps()
        node_steps = {key: step for key, step in steps.items() if step.get("entity") == key and key in alive}
        for key, step in node_steps.items():
            if step.get("state") != "done":
                continue
            if not alive.get(key, True):
                progress.step(key, None, "failed", "its process is not running (it exited)")
                continue
            state = cached.get(key)
            if activate and state is not None and getattr(state, "id", None) not in (
                State.PRIMARY_STATE_ACTIVE, State.PRIMARY_STATE_UNKNOWN
            ):
                label = getattr(state, "label", "") or f"id={getattr(state, 'id', '?')}"
                progress.step(key, None, "failed", f"{label}, not active")
        steps = progress.steps()
        node_steps = {key: step for key, step in steps.items() if step.get("entity") == key and key in alive}
        if node_steps:
            done = sum(1 for step in node_steps.values() if step.get("state") == "done")
            failed = sorted(key for key, step in node_steps.items() if step.get("state") == "failed")
            target = "active" if activate else "configured"
            text = f"{done} of {len(node_steps)} nodes {target}"
            if failed:
                text += f"; failed: {', '.join(failed)}"
            # Only degraded optional nodes failed: the start succeeded with a warning.
            required_failed = [key for key in failed if key not in degraded]
            progress.step("verify", "Verify the nodes", "failed" if required_failed else "done", text)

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
                ready, missing_nodes = self._wait_for_required_lifecycle_nodes(
                    unblocked_nodes, timeout_sec=45.0, early=True
                )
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
        phase: str = "Stop",
    ) -> dict:
        """Stop managed nodes (and, for the whole system, its services).

        ``reason`` goes into the open flight's ``node_stopped`` events;
        ``phase`` names this stop's steps in the lifecycle progress.
        """
        self._ensure_ros_runtime()
        self._require_booted()
        # Stopped on purpose: nothing is recovered.
        self._reset_recovery(select_nodes)
        self._progress.phase(phase, operation="bringdown", final_transition="config" if cleanup else "active")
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
        self._declare_node_steps(desired_nodes)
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
            progress = self._progress
            for service_id, service in sorted(getattr(self, "_service_runtimes", {}).items()):
                if service_id in boot:
                    continue  # boot-level: stopped only by the shutdown or by name
                progress.step(f"service:{service_id}", service_label(service_id), "running", "stopping",
                              entity=service_id)
                service_results[service_id] = service.stop()
                already = isinstance(service_results[service_id], dict) and service_results[service_id].get(
                    "already_stopped")
                if isinstance(service_results[service_id], dict) and not already:
                    self._flight_event("node_stopped", node=service_id, reason=stop_reason)
                progress.step(f"service:{service_id}", None, "done", "was not running" if already else "stopped")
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

            boot_result = await self.boot(profile_name, reason="system restart")
            if not boot_result.get("booted"):
                return {
                    "success": False,
                    "shutdown": shutdown_result,
                    "boot": boot_result,
                    "error": "System boot failed during cold full restart.",
                }

            loop = asyncio.get_running_loop()
            start_timeout_sec = float(os.environ.get("III_SYSTEM_FULL_RESTART_START_TIMEOUT_SEC", "240"))
            start_deadline = time.monotonic() + start_timeout_sec
            start_attempts: list[dict] = []
            start_result: dict = {}
            while True:
                attempt = len(start_attempts) + 1
                start_phase = "Start" if attempt == 1 else f"Start (attempt {attempt})"
                start_result = await loop.run_in_executor(
                    None,
                    lambda: self.start(
                        activate=True,
                        select_nodes=[],
                        include_dependencies=include_dependencies,
                        phase=start_phase,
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
                # Still coming up (a service or a lifecycle service is late):
                # the next attempt follows; this one is no failure of the restart.
                self._progress.warn(
                    f"start attempt {attempt} did not complete ({error_text}); trying again "
                    f"until {start_timeout_sec:.0f} s after the boot"
                )
                # Never time.sleep here: the launch's callbacks run on this loop.
                await asyncio.sleep(2.0)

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

        # In worker threads: the launch's process callbacks run on this loop.
        stop_result = await asyncio.to_thread(
            self.stop,
            cleanup=cold,
            select_nodes=select_nodes,
            include_dependencies=include_dependencies,
            reason="system restart",
        )
        if not stop_result["success"]:
            return stop_result
        process_restart_result = {}
        if cold and select_nodes:
            self._progress.phase("Restart processes", expects_exits=True)
            process_restart_result = await self._restart_launch_processes(select_nodes)
            if not process_restart_result.get("success", True):
                return {
                    **stop_result,
                    "success": False,
                    "process_restart": process_restart_result,
                    "error": process_restart_result.get("error", "Failed to restart selected launch processes."),
                }
        started = await asyncio.to_thread(
            self.start,
            activate=True,
            select_nodes=select_nodes,
            include_dependencies=include_dependencies,
        )
        return started | ({"process_restart": process_restart_result} if process_restart_result else {})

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
        progress = self._progress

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
                progress.step(entity_id, entity_id, "skipped", "its process was not running", entity=entity_id)
                continue

            pending[entity_id] = old_pid
            progress.step(entity_id, entity_id, "running", f"process {old_pid} killed; waiting for the respawn",
                          entity=entity_id)
            try:
                os.kill(old_pid, signal.SIGKILL)
            except ProcessLookupError:  # silent: the process is already gone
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
                    progress.step(entity_id, None, "done", f"process {old_pid} replaced by {current_pid}")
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
            progress.step(entity_id, None, "failed", f"no new process within {timeout_sec:.0f} s")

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
        except (FileNotFoundError, ProcessLookupError):  # silent: the process is already gone
            return False
        except PermissionError:  # silent: absent or unreadable; the fallback stands in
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
            except ProcessLookupError:  # silent: the process is already gone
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
            except ProcessLookupError:  # silent: the process is already gone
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
        flight (``end_flight``; a restart keeps it).

        Its slow parts (the nodes' lifecycle shutdown, stopping the boot-level
        entities, closing the flight) run in worker threads: the launch's
        process callbacks run on this loop.
        """
        del reason
        self._ensure_ros_runtime()
        progress = self._progress
        progress.phase("Shut down", operation="shutdown", final_transition="shutdown", expects_exits=True)
        if not self._booted:
            if end_flight:
                # A flight a daemon start opened ends here too.
                self._flight_call("on_shutdown")
            progress.step("booted", "III", "done", "was not booted")
            return self._return_with_health({"success": True, "message": "System runtime is not booted."})

        assert self._supervisor is not None
        with self._lock:
            launch_entity_pids = {
                entity_id: state.pid
                for entity_id, state in self._entity_states.items()
                if state.generation == self._launch_generation and state.alive and state.pid is not None
            }
        self._declare_node_steps(select_nodes or self.managed_node_ids())
        self._set_desired_active(self.managed_node_ids(), False)
        self._reset_recovery()
        await asyncio.to_thread(
            self._supervisor.shutdown,
            select_nodes=select_nodes,
            ignore_dependencies=not include_dependencies,
        )
        progress.step("launch", "Stop the node processes", "running",
                      f"stopping {len(launch_entity_pids)} processes")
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
        if process_cleanup["success"]:
            forced = process_cleanup.get("forced_termination") or []
            progress.step("launch", None, "done",
                          f"all {len(launch_entity_pids)} ended"
                          + (f" (terminated: {', '.join(forced)})" if forced else ""))
        else:
            progress.step("launch", None, "failed",
                          "still running after SIGKILL: " + ", ".join(sorted(process_cleanup.get("survivors") or {})))
        if self._supervisor is not None:
            self._supervisor.destroy()
        services = dict(self._service_runtimes)
        for service_id in sorted(services):
            progress.step(f"service:{service_id}", service_label(service_id), "running", "stopping",
                          entity=service_id)
        for service_id, service in sorted(services.items()):
            await asyncio.to_thread(service.destroy)
            progress.step(f"service:{service_id}", None, "done", "stopped")
        progress.step("sweep", "Verify nothing III launched is left", "running")
        sweep_result = await asyncio.to_thread(self._sweep_leftover_processes, "after the shutdown")
        if sweep_result["survivors"]:
            progress.step("sweep", None, "failed",
                          "still running after SIGKILL: " + process_sweep.describe(sweep_result["survivors"]))
        elif sweep_result["leftovers"]:
            progress.step("sweep", None, "done",
                          f"ended {len(sweep_result['leftovers'])} leftover process(es): "
                          + process_sweep.describe(sweep_result["leftovers"]))
        else:
            progress.step("sweep", None, "done", "nothing left")
        self._stop_health_timer()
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
            progress.step("flight", "Close the flight record", "running")
            await self._in_thread_reporting("flight", self._flight_call, "on_shutdown")
            progress.step("flight", None, "done")
        result = {
            "success": bool(process_cleanup["success"]) and not sweep_result["survivors"],
            "process_cleanup": process_cleanup,
            "leftover_processes": sweep_result["leftovers"],
        }
        if not process_cleanup["success"] or sweep_result["survivors"]:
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
        # Read once: a shutdown may drop it meanwhile (status is answered beside it).
        supervisor = self._supervisor
        if self._booted and supervisor is not None:
            # Lifecycle operations verify and cache every resulting state.
            # Status is an operator polling path and must not synchronously
            # round-trip to every ROS lifecycle service. Process liveness and
            # recovery are reported separately below.
            # Transition events and the supervisor's periodic non-blocking
            # get_state sweep keep the cache current (a node that leaves a
            # state on its own is seen), without a round trip here.
            states = supervisor.cached_node_states()
            for key, state in states.items():
                managed_nodes[key] = state.label
        recovery = self.recovery_status()
        recovering = {
            key for key, entry in recovery.items() if entry.get("state") in (STATE_PENDING, STATE_RECOVERING)
        }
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
            # Entities that went down on their own: their automatic recovery
            # (pending, recovering, failed; recovered ones until they held).
            "recovery": recovery,
            "services": self._service_statuses(),
            "processes": {
                key: {
                    "alive": state.alive,
                    "start_count": state.start_count,
                    "exit_count": state.exit_count,
                    "desired_active": state.desired_active,
                    "recovery_in_progress": state.recovery_in_progress or key in recovering,
                    **self._process_health_fields(key),
                }
                for key, state in list(self._entity_states.items())
            },
        }

    def _process_health_fields(self, entity_id: str) -> dict:
        health = (getattr(self, "_process_health", None) or {}).get(entity_id)
        if not health:
            return {}
        return {"process_health": {
            "ok": health.get("ok"), "reason": health.get("reason"), "kind": health.get("kind"),
            "age_s": round(time.time() - float(health.get("at") or time.time()), 1),
        }}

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
        recovery = self.recovery_status() if booted else {}
        down = {key for key, entry in recovery.items() if entry.get("state") in DOWN_STATES}
        managed_nodes = {
            key: (
                "degraded"
                if key in degraded
                else "active"
                if state["alive"]
                and state["desired_active"]
                and not state["recovery_in_progress"]
                and key not in drifted
                and key not in down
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
            "recovery": recovery,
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
        recovery = status.get("recovery", {}) or {}
        subsystems = []
        # In this order: entities in automatic recovery (the most actionable),
        # failing services, degraded entities, then lifecycle drift.
        recovery_reasons = []
        service_reasons = []
        entity_reasons = []
        drift_reasons = []
        error = False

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
            if service_status.get("gave_up") or service_status.get("escalated"):
                # It gave up restarting itself, or (boot-level) keeps failing.
                error = True
                subsystem.status = SubsystemHealthStatus.STATUS_ERROR
                subsystem.degraded = True
                subsystem.ready = subsystem.ready and not service_status.get("gave_up")
                subsystem.reason = (
                    f"{service_status.get('state_detail') or subsystem.reason}; "
                    f"{service_status.get('consecutive_restarts')} automatic restarts in a row "
                    f"(last: {service_status.get('last_failure')})"
                )
            if subsystem.reason and subsystem.degraded:
                subsystem.degraded_reasons = [subsystem.reason]
                service_reasons.append(f"{service_id}: {subsystem.reason}")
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
            in_recovery = recovery.get(entity_id) or {}
            degraded_entity = degraded_entities.get(entity_id)
            if in_recovery.get("state") in DOWN_STATES:
                failed = in_recovery["state"] == STATE_FAILED
                error = error or failed
                subsystem.ready = False
                subsystem.degraded = True
                subsystem.status = (
                    SubsystemHealthStatus.STATUS_ERROR if failed else SubsystemHealthStatus.STATUS_DEGRADED
                )
                subsystem.reason = f"{'failed' if failed else 'recovering'}: {in_recovery.get('detail', '')}"
                recovery_reasons.append(f"{entity_id}: {subsystem.reason}")
            elif degraded_entity:
                capability = degraded_entity.get("capability") or "optional"
                subsystem.ready = False
                subsystem.degraded = True
                subsystem.status = SubsystemHealthStatus.STATUS_DEGRADED
                subsystem.reason = f"{capability} unavailable: {degraded_entity.get('reason', '')}"
                entity_reasons.append(f"{entity_id}: {subsystem.reason}")
            elif entity_id in lifecycle_drift:
                subsystem.ready = False
                subsystem.degraded = True
                subsystem.status = SubsystemHealthStatus.STATUS_DEGRADED
                subsystem.reason = f"lifecycle state {lifecycle_drift[entity_id].get('reason', '')}"
                drift_reasons.append(f"{entity_id}: {subsystem.reason}")
            if subsystem.reason:
                subsystem.degraded_reasons = [subsystem.reason]
            subsystem.owner = "supervision"
            subsystems.append(subsystem)

        degraded_reasons = recovery_reasons + service_reasons + entity_reasons + drift_reasons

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

        # Never ready while an entity is down, whatever else is fine.
        msg.ready = msg.runtime_booted and not degraded_reasons
        msg.degraded = bool(degraded_reasons)
        msg.degraded_reasons = degraded_reasons
        if not msg.runtime_booted:
            msg.system_state = SystemHealthStatus.SYSTEM_STATE_STOPPED
        elif error:
            msg.system_state = SystemHealthStatus.SYSTEM_STATE_ERROR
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
        progress = self._progress
        progress.phase(f"Start {service_label(service_id)}")
        progress.step(f"service:{service_id}", service_label(service_id), "running", "starting its process",
                      entity=service_id)
        reset = getattr(self._service_runtimes[service_id], "reset_restarts", None)
        if reset is not None:
            reset()
        result = self._service_runtimes[service_id].start()
        if result.get("success") and not result.get("already_running"):
            self._flight_event("node_started", node=service_id, reason="service start")
        snapshot = self._service_runtimes[service_id].snapshot()
        if not result.get("success"):
            progress.step(f"service:{service_id}", None, "failed", f"did not start: {result.get('error')}")
        else:
            # Its readiness follows (it was never waited for here).
            progress.step(f"service:{service_id}", None, "done",
                          f"{'already running' if result.get('already_running') else 'started'} "
                          f"(pid {result.get('pid')}); "
                          + (getattr(snapshot, "state_detail", None) or snapshot.ready_reason or "")
                          if not snapshot.ready else "ready")
        return self._return_with_health({
            **result,
            "service": service_id,
            "alive": snapshot.alive,
            "ready": snapshot.ready,
            "reason": snapshot.ready_reason,
            **self._state_fields(snapshot),
        })

    def service_stop(self, service_id: str) -> dict:
        self._require_booted()
        if service_id not in self._service_runtimes:
            raise KeyError(f"Unknown service: {service_id}")
        progress = self._progress
        progress.phase(f"Stop {service_label(service_id)}")
        progress.step(f"service:{service_id}", service_label(service_id), "running", "stopping", entity=service_id)
        result = self._service_runtimes[service_id].stop()
        if result.get("success") and not result.get("already_stopped"):
            self._flight_event("node_stopped", node=service_id, reason="service stop")
        progress.step(f"service:{service_id}", None, "done" if result.get("success") else "failed",
                      "was not running" if result.get("already_stopped") else
                      "stopped" if result.get("success") else f"stop failed: {result.get('error')}")
        snapshot = self._service_runtimes[service_id].snapshot()
        return self._return_with_health({
            **result,
            "service": service_id,
            "alive": snapshot.alive,
            "ready": snapshot.ready,
            "reason": snapshot.ready_reason,
            **self._state_fields(snapshot),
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

        progress = self._progress
        label = service_label(service_id)
        dependent_stop: dict = {"success": True, "managed_nodes": []}
        if active_dependents:
            progress.phase(f"Deactivate the nodes needing {label}", operation="bringdown", final_transition="active")
            self._declare_node_steps(active_dependents)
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
        if hasattr(service, "reset_restarts"):
            service.reset_restarts()
        progress.phase(f"Restart {label}")
        progress.step(f"service:{service_id}", label, "running", "restarting its process", entity=service_id)
        result = service.restart()
        if not result.get("success"):
            progress.step(f"service:{service_id}", None, "failed", f"restart failed: {result.get('error')}")
        else:
            with self._watching_service(service_id, service):
                service.wait_ready(service.spec.ready_timeout_sec)
            self._report_service(service_id, service, final=True)
        snapshot = service.snapshot()
        dependent_start: dict = {"success": True, "managed_nodes": []}
        if result.get("success") and snapshot.ready and active_dependents:
            progress.phase(f"Activate the nodes needing {label}", operation="bringup", final_transition="active")
            self._declare_node_steps(active_dependents)
            ready, missing_nodes = self._wait_for_lifecycle_nodes(active_dependents, timeout_sec=60.0)
            if not ready:
                for key in missing_nodes:
                    progress.step(key, key, "failed", "its lifecycle services did not answer within 60 s", entity=key)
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
            **self._state_fields(snapshot),
            "dependent_nodes": active_dependents,
            "dependent_stop": dependent_stop,
            "dependent_start": dependent_start,
            **({"error": "Service or dependent-node recovery did not reach ready/active state."} if not success else {}),
        })

    def close(self) -> None:
        self._stop_health_timer()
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
