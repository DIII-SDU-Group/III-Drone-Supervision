"""Daemon-owned service process management for non-lifecycle system services."""

from __future__ import annotations

from dataclasses import dataclass
import importlib
import os
import re
from pathlib import Path
import signal
import subprocess
from threading import Lock, Thread
import time
from typing import Callable

import rclpy
from rclpy import qos
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message

from .system_spec import Px4MessageFormatReadinessSpec, StatusTopicSpec, SystemServiceSpec, TopicReadinessSpec
from .log_retention import DEFAULT_ENTITY_LOG_MAX_BYTES, configured_max_bytes, write_bounded_log


# Terminal colours, removed before an output line is matched (SystemServiceSpec.output_omit).
_ANSI_ESCAPE = re.compile(rb"\x1b\[[0-9;]*m")


@dataclass
class ServiceRuntimeSnapshot:
    """Serializable runtime state for a daemon-owned service."""

    service_id: str
    alive: bool
    ready: bool
    start_count: int
    exit_count: int
    generation: int
    pid: int | None
    command: str | None
    current_log_path: str | None
    last_returncode: int | None
    ready_reason: str
    # ready | starting (alive, within ready_timeout_sec of its start) |
    # not_ready (alive past that deadline, or its heartbeat is missing) |
    # stopped (not started in this boot, or stopped on purpose) | exited (its
    # process ended on its own; an automatic restart may follow). Only
    # not_ready and exited are failures (iii_drone_contracts.lifecycle_text).
    state: str = "stopped"
    state_detail: str | None = None
    # The service's own status message (StatusTopicSpec), while fresh.
    status_detail: str | None = None


class TopicReadinessMonitor:
    """Tracks recent ROS topic messages used as service readiness heartbeats."""

    def __init__(self, node: Node, service_id: str, topic_specs: tuple[TopicReadinessSpec, ...]):
        self._node = node
        self._service_id = service_id
        self._topic_specs = topic_specs
        self._topic_spec_map = {topic_spec.topic: topic_spec for topic_spec in topic_specs}
        self._last_seen: dict[str, float] = {}
        self._last_message_timestamp: dict[str, int] = {}
        self._last_message_changed: dict[str, float] = {}
        self._ready_since: dict[str, float] = {}
        self._lock = Lock()
        self._subscriptions = []

        for topic_spec in self._topic_specs:
            self._subscriptions.append(self._create_subscription(topic_spec))

    def _create_subscription(self, topic_spec: TopicReadinessSpec):
        message_type = topic_spec.message_type.split("/")
        message_type_module = ".".join(message_type[:-1])
        message_type_class = message_type[-1]
        module = importlib.import_module(message_type_module)
        message_class = getattr(module, message_type_class)

        return self._node.create_subscription(
            message_class,
            topic_spec.topic,
            lambda message, topic=topic_spec.topic: self._mark_seen(topic, message),
            qos.QoSProfile(
                reliability=qos.QoSReliabilityPolicy.BEST_EFFORT,
                durability=qos.QoSDurabilityPolicy.VOLATILE,
                history=qos.QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )

    @staticmethod
    def _message_timestamp(message) -> int | None:
        timestamp = getattr(message, "timestamp", None)
        if timestamp is None:
            return None
        try:
            return int(timestamp)
        except (TypeError, ValueError):  # silent: not a valid value; the fallback stands in
            return None

    def _mark_seen(self, topic: str, message) -> None:
        now = time.monotonic()
        with self._lock:
            topic_spec = self._topic_spec_map[topic]
            last_seen = self._last_seen.get(topic)
            if last_seen is None or now - last_seen > topic_spec.timeout_sec:
                self._ready_since.pop(topic, None)
            message_timestamp = self._message_timestamp(message)
            if message_timestamp is not None:
                previous_timestamp = self._last_message_timestamp.get(topic)
                if previous_timestamp != message_timestamp:
                    self._last_message_timestamp[topic] = message_timestamp
                    self._last_message_changed[topic] = now
            self._last_seen[topic] = now

    def reset(self) -> None:
        with self._lock:
            self._last_seen.clear()
            self._last_message_timestamp.clear()
            self._last_message_changed.clear()
            self._ready_since.clear()

    def _probe_topic_once(self, topic_spec: TopicReadinessSpec) -> None:
        """Synchronously verify topic flow if the daemon callback path missed it."""
        if not rclpy.ok():
            return
        message_type = topic_spec.message_type.split("/")
        message_type_module = ".".join(message_type[:-1])
        message_type_class = message_type[-1]
        module = importlib.import_module(message_type_module)
        message_class = getattr(module, message_type_class)
        probe_node = rclpy.create_node(f"{self._service_id}_readiness_probe")
        try:
            received, _ = wait_for_message(
                message_class,
                probe_node,
                topic_spec.topic,
                qos_profile=qos.QoSProfile(
                    reliability=qos.QoSReliabilityPolicy.BEST_EFFORT,
                    durability=qos.QoSDurabilityPolicy.VOLATILE,
                    history=qos.QoSHistoryPolicy.KEEP_LAST,
                    depth=1,
                ),
                time_to_wait=min(0.5, max(0.05, topic_spec.timeout_sec)),
            )
            if received:
                self._mark_seen(topic_spec.topic, _)
        finally:
            probe_node.destroy_node()

    def readiness(self) -> tuple[bool, str]:
        if not self._topic_specs:
            return True, "no readiness checks configured"

        now = time.monotonic()
        missing = []
        stale = []
        stabilizing = []
        with self._lock:
            for topic_spec in self._topic_specs:
                last_seen = self._last_seen.get(topic_spec.topic)
                if last_seen is None:
                    missing.append(topic_spec)
                elif now - last_seen > topic_spec.timeout_sec:
                    stale.append((topic_spec, now - last_seen))
                else:
                    ready_since = self._ready_since.setdefault(topic_spec.topic, now)
                    stable_for_sec = max(0.0, topic_spec.stable_for_sec)
                    ready_duration = now - ready_since
                    last_timestamp = self._last_message_timestamp.get(topic_spec.topic)
                    last_changed = self._last_message_changed.get(topic_spec.topic)
                    max_timestamp_age = max(0.5, min(1.0, topic_spec.timeout_sec * 0.5))
                    if last_timestamp is not None and (
                        last_changed is None or now - last_changed > max_timestamp_age
                    ):
                        stale.append((topic_spec, now - (last_changed or last_seen)))
                        continue
                    if ready_duration < stable_for_sec:
                        stabilizing.append(
                            f"{topic_spec.topic} fresh for {ready_duration:.1f}/{stable_for_sec:.1f}s"
                        )

        if missing:
            # The monitor already owns subscriptions on the daemon's spinning
            # node.  Readiness snapshots are used by status and command gates,
            # so they must never create another ROS node or synchronously wait
            # for traffic.  Repeated temporary nodes caused unbounded DDS
            # threads and made otherwise read-only status calls stall.
            return False, "waiting for topic(s): " + ", ".join(
                sorted(topic_spec.topic for topic_spec in missing)
            )
        if stale:
            return False, "; ".join(
                f"{topic_spec.topic} stale for {age:.1f}s"
                for topic_spec, age in stale
            )
        if stabilizing:
            return False, "waiting for stable topic(s): " + ", ".join(sorted(stabilizing))
        return True, "ready"

    def destroy(self) -> None:
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        self._subscriptions.clear()


class Px4MessageFormatReadinessMonitor:
    """Actively probes PX4's message-format request/response path."""

    def __init__(self, node: Node, specs: tuple[Px4MessageFormatReadinessSpec, ...]):
        self._node = node
        self._specs = specs
        self._last_success: dict[str, float] = {}
        self._last_probe: dict[str, float] = {}
        self._lock = Lock()
        self._subscription = None
        self._publisher = None

        if not specs:
            return

        from px4_msgs.msg import MessageFormatRequest, MessageFormatResponse

        self._request_type = MessageFormatRequest
        qos_profile = qos.QoSProfile(
            reliability=qos.QoSReliabilityPolicy.BEST_EFFORT,
            durability=qos.QoSDurabilityPolicy.VOLATILE,
            history=qos.QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._subscription = self._node.create_subscription(
            MessageFormatResponse,
            "/fmu/out/message_format_response",
            self._mark_response,
            qos_profile,
        )
        self._publisher = self._node.create_publisher(
            MessageFormatRequest,
            "/fmu/in/message_format_request",
            qos_profile,
        )

    @staticmethod
    def _decode_topic_name(topic_name) -> str:
        return bytes(topic_name).split(b"\0", 1)[0].decode("ascii", errors="replace")

    @staticmethod
    def _encode_topic_name(topic_name: str) -> list[int]:
        encoded = topic_name.encode("ascii")
        return list(encoded[:50]) + [0] * max(0, 50 - len(encoded))

    def _mark_response(self, message) -> None:
        if not message.success:
            return
        topic_name = self._decode_topic_name(message.topic_name)
        now = time.monotonic()
        with self._lock:
            self._last_success[topic_name] = now

    def reset(self) -> None:
        with self._lock:
            self._last_success.clear()
            self._last_probe.clear()

    def _publish_probe(self, topic_name: str, now: float) -> None:
        if self._publisher is None:
            return

        with self._lock:
            last_probe = self._last_probe.get(topic_name, 0.0)
            if now - last_probe < 0.5:
                return
            self._last_probe[topic_name] = now

        request = self._request_type()
        request.timestamp = int(time.time() * 1e6)
        request.protocol_version = self._request_type.LATEST_PROTOCOL_VERSION
        request.topic_name = self._encode_topic_name(topic_name)
        self._publisher.publish(request)

    def _probe_topic_once(self, topic_name: str) -> None:
        """Synchronously verify PX4 message-format round trip if callbacks missed it."""
        if not self._specs or not rclpy.ok():
            return

        from px4_msgs.msg import MessageFormatRequest, MessageFormatResponse

        qos_profile = qos.QoSProfile(
            reliability=qos.QoSReliabilityPolicy.BEST_EFFORT,
            durability=qos.QoSDurabilityPolicy.VOLATILE,
            history=qos.QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        probe_node = rclpy.create_node("px4_message_format_readiness_probe")
        probe_executor = rclpy.executors.SingleThreadedExecutor(context=probe_node.context)
        probe_executor.add_node(probe_node)
        responses = []

        def callback(message):
            if not message.success:
                return
            if self._decode_topic_name(message.topic_name) == topic_name:
                responses.append(message)

        subscription = probe_node.create_subscription(
            MessageFormatResponse,
            "/fmu/out/message_format_response",
            callback,
            qos_profile,
        )
        publisher = probe_node.create_publisher(
            MessageFormatRequest,
            "/fmu/in/message_format_request",
            qos_profile,
        )
        try:
            request = MessageFormatRequest()
            request.timestamp = 0
            request.protocol_version = MessageFormatRequest.LATEST_PROTOCOL_VERSION
            request.topic_name = self._encode_topic_name(topic_name)

            deadline = time.monotonic() + 1.0
            while rclpy.ok() and time.monotonic() < deadline and not responses:
                publisher.publish(request)
                probe_executor.spin_once(timeout_sec=0.1)

            if responses:
                with self._lock:
                    self._last_success[topic_name] = time.monotonic()
        finally:
            probe_executor.remove_node(probe_node)
            probe_executor.shutdown()
            probe_node.destroy_subscription(subscription)
            probe_node.destroy_publisher(publisher)
            probe_node.destroy_node()

    def readiness(self) -> tuple[bool, str]:
        if not self._specs:
            return True, "no PX4 message-format checks configured"

        now = time.monotonic()
        waiting = []
        with self._lock:
            for spec in self._specs:
                last_success = self._last_success.get(spec.topic_name)
                if last_success is None:
                    waiting.append(spec.topic_name)

        for topic_name in waiting:
            self._publish_probe(topic_name, now)

        if waiting:
            # Responses arrive through the persistent subscription on the
            # daemon's executor.  Keep this method non-blocking: callers poll
            # it while waiting and status paths call it directly.
            return False, "waiting for PX4 message-format response for: " + ", ".join(
                sorted(waiting)
            )
        return True, "ready"

    def destroy(self) -> None:
        if self._subscription is not None:
            self._node.destroy_subscription(self._subscription)
            self._subscription = None
        if self._publisher is not None:
            self._node.destroy_publisher(self._publisher)
            self._publisher = None


class ServiceStatusMonitor:
    """The newest message of a service's own DiagnosticStatus topic."""

    def __init__(self, node: Node, spec: StatusTopicSpec):
        from diagnostic_msgs.msg import DiagnosticStatus

        self._node = node
        self._spec = spec
        self._lock = Lock()
        self._message: str | None = None
        self._received: float | None = None
        self._subscription = node.create_subscription(
            DiagnosticStatus,
            spec.topic,
            self._mark,
            qos.QoSProfile(
                reliability=qos.QoSReliabilityPolicy.BEST_EFFORT,
                durability=qos.QoSDurabilityPolicy.VOLATILE,
                history=qos.QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )

    def _mark(self, message) -> None:
        with self._lock:
            self._message = str(getattr(message, "message", "") or "") or None
            self._received = time.monotonic()

    def detail(self) -> str | None:
        with self._lock:
            if self._received is None or time.monotonic() - self._received > self._spec.stale_after_sec:
                return None
            return self._message

    def reset(self) -> None:
        with self._lock:
            self._message = None
            self._received = None

    def destroy(self) -> None:
        if self._subscription is not None:
            self._node.destroy_subscription(self._subscription)
            self._subscription = None


class ServiceReadinessMonitor:
    """Combines passive topic flow and active protocol probes for a service,
    and follows its own status topic for the detail shown in the status."""

    def __init__(self, node: Node, spec: SystemServiceSpec):
        self._has_checks = bool(spec.readiness_topics or spec.px4_message_format_readiness)
        self._topic_monitor = TopicReadinessMonitor(node, spec.service_id, spec.readiness_topics)
        self._px4_message_format_monitor = Px4MessageFormatReadinessMonitor(
            node,
            spec.px4_message_format_readiness,
        )
        status_topic = getattr(spec, "status_topic", None)
        self._status_monitor = ServiceStatusMonitor(node, status_topic) if status_topic is not None else None

    def detail(self) -> str | None:
        return self._status_monitor.detail() if self._status_monitor is not None else None

    def readiness(self) -> tuple[bool, str]:
        if not self._has_checks:
            return True, "no readiness checks configured"

        topic_ready, topic_reason = self._topic_monitor.readiness()
        px4_ready, px4_reason = self._px4_message_format_monitor.readiness()

        if topic_ready and px4_ready:
            return True, "ready"

        reasons = []
        if not topic_ready:
            reasons.append(topic_reason)
        if not px4_ready:
            reasons.append(px4_reason)
        return False, "; ".join(reasons)

    def reset(self) -> None:
        self._topic_monitor.reset()
        self._px4_message_format_monitor.reset()
        if self._status_monitor is not None:
            self._status_monitor.reset()

    def destroy(self) -> None:
        self._topic_monitor.destroy()
        self._px4_message_format_monitor.destroy()
        if self._status_monitor is not None:
            self._status_monitor.destroy()


LogWriter = Callable[[str | bytes], None]

# A process that exits within this long after its start counts as a quick
# exit: its next automatic restart waits twice as long (bounded).
QUICK_EXIT_SECONDS = 30.0


def directory_log_writer(log_dir: Path) -> tuple[LogWriter, str]:
    """A writer appending to ``<log_dir>/output.log`` (bounded), and that path."""
    path = Path(log_dir) / "output.log"

    def write(text: str | bytes) -> None:
        write_bounded_log(
            path,
            text,
            max_bytes=configured_max_bytes(
                "III_SYSTEM_ENTITY_LOG_MAX_BYTES",
                DEFAULT_ENTITY_LOG_MAX_BYTES,
            ),
            ensure_newline=False,
        )

    return write, str(path)


class ServiceProcess:
    """Owns one daemon-managed process plus readiness monitoring and logs.

    ``log`` receives the service's output and run separators: a writer (the
    daemon routes it into the open flight's ``logs/<service>/output.log``)
    or a directory whose ``output.log`` it appends to.
    """

    def __init__(
        self,
        spec: SystemServiceSpec,
        profile_name: str,
        node: Node,
        log: LogWriter | Path,
        *,
        environment: dict[str, str] | None = None,
        on_event: Callable[[str, dict], None] | None = None,
    ):
        self.spec = spec
        # ``node_started``/``node_stopped`` with a reason, for the open
        # flight's timeline: exits and automatic restarts.
        self._on_event = on_event
        self.profile_name = profile_name
        self._node = node
        if callable(log):
            self._log, self._log_path = log, None
        else:
            self._log, self._log_path = directory_log_writer(Path(log))
        # Added to the daemon's environment.
        self._environment = dict(environment or {})
        self._monitor = ServiceReadinessMonitor(node, spec)

        self._lock = Lock()
        self._process: subprocess.Popen | None = None
        self._generation = 0
        self._start_count = 0
        self._exit_count = 0
        self._last_returncode: int | None = None
        self._command: str | None = None
        self._stop_requested = False
        # The system daemon is stopping (SIGTERM): an exit from now on is the
        # daemon's own stop, never restarted (docs/supervision-and-process-management.md).
        self._daemon_stopping = False
        self._watcher_thread: Thread | None = None
        self._output_thread: Thread | None = None
        # Automatic restarts: quick exits in a row back off (bounded).
        self._started_at: float | None = None
        self._quick_exits = 0
        self._restart_count = 0
        self._next_restart_in: float | None = None
        self._unhealthy_since: float | None = None
        self._health_thread: Thread | None = None
        # Why the process is down on purpose for a moment (a restart after a
        # missing heartbeat), for the state.
        self._restarting_reason: str | None = None
        # Automatic restarts in a row (reset once a run lasted
        # restart_stable_after_sec). A stack service gives up after
        # restart_max_attempts of them; a boot-level entity escalates (its
        # health is an error) and keeps restarting.
        self._consecutive_restarts = 0
        self._gave_up = False
        self._escalated = False
        self._last_failure: str | None = None
        self._write_prepared_log()

    def _event(self, name: str, **fields) -> None:
        if self._on_event is None:
            return
        try:
            self._on_event(name, {"node": self.spec.service_id, **fields})
        except Exception:  # silent: reporting never fails its caller
            pass

    def _count_restart(self, failure: str) -> str:
        """Count one more automatic restart in a row (lock held): ``restart``,
        ``give_up`` (a stack service past its attempts) or ``escalate`` (a
        boot-level entity past them, the first time)."""
        ran = time.monotonic() - (self._started_at or time.monotonic())
        if ran >= self.spec.restart_stable_after_sec:
            self._consecutive_restarts = 0
            self._escalated = False
        self._last_failure = failure
        if self._consecutive_restarts >= self.spec.restart_max_attempts:
            if not self.spec.boot_scoped:
                self._gave_up = True
                return "give_up"
            first = not self._escalated
            self._escalated = True
            self._consecutive_restarts += 1
            return "escalate" if first else "restart"
        self._consecutive_restarts += 1
        return "restart"

    def _escalation_active(self) -> bool:
        """Escalated and not yet stable again (lock held)."""
        if not self._escalated:
            return False
        process = self._process
        if process is not None and process.poll() is None and self._started_at is not None:
            if time.monotonic() - self._started_at >= self.spec.restart_stable_after_sec:
                return False
        return True

    def _after_automatic_restart(self, result: dict, reason: str) -> None:
        """An automatic restart's start: ``node_started``, then ``node_recovered`` once it is ready."""
        if not result.get("success") or result.get("already_running"):
            return
        with self._lock:
            self._restart_count += 1
            attempt = self._consecutive_restarts
        self._event("node_started", reason=reason, pid=result.get("pid"),
                    attempt=attempt, max_attempts=self.spec.restart_max_attempts)
        ready, _detail = self.wait_ready(self.spec.ready_timeout_sec)
        with self._lock:
            current = self._process is not None and self._process.pid == result.get("pid")
        if ready and current:
            self._event("node_recovered", reason=self._last_failure or reason, attempt=attempt)

    def _give_up_event(self, failure: str, *, gave_up: bool) -> None:
        self._event(
            "recovery_failed",
            reason=failure,
            attempts=self.spec.restart_max_attempts,
            max_attempts=self.spec.restart_max_attempts,
            gave_up=gave_up,
            detail=(
                f"gave up after {self.spec.restart_max_attempts} automatic restarts in a row; "
                f"start it with `iii system service start {self.spec.service_id}`"
                if gave_up else
                f"{self.spec.restart_max_attempts} automatic restarts in a row; a boot-level entity keeps "
                f"restarting every {self.spec.restart_backoff_max_sec:.0f} s"
            ),
        )

    def restart_delay(self) -> float:
        """The delay before the next automatic restart: doubles per quick exit, bounded."""
        delay = self.spec.restart_delay_sec * (2 ** max(0, self._quick_exits - 1))
        return min(delay, max(self.spec.restart_delay_sec, self.spec.restart_backoff_max_sec))

    def _write(self, text: str | bytes) -> None:
        try:
            self._log(text)
        except Exception:  # silent: reporting never fails its caller
            # Logging must never stop a service.
            pass

    @staticmethod
    def _run_separator(
        kind: str,
        *,
        service_id: str,
        generation: int,
        pid: int | None = None,
        command: str | None = None,
        returncode: int | None = None,
    ) -> str:
        timestamp = time.strftime("%Y-%m-%d %H:%M:%S %z", time.localtime())
        line = "=" * 88
        fields = f"service={service_id} generation={generation}"
        if pid is not None:
            fields += f" pid={pid}"
        if returncode is not None:
            fields += f" returncode={returncode}"
        if command is not None:
            fields += f" command={command!r}"
        return f"\n{line}\n[system_manager] SERVICE {kind}: {fields} time={timestamp}\n{line}\n"

    def _write_prepared_log(self) -> None:
        try:
            command = self.spec.command(self.profile_name)
        except Exception as exc:
            message = (
                f"[system_manager] Service {self.spec.service_id} is loaded, but its command "
                f"could not be resolved: {exc}\n"
            )
            header = self._run_separator(
                "PREPARED",
                service_id=self.spec.service_id,
                generation=self._generation,
            )
        else:
            when = (
                "It is a boot-level entity: it starts with `iii system boot`"
                if self.spec.boot_scoped
                else "It starts during `iii system start` when required by the active profile"
            )
            message = (
                f"[system_manager] Service {self.spec.service_id} is loaded by the daemon and not running yet.\n"
                f"[system_manager] {when}, "
                f"or via `iii system service start {self.spec.service_id}`.\n"
            )
            header = self._run_separator(
                "PREPARED",
                service_id=self.spec.service_id,
                generation=self._generation,
                command=command,
            )

        self._write(header + message)

    def start(self) -> dict:
        with self._lock:
            if self._process is not None and self._process.poll() is None:
                return {"success": True, "already_running": True, "pid": self._process.pid}

            self._generation += 1
            generation = self._generation
            self._stop_requested = False
            self._gave_up = False
            self._monitor.reset()
            try:
                # A command can resolve files (the profile parameter file);
                # report a failure instead of raising out of the restart thread.
                self._command = self.spec.command(self.profile_name)
            except Exception as exc:
                self._last_returncode = None
                message = (
                    f"[system_manager] failed to resolve the command of service "
                    f"{self.spec.service_id}: {exc}\n"
                )
                self._write(message)
                return {"success": False, "error": str(exc)}
            working_directory = os.path.expanduser(self.spec.resolved_working_directory())

            try:
                process = subprocess.Popen(
                    self._command,
                    cwd=working_directory,
                    shell=True,
                    start_new_session=True,
                    executable="/bin/bash",
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL,
                    # Python writes each line at once (a pipe is block buffered).
                    env={**os.environ, "PYTHONUNBUFFERED": "1", **self._environment},
                )
            except Exception as exc:
                self._last_returncode = None
                message = f"[system_manager] failed to start service {self.spec.service_id}: {exc}\n"
                self._write(message)
                return {"success": False, "error": str(exc)}

            self._process = process
            self._start_count += 1
            self._started_at = time.monotonic()
            self._unhealthy_since = None
            self._next_restart_in = None
            header = self._run_separator(
                "START",
                service_id=self.spec.service_id,
                generation=generation,
                pid=process.pid,
                command=self._command,
            )
            self._write(header)

            self._output_thread = Thread(
                target=self._pump_output,
                args=(process, generation),
                daemon=True,
            )
            self._watcher_thread = Thread(
                target=self._watch_process,
                args=(process, generation),
                daemon=True,
            )
            self._output_thread.start()
            self._watcher_thread.start()
            if self.spec.health_restart_after_sec and (
                self._health_thread is None or not self._health_thread.is_alive()
            ):
                self._health_thread = Thread(target=self._watch_health, daemon=True)
                self._health_thread.start()

            return {"success": True, "already_running": False, "pid": process.pid}

    def _pump_output(self, process: subprocess.Popen, generation: int) -> None:
        if process.stdout is None:
            return
        omit = [re.compile(pattern) for pattern in self.spec.output_omit]
        for line in iter(process.stdout.readline, b""):
            # Matched without terminal colours (the agent colours its columns).
            if omit and any(pattern.search(_ANSI_ESCAPE.sub(b"", line)) for pattern in omit):
                continue
            self._write(line)

    def _watch_process(self, process: subprocess.Popen, generation: int) -> None:
        returncode = process.wait()
        restart = False
        delay = self.spec.restart_delay_sec
        decision = None
        failure = f"exited with return code {returncode}"
        with self._lock:
            current = self._process is process and self._generation == generation
            daemon_stopping = self._daemon_stopping
            unexpected = current and not self._stop_requested and not daemon_stopping
            if current:
                self._exit_count += 1
                self._last_returncode = returncode
                restart = self.spec.restart_on_exit and not self._stop_requested and not daemon_stopping
                ran = time.monotonic() - (self._started_at or time.monotonic())
                self._quick_exits = self._quick_exits + 1 if ran < QUICK_EXIT_SECONDS else 1
                delay = self.restart_delay()
                if restart:
                    decision = self._count_restart(failure)
                    if decision == "give_up":
                        restart = False
                    elif self._escalated:
                        delay = max(delay, self.spec.restart_backoff_max_sec)
                self._process = None
                self._next_restart_in = delay if restart else None

        footer = self._run_separator(
            "END",
            service_id=self.spec.service_id,
            generation=generation,
            pid=process.pid,
            returncode=returncode,
        )
        self._write(footer)
        if current and daemon_stopping and not self._stop_requested:
            # Exited during the daemon's stop: its stop, not a crash.
            self._event("node_stopped", reason=f"daemon stop (return code {returncode})")
        if unexpected:
            self._event(
                "node_stopped",
                reason=f"process exited (return code {returncode})",
                **({"restart_in_s": round(delay, 1)} if restart else {}),
            )
        if decision == "give_up":
            self._write(
                f"[system_manager] {self.spec.service_id} exited unexpectedly (return code {returncode}) after "
                f"{self.spec.restart_max_attempts} automatic restarts in a row; giving up. Start it with "
                f"`iii system service start {self.spec.service_id}`\n"
            )
            self._give_up_event(failure, gave_up=True)
        elif decision == "escalate":
            self._give_up_event(failure, gave_up=False)

        if restart and rclpy.ok():
            self._write(
                f"[system_manager] {self.spec.service_id} exited unexpectedly (return code {returncode}); "
                f"restarting in {delay:.1f} s (automatic restart {self._consecutive_restarts} in a row; the delay "
                f"doubles per exit within {QUICK_EXIT_SECONDS:.0f} s of its start, up to "
                f"{self.spec.restart_backoff_max_sec:.0f} s)\n"
            )
            time.sleep(delay)
            with self._lock:
                if self._stop_requested or self._daemon_stopping:
                    return
            result = self.start()
            self._after_automatic_restart(result, f"restarted automatically after {delay:.1f} s")

    def _watch_health(self) -> None:
        """Restart a running process whose heartbeat stays away (a hung process)."""
        limit = float(self.spec.health_restart_after_sec or 0.0)
        while rclpy.ok():
            time.sleep(1.0)
            with self._lock:
                if self._stop_requested or self._daemon_stopping:
                    return
                process = self._process
                started_at = self._started_at or time.monotonic()
            if process is None or process.poll() is not None:
                continue
            ready, reason = self._monitor.readiness()
            now = time.monotonic()
            if ready:
                self._unhealthy_since = None
                continue
            since = self._unhealthy_since or started_at
            self._unhealthy_since = since
            if now - since < limit:
                continue
            failure = f"heartbeat missing for {now - since:.0f} s ({reason})"
            with self._lock:
                decision = self._count_restart(failure)
                self._quick_exits += 1
                delay = self.restart_delay()
                if self._escalated:
                    delay = max(delay, self.spec.restart_backoff_max_sec)
                self._restarting_reason = (
                    None if decision == "give_up" else f"{failure}; restarting in {delay:.1f} s"
                )
            self._write(
                f"[system_manager] {self.spec.service_id} runs but its {failure}; "
                + ("giving up after "
                   f"{self.spec.restart_max_attempts} automatic restarts in a row\n"
                   if decision == "give_up" else "restarting it\n")
            )
            self._event("node_stopped", reason=failure)
            if decision == "give_up":
                self.stop()
                self._give_up_event(failure, gave_up=True)
                return
            if decision == "escalate":
                self._give_up_event(failure, gave_up=False)
            self.stop()
            time.sleep(delay)
            with self._lock:
                self._stop_requested = False
                self._restarting_reason = None
            result = self.start()
            if result.get("success"):
                with self._lock:
                    self._stop_requested = False
            self._after_automatic_restart(result, "restarted after a missing heartbeat")

    def begin_daemon_stop(self) -> None:
        """The daemon is stopping: no automatic restart from now on; an exit is ``node_stopped`` (daemon stop)."""
        with self._lock:
            self._daemon_stopping = True
            self._next_restart_in = None

    def stop(self) -> dict:
        with self._lock:
            self._stop_requested = True
            process = self._process

        if process is None:
            return {"success": True, "already_stopped": True}

        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:  # silent: the process is already gone
                pass

            try:
                process.wait(timeout=self.spec.stop_timeout_sec)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:  # silent: the process is already gone
                    pass
                process.wait()

        watcher_thread = self._watcher_thread
        if watcher_thread is not None and watcher_thread.is_alive():
            watcher_thread.join(timeout=1.0)

        with self._lock:
            if self._process is process:
                self._process = None

        return {"success": True, "already_stopped": False}

    def restart(self) -> dict:
        stop_result = self.stop()
        if not stop_result["success"]:
            return stop_result
        return self.start()

    def reset_restarts(self) -> None:
        """The operator acted on it (start, restart): automatic restarts count from zero."""
        with self._lock:
            self._consecutive_restarts = 0
            self._gave_up = False
            self._escalated = False
            self._last_failure = None

    def wait_ready(self, timeout_sec: float) -> tuple[bool, str]:
        deadline = time.monotonic() + timeout_sec
        last_reason = "not checked"
        while time.monotonic() < deadline:
            snapshot = self.snapshot()
            last_reason = snapshot.ready_reason
            if snapshot.ready:
                return True, last_reason
            if not snapshot.alive:
                return False, last_reason
            time.sleep(0.2)
        snapshot = self.snapshot()
        return snapshot.ready, snapshot.ready_reason or last_reason

    def wait_while_starting(self) -> tuple[bool, str]:
        """Wait for readiness while the process is still within its
        ``ready_timeout_sec`` of its start (a boot-level entity just booted
        or restarted); a process that ran longer is not waited for."""
        with self._lock:
            process = self._process
            started_at = self._started_at
            alive = process is not None and process.poll() is None
        if alive and started_at is not None:
            remaining = self.spec.ready_timeout_sec - (time.monotonic() - started_at)
            if remaining > 0:
                return self.wait_ready(remaining)
        snapshot = self.snapshot()
        return snapshot.ready, snapshot.ready_reason

    def restart_state(self) -> dict:
        """Automatic restarts so far and the backoff (for the status)."""
        with self._lock:
            return {
                "restarts": self._restart_count,
                "quick_exits": self._quick_exits,
                "next_restart_in_s": self._next_restart_in,
                "consecutive_restarts": self._consecutive_restarts,
                "max_restarts": self.spec.restart_max_attempts,
                # A stack service that stopped restarting itself.
                "gave_up": self._gave_up,
                # A boot-level entity past its restarts in a row (its health is an error).
                "escalated": self._escalation_active(),
                "last_failure": self._last_failure,
            }

    @property
    def running_pid(self) -> int | None:
        """The live process's pid (cheap: no readiness check), else None."""
        with self._lock:
            process = self._process
            return process.pid if process is not None and process.poll() is None else None

    def snapshot(self) -> ServiceRuntimeSnapshot:
        with self._lock:
            process = self._process
            alive = process is not None and process.poll() is None
            pid = process.pid if alive else None
            start_count = self._start_count
            exit_count = self._exit_count
            generation = self._generation
            command = self._command
            current_log_path = self._log_path
            last_returncode = self._last_returncode
            if last_returncode is None and process is not None and not alive:
                # poll() above reaped the exit before the watcher thread
                # recorded it: the process has its return code already.
                last_returncode = process.returncode
            started_at = self._started_at
            stop_requested = self._stop_requested
            next_restart_in = self._next_restart_in
            restarting_reason = self._restarting_reason
            gave_up = self._gave_up
            last_failure = self._last_failure

        state_detail: str | None = None
        detail = None
        if alive:
            ready, reason = self._monitor.readiness()
            detail_of = getattr(self._monitor, "detail", None)
            detail = detail_of() if detail_of is not None else None
            if not ready and detail:
                # Why it is not ready, in its own words (the relay: "not calibrated: ...").
                reason = f"{reason}; {self.spec.service_id}: {detail}"
            if ready:
                state = "ready"
            else:
                age = time.monotonic() - (started_at if started_at is not None else time.monotonic())
                deadline = float(self.spec.ready_timeout_sec)
                if age < deadline:
                    state = "starting"
                    state_detail = f"{reason} ({age:.0f} s of {deadline:g} s)"
                else:
                    state = "not_ready"
                    state_detail = f"not ready {age:.0f} s after its start (deadline {deadline:g} s): {reason}"
        else:
            ready = False
            reason = "service process is not running"
            if restarting_reason is not None:
                state, state_detail = "not_ready", restarting_reason
            elif start_count == 0:
                state, state_detail = "stopped", "not started yet"
            elif gave_up:
                state = "exited"
                state_detail = (
                    f"{last_failure or f'exited with return code {last_returncode}'}; gave up after "
                    f"{self.spec.restart_max_attempts} automatic restarts in a row (start it with "
                    f"`iii system service start {self.spec.service_id}`)"
                )
            elif stop_requested:
                state, state_detail = "stopped", "stopped"
            else:
                state = "exited"
                state_detail = f"exited with return code {last_returncode}"
                if next_restart_in is not None:
                    state_detail += f"; restarting in {next_restart_in:.1f} s"

        return ServiceRuntimeSnapshot(
            service_id=self.spec.service_id,
            alive=alive,
            ready=ready,
            start_count=start_count,
            exit_count=exit_count,
            generation=generation,
            pid=pid,
            command=command,
            current_log_path=current_log_path,
            last_returncode=last_returncode,
            ready_reason=reason,
            state=state,
            state_detail=state_detail,
            status_detail=detail,
        )

    @property
    def alive(self) -> bool:
        """The process runs (no readiness check)."""
        with self._lock:
            return self._process is not None and self._process.poll() is None

    def destroy(self) -> None:
        self.stop()
        self._monitor.destroy()
