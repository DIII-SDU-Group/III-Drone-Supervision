#!/usr/bin/python3

"""Lifecycle wrapper node for externally managed processes.

This module exposes a ROS lifecycle interface for processes that are not
themselves lifecycle-aware, which allows the supervision layer to manage them
with the same configuration/activation semantics as native nodes.
"""

#########################################################################
# Imports:
#########################################################################

from typing import Optional
import argparse
import importlib
import threading
import time
import os
import sys

import rclpy
from rclpy.timer import Timer

from rclpy.lifecycle import Node, State, TransitionCallbackReturn

from iii_drone_supervision.process_management_configuration import ProcessManagementConfiguration
from iii_drone_supervision.managed_process import ManagedProcess
from iii_drone_supervision.recovery import PROCESS_HEALTH_TOPIC, process_health_qos

# Logs without a node (before it exists, after it is destroyed, or in a
# refused transition): rcutils, so they carry a severity.
_LOGGER = rclpy.logging.get_logger('managed_node_wrapper')

try:
    from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
except Exception:  # pragma: no cover - host-side unit tests without diagnostic_msgs
    DiagnosticStatus = None
    KeyValue = None

#########################################################################
# Debugging:
#########################################################################

SIMULATION = os.environ.get('SIMULATION', 'false').lower() == 'true'


def _start_debug_listener(node_name: str) -> None:
    """Start an optional simulation debugger without making it a runtime dependency."""
    if not SIMULATION:
        return

    debug_port = int(os.environ.get(f'{node_name.upper()}_DEBUG_PORT', 0))
    if debug_port <= 0:
        return

    try:
        debugpy = importlib.import_module('debugpy')
    except ImportError:
        _LOGGER.warning(f"Skipping debugger listener on port {debug_port}: debugpy is not installed")
        return

    try:
        debugpy.listen(('localhost', debug_port))
        _LOGGER.info(f"Listening for debugger on port {debug_port}")
    except RuntimeError as exc:
        _LOGGER.warning(f"Skipping debugger listener on port {debug_port}: {exc}")

def process_health_kind(reason: str) -> str:
    """``exited``, ``killed``, ``stalled`` or ``check_failed`` from a ManagedProcess.health() reason."""
    if reason.startswith("exited"):
        return "exited"
    if reason.startswith("killed"):
        return "killed"
    if "check_field" in reason:
        return "check_failed"
    return "stalled"


#########################################################################
# Class:
#########################################################################

class ManagedNodeWrapper(Node):
    """
        Class for wrapping any process as a managed node.
    """
    
    def __init__(
        self,
        process_management_configuration: ProcessManagementConfiguration,
        **kwargs
    ) -> None:
        """
            Constructor.
        """
        
        self.process_management_configuration = process_management_configuration
        
        # Initialize the superclass:
        super().__init__(
            self.process_management_configuration.node_name,
            namespace=self.process_management_configuration.node_namespace,
            **kwargs
        )

        self.get_logger().set_level(
            self.process_management_configuration.log_level
        )
        
        self.managed_process = ManagedProcess(
            self.process_management_configuration,
            self
        )
        
        self.process_monitor_timer: Optional[Timer] = None
        self._process_monitor_active = False

        # Why the wrapper deactivated itself (and OK while its process runs),
        # for the system daemon's automatic recovery and health.
        self._process_health_publisher = None
        if DiagnosticStatus is not None:
            self._process_health_publisher = self.create_publisher(
                DiagnosticStatus, PROCESS_HEALTH_TOPIC, process_health_qos()
            )
        
        self.get_logger().info(
            f"Managed node wrapper '{self.process_management_configuration.node_name}' initialized "
            f"from '{self.process_management_configuration.path}'."
        )

        self._error = False

    def _succeeded(self, transition: str) -> None:
        """One INFO line per successful transition, with the process and its monitor."""
        process = getattr(self.managed_process, "_process", None)
        pid = getattr(process, "pid", None) if process is not None else None
        try:
            monitor = self.managed_process._monitor_description()
        except Exception:  # silent: the description is only context
            monitor = "unknown"
        self.get_logger().info(
            f"{self._node_label()}: {transition} succeeded "
            f"(pid {pid if pid is not None else 'none'}, monitor '{monitor}')"
        )

    def reload_process_management_configuration(
        self
    ) -> bool:
        """Re-read the node-management file before a start of the managed process.

        Every activation (warm restart: deactivate -> activate; cold restart:
        cleanup -> configure -> activate) starts the process from the file as
        it is now, not as it was when the wrapper process was launched. ``${...}``
        is expanded again in the wrapper's environment. A file that no longer
        loads fails the start instead of silently running the previous command.
        """
        previous = self.process_management_configuration
        path = previous.path

        try:
            current = ProcessManagementConfiguration(path)
        except Exception as exc:
            self.get_logger().error(
                f"Cannot load process management configuration '{path}': {exc}"
            )
            return False

        changed = current.changed_fields(previous)
        if "node_name" in changed or "node_namespace" in changed:
            self.get_logger().error(
                f"Process management configuration '{path}' changes the wrapper's node identity "
                f"from '{previous.node_namespace}/{previous.node_name}' to "
                f"'{current.node_namespace}/{current.node_name}'; the supervisor addresses the "
                "wrapper by the identity in system_spec.py, so this cannot take effect on a restart."
            )
            return False

        self.get_logger().info(
            f"Using process management configuration '{path}': command='{current.command}'"
        )
        if "command" in changed:
            self.get_logger().info(
                "Process management command changed since the previous load: "
                f"previous='{previous.command}', current='{current.command}'"
            )
        other_changes = [field for field in changed if field != "command"]
        if other_changes:
            self.get_logger().info(
                "Process management configuration fields changed since the previous load: "
                + ", ".join(other_changes)
            )

        if "log_level" in changed:
            self.get_logger().set_level(current.log_level)

        self.managed_process.reconfigure(current)
        self.process_management_configuration = current

        return True

    def _destroy_process_monitor_timer(self) -> None:
        if self.process_monitor_timer:
            self.process_monitor_timer.cancel()
            self.process_monitor_timer.destroy()
            self.process_monitor_timer = None

    def cleanup(
        self
    ) -> bool:
        self._destroy_process_monitor_timer()

        success = True
            
        if self.managed_process:
            success &= self.managed_process.stop()
            success &= self.managed_process.cleanup()

        self.get_logger().debug("Finished cleaning up.")
            
        return success

    def on_configure(
        self, 
        state: State
    ) -> TransitionCallbackReturn:
        """
            Callback for the configure transition.
        """

        self.get_logger().debug("Configuring...")

        ret = super().on_configure(state)

        if ret == TransitionCallbackReturn.ERROR or ret == TransitionCallbackReturn.FAILURE:
            self.get_logger().error("configure failed: the lifecycle base transition returned FAILURE or ERROR")
            return ret
        
        try:
            success = self.managed_process.configure()
            
        except Exception as e:
            self.get_logger().fatal("Configure failed with unknown exception: " + str(e))
            return TransitionCallbackReturn.ERROR
        
        if success:
            self._succeeded("configure")
            
            return TransitionCallbackReturn.SUCCESS
        
        self.get_logger().error("configure failed: the managed process could not be configured")
        
        return TransitionCallbackReturn.FAILURE
    
    def on_activate(
        self, 
        state: State
    ) -> TransitionCallbackReturn:
        """
            Callback for the activate transition.
        """

        self.get_logger().debug("Activating...")
        
        ret = super().on_activate(state)

        if ret == TransitionCallbackReturn.ERROR or ret == TransitionCallbackReturn.FAILURE:
            self.get_logger().error("activate failed: the lifecycle base transition returned FAILURE or ERROR")
            return ret
        
        try:
            if not self.managed_process.is_started:
                if not self.reload_process_management_configuration():
                    self.get_logger().error("Activate failed: process management configuration not loaded.")
                    return TransitionCallbackReturn.FAILURE

            success = self.managed_process.start()
            if success:
                self._publish_process_health(True, self._health_reason())
                self._process_monitor_active = True
                self.process_monitor_timer = self.create_timer(
                    self.process_management_configuration.process_monitor_period.total_seconds(),
                    self.process_monitor_callback
                )
            
        except Exception as e:
            self.get_logger().fatal("Activate failed with unknown exception: " + str(e))
            return TransitionCallbackReturn.ERROR
        
        if success:
            self._succeeded("activate")
            return TransitionCallbackReturn.SUCCESS
        
        self.get_logger().error("activate failed: the managed process did not start or its monitor saw no output in time; see the preceding lines")
        return TransitionCallbackReturn.FAILURE
    
    def on_deactivate(
        self, 
        state: State
    ) -> TransitionCallbackReturn:
        """
            Callback for the deactivate transition.
        """
        
        monitor_failure = self._error
        if self._error:
            self._error = False
            self.get_logger().error("Deactivating after process monitor failure.")
    
        self.get_logger().debug("Deactivating...")
        self._process_monitor_active = False

        ret = super().on_deactivate(state)
        
        if ret == TransitionCallbackReturn.ERROR or ret == TransitionCallbackReturn.FAILURE:
            self.get_logger().error("deactivate failed: the lifecycle base transition returned FAILURE or ERROR")
            return ret
        
        try:
            self._destroy_process_monitor_timer()
            success = self.managed_process.stop()
            
        except Exception as e:
            self.get_logger().fatal("Deactivate failed with unknown exception: " + str(e))
            return TransitionCallbackReturn.ERROR
        
        if success:
            self._succeeded("deactivate")
            if not monitor_failure:
                # Stopped on purpose: its process group is gone (the ERROR
                # sample of a monitor failure keeps its reason instead).
                self._publish_process_health(None, "stopped")
            return TransitionCallbackReturn.SUCCESS
        
        self.get_logger().error("deactivate failed: the managed process did not stop; see the preceding lines")
        return TransitionCallbackReturn.FAILURE
    
    def on_cleanup(
        self, 
        state: State
    ) -> TransitionCallbackReturn:
        """
            Callback for the cleanup transition.
        """

        self.get_logger().debug("Cleaning up...")
        self._process_monitor_active = False
        
        ret = super().on_cleanup(state)
        
        if ret == TransitionCallbackReturn.ERROR or ret == TransitionCallbackReturn.FAILURE:
            self.get_logger().error("cleanup failed: the lifecycle base transition returned FAILURE or ERROR")
            return ret
        
        try:
            success = self.cleanup()
            
        except Exception as e:
            self.get_logger().fatal("Cleanup failed with unknown exception: " + str(e))
            return TransitionCallbackReturn.ERROR
        
        if success:
            self._succeeded("cleanup")
            return TransitionCallbackReturn.SUCCESS
        
        self.get_logger().error("cleanup failed: the managed process could not be cleaned up; see the preceding lines")
        return TransitionCallbackReturn.FAILURE
    
    def on_shutdown(
        self, 
        state: State
    ) -> TransitionCallbackReturn:
        """
            Callback for the shutdown transition.
        """

        self.get_logger().debug("Shutting down...")
        self._process_monitor_active = False
        
        ret = super().on_shutdown(state)
        
        if ret == TransitionCallbackReturn.ERROR or ret == TransitionCallbackReturn.FAILURE:
            self.get_logger().error("shutdown failed: the lifecycle base transition returned FAILURE or ERROR")
            return ret
        
        try:
            success = self.cleanup()
            
        except Exception as e:
            self.get_logger().fatal("Shutdown failed with unknown exception: " + str(e))
            return TransitionCallbackReturn.ERROR
        
        if success:
            self._succeeded("shutdown")

            def shutdown_rclpy():
                time.sleep(1)
                if rclpy.ok():
                    try:
                        rclpy.shutdown()
                    except Exception as exc:
                        self.get_logger().debug(f"rclpy shutdown already completed: {exc}")

            thread = threading.Thread(target=shutdown_rclpy)
            thread.start()
            
            return TransitionCallbackReturn.SUCCESS
        
        self.get_logger().error("shutdown failed: the managed process could not be cleaned up; see the preceding lines")
        return TransitionCallbackReturn.FAILURE
    
    def on_error(
        self, 
        state: State
    ) -> TransitionCallbackReturn:
        """
            Callback for the error transition.
        """
        
        self.get_logger().debug("Error...")
        self._process_monitor_active = False

        ret = super().on_error(state)
        
        if ret == TransitionCallbackReturn.ERROR or ret == TransitionCallbackReturn.FAILURE:
            self.get_logger().error("error handling failed: the lifecycle base transition returned FAILURE or ERROR")
            return ret
        
        try:
            success = self.cleanup()
            
        except Exception as e:
            self.get_logger().fatal("Error failed with unknown exception: " + str(e))
            return TransitionCallbackReturn.ERROR
        
        if success:
            self.get_logger().info(f"{self._node_label()}: error handled from state {state.label}; the process is cleaned up")
            return TransitionCallbackReturn.SUCCESS
        
        self.get_logger().error("error handling failed: the managed process could not be cleaned up")
        return TransitionCallbackReturn.FAILURE

    def _node_label(self) -> str:
        """The wrapped node's name from its configuration (no rclpy call: tests build bare wrappers)."""
        configuration = getattr(self, "process_management_configuration", None)
        return str(getattr(configuration, "node_name", "") or "managed_node_wrapper")

    def _LifecycleNodeMixin__change_state(self, transition_id: int) -> TransitionCallbackReturn:
        """rclpy raises from the change_state service when the transition is not
        valid in the current state (configure while ACTIVE), and the exception
        ends this process. Refuse it instead, as a C++ lifecycle node does."""
        machine = getattr(self, "_state_machine", None)
        before = getattr(machine, "current_state", None)
        try:
            return super()._LifecycleNodeMixin__change_state(transition_id)
        except Exception as exc:
            if machine is None or getattr(machine, "current_state", None) != before:
                raise
            label = before[1] if before else "unknown"
            _LOGGER.warning(
                f"{self._node_label()}: refused lifecycle transition {transition_id} in state {label}: {exc}"
            )
            return TransitionCallbackReturn.FAILURE

    def _health_reason(self) -> str:
        health = getattr(self.managed_process, "health", None)
        if health is None:
            return "running" if self.managed_process.is_running() else "not running"
        try:
            return health()[1]
        except Exception as exc:  # pragma: no cover - reporting must not fail a transition
            return f"health unavailable: {exc}"

    def _publish_process_health(self, ok: bool | None, reason: str) -> None:
        """``/supervision/process_health``: OK with the running process, ERROR with
        the reason it went down, STALE once it was stopped on purpose."""
        publisher = getattr(self, "_process_health_publisher", None)
        if publisher is None or DiagnosticStatus is None:
            return
        configuration = self.process_management_configuration
        namespace = "/" + str(getattr(configuration, "node_namespace", "") or "").strip("/")
        name = f"{namespace.rstrip('/')}/{getattr(configuration, 'node_name', '')}"
        status = DiagnosticStatus()
        status.level = (
            DiagnosticStatus.STALE if ok is None else DiagnosticStatus.OK if ok else DiagnosticStatus.ERROR
        )
        status.name = name
        status.message = reason
        status.hardware_id = str(getattr(configuration, "path", "") or "")
        pid = getattr(self.managed_process, "pid", None)
        values = {
            "wrapper_pid": str(os.getpid()),
            "process_pid": str(pid() if callable(pid) else ""),
            "kind": "stopped" if ok is None else "running" if ok else process_health_kind(reason),
        }
        status.values = [KeyValue(key=key, value=value) for key, value in values.items()]
        try:
            publisher.publish(status)
        except Exception as exc:  # pragma: no cover - reporting must not fail a transition
            self.get_logger().warn(f"Publishing the process health failed: {exc}")

    def process_monitor_callback(
        self
    ) -> None:
        """
            Callback for the process monitor timer.
        """

        health = getattr(self.managed_process, "health", None)
        if health is not None:
            ok, reason = health()
        else:
            ok, reason = self.managed_process.is_running(), "process is not running"

        if not ok:
            # A cancelled timer callback can already be queued when an operator
            # lifecycle transition stops the managed process.  In that case the
            # wrapper has left Active and a second deactivate request is invalid
            # in rcl_lifecycle (and used to crash the wrapper during warm
            # restart).  The executable runs this node on a single-threaded
            # executor, so observing the post-transition state here is a stable
            # guard against that stale callback.
            if not self._process_monitor_active:
                self._destroy_process_monitor_timer()
                self._error = False
                return
            self.get_logger().error(  # log: edge (the monitor timer is destroyed)
                f"Process health check failed: {reason}; deactivating (the system daemon recovers it)"
            )
            # Before the transition: the daemon takes this reason over the
            # bare "not ACTIVE" its transition event gives.
            self._publish_process_health(False, reason)
            self._error = True
            self._destroy_process_monitor_timer()
            try:
                self.trigger_deactivate()
            except Exception as exc:
                self.get_logger().error(  # log: edge (the monitor timer is destroyed)
                    "Failed to trigger lifecycle deactivation after process monitor failure: "
                    + str(exc)
                )
                self._error = False
                self.cleanup()
        else:
            return

#########################################################################
# Main:
#########################################################################

def main() -> None:
    """
        Main function.
    """
    
    parser = argparse.ArgumentParser(
        description="Managed node wrapper."
    )
    
    parser.add_argument(
        "configuration_file",
        type=str,
        help="The process management configuration file."
    )
    
    # Ignore everything after --ros-args
    args, _ = parser.parse_known_args()
    
    
    # args = parser.parse_args()

    rclpy.init(args=sys.argv)
    
    process_management_configuration = ProcessManagementConfiguration(
        args.configuration_file
    )

    _start_debug_listener(process_management_configuration.node_name)

    
    managed_node_wrapper = ManagedNodeWrapper(
        process_management_configuration
    )
    
    # multi_threaded_executor = rclpy.executors.MultiThreadedExecutor()
    
    # multi_threaded_executor.add_node(managed_node_wrapper)
    
    try:
        # multi_threaded_executor.spin()
        rclpy.spin(managed_node_wrapper)
        managed_node_wrapper.destroy_node()
        
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException, rclpy.exceptions.ROSInterruptException):
        _LOGGER.info("Received shutdown request. Shutting down gracefully.")
        managed_node_wrapper.cleanup()
        managed_node_wrapper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    except BaseException:
        # Any other end (an exception in a callback): the wrapped process runs
        # in a session of its own and outlived this wrapper (SIM 2026-12-10:
        # two tf_sim launches, two /clock bridges). End it, then fail.
        _LOGGER.error("The wrapper is ending on an exception; stopping its managed process.")
        try:
            managed_node_wrapper.cleanup()
        except Exception:  # silent: the exception below is the failure reported
            pass
        raise

    _LOGGER.debug("Finished shutting down.")
    
    return

if __name__ == "__main__":
    main()
