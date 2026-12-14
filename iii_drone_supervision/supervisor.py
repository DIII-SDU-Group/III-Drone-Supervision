"""Core supervision engine for III managed-node orchestration.

This module validates the supervision graph, expands dependency transitions,
tracks managed-node clients, and executes bringup/bringdown flows while
respecting configuration and activation dependencies.
"""

#########################################################################
# Imports:
#########################################################################

import yaml
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from typing import Optional
from threading import Thread, Lock
from time import monotonic, sleep

import rclpy
import rclpy.callback_groups
from rclpy.lifecycle import Node

from lifecycle_msgs.msg import State

from iii_drone_supervision.managed_node_client import ManagedNodeClient

# Daemon mode: how often every managed node is asked for its lifecycle state
# without blocking. Transition events update the cached state at once; this
# catches the ones that were missed (they are not latched). One get_state per
# node per period (~2 requests/s for the real profile's 16 nodes).
STATE_REFRESH_PERIOD_S = 8.0
STATE_ANSWER_TIMEOUT_S = 5.0
# After a lifecycle operation, its transition events may still be in flight
# (they travel apart from the change_state answers the operation verified):
# states are not judged until they settle.
OPERATION_SETTLE_S = 2.0

#########################################################################
# Class:
#########################################################################

class Supervisor:
    """
        Class for supervising the execution of the III-Drone system.
    """
    
    def __init__(
        self,
        supervision_config_file: str | dict,
        monitor_node_states: bool,
        node: Node
    ):
        """
            Constructor of the Supervisor class.
        """
        
        self._supervisor_config_file = supervision_config_file

        if isinstance(supervision_config_file, dict):
            self._supervision_config = deepcopy(supervision_config_file)
        else:
            with open(self._supervisor_config_file, 'r') as f:
                self._supervision_config = yaml.safe_load(f)

        self.node = node
        
        self._monitor_node_states = monitor_node_states
            
        self.validate_supervision_config(self._supervision_config)
        
        self._managed_nodes_dict: dict = self._supervision_config['managed_nodes']
        self._monitor_period_ms: int = self._supervision_config['monitor_period_ms']
        self._request_state_timeout_ms: int = self._supervision_config['request_state_timeout_ms']
        self._max_threads: int = self._supervision_config['max_threads']

        self._managed_node_clients: dict[ManagedNodeClient] = {}

        # Optional nodes (a mission capability) the last bringup left behind.
        self._degraded_nodes: dict[str, dict[str, str]] = {}
        self._degraded_nodes_lock = Lock()
        
        self._managed_node_transitions: list = self._expand_managed_node_transitions(self._managed_nodes_dict)
        self._leaf_keys: list = []
        self._transition_tree: dict = {}
        self._transition_tree, self._leaf_keys, self._root_keys = self._construct_transition_tree(self._managed_node_transitions)

        self.monitor_callback_group = rclpy.callback_groups.ReentrantCallbackGroup()

        message = "Initializing managed node clients..."
        
        self._log_debug(message)

        self.monitor_timer = None
        self.state_refresh_timer = None
        # Lifecycle operations (start, stop, shutdown) in progress: state
        # changes during one are the supervisor's own.
        self._operations_in_progress = 0
        self._operations_lock = Lock()
        self._last_operation_end = 0.0
        # Called as state_change_callback(key, previous, new, source) when a
        # node changes state outside a supervisor operation (it left ACTIVE
        # on its own, or came back), and as state_sweep_callback() after each
        # periodic sweep; the system manager sets them.
        self.state_change_callback = None
        self.state_sweep_callback = None
        # Called as transition_observer(key, operation, transition, phase,
        # detail) for every node transition an operation makes: phase is
        # begin, done, already or failed; operation bringup, bringdown or
        # shutdown; transition config, active or shutdown. The system
        # manager reports it as the operation's progress.
        self.transition_observer = None
        
        self._init_managed_node_clients()
        
        self._log_info("Supervisor initialized.")

    def destroy(self):
        if self.monitor_timer is not None:
            self.monitor_timer.cancel()
            self.node.destroy_timer(self.monitor_timer)
            self.monitor_timer = None

        if getattr(self, "state_refresh_timer", None) is not None:
            self.state_refresh_timer.cancel()
            self.node.destroy_timer(self.state_refresh_timer)
            self.state_refresh_timer = None

        for managed_node_client in list(self._managed_node_clients.values()):
            managed_node_client.destroy()
        self._managed_node_clients.clear()

    def _init_managed_node_clients(self):
        for key, node in self._managed_nodes_dict.items():
            managed_node_client = ManagedNodeClient(
                parent_node=self.node,
                monitor_period_ms=self._monitor_period_ms,
                monitor_state=self._monitor_node_states,
                request_state_timeout_ms=self._request_state_timeout_ms,
                node_name=node["node_name"],
                node_namespace=node["node_namespace"],
                monitor_callback_group=self.monitor_callback_group
            )

            managed_node_client.state_listener = (
                lambda previous, new, source, key=key: self._on_observed_state(key, previous, new, source)
            )
            self._managed_node_clients[key] = managed_node_client

        # In daemon mode state is refreshed explicitly by status and lifecycle
        # operations.  Creating this timer when monitoring is disabled caused
        # a perpetual, sequential sweep of every lifecycle service, competing
        # with command requests and turning a status call into a multi-second
        # operation under load.
        if self._monitor_node_states:
            self.monitor_timer = self.node.create_timer(
                self._monitor_period_ms / 1000,
                self._monitor_managed_nodes,
                callback_group=self.monitor_callback_group,
            )
        elif getattr(self, "state_refresh_timer", None) is None:
            # Daemon mode: transition events keep the cache current; a slow,
            # non-blocking sweep catches the missed ones (2026-12-08: the
            # camera wrapper deactivated itself and status said active for
            # 15 min).
            self.state_refresh_timer = self.node.create_timer(
                STATE_REFRESH_PERIOD_S,
                self._state_sweep,
                callback_group=self.monitor_callback_group,
            )

    def _state_sweep(self) -> None:
        self.refresh_states_async()
        callback = getattr(self, "state_sweep_callback", None)
        if callback is None:
            return
        try:
            callback()
        except Exception as exc:  # pragma: no cover - reporting must not stop the sweep
            self._log_warn(f"State sweep callback failed: {type(exc).__name__}: {exc}")

    def _operation_in_progress(self) -> bool:
        lock = getattr(self, "_operations_lock", None)
        if lock is None:
            return False
        with lock:
            return self._operations_in_progress > 0

    def _operations_guard(self) -> Lock:
        lock = getattr(self, "_operations_lock", None)
        if lock is None:
            self._operations_lock = lock = Lock()
            self._operations_in_progress = 0
        return lock

    def _begin_operation(self) -> None:
        with self._operations_guard():
            self._operations_in_progress += 1

    def _end_operation(self) -> None:
        with self._operations_guard():
            self._operations_in_progress = max(0, self._operations_in_progress - 1)
            self._last_operation_end = monotonic()

    def lifecycle_settled(self) -> bool:
        """No lifecycle operation runs or ended within OPERATION_SETTLE_S.

        Only then is a node that is not in its wanted state one that changed
        on its own, rather than one the supervisor is changing.
        """
        with self._operations_guard():
            if self._operations_in_progress > 0:
                return False
            return monotonic() - getattr(self, "_last_operation_end", 0.0) >= OPERATION_SETTLE_S

    def refresh_states_async(self) -> int:
        """Ask every managed node for its state without waiting; returns the requests sent.

        Skipped while a lifecycle operation runs: it reads and verifies the
        states it changes itself.
        """
        if self._operation_in_progress():
            return 0
        sent = 0
        for managed_node_client in list(self._managed_node_clients.values()):
            request = getattr(managed_node_client, "request_state_async", None)
            if request is None:
                continue
            try:
                if request(answer_timeout_s=STATE_ANSWER_TIMEOUT_S):
                    sent += 1
            except Exception as exc:  # pragma: no cover - the sweep must survive one node
                self._log_warn(
                    f"State refresh request failed for {managed_node_client.long_node_name}: "
                    f"{type(exc).__name__}: {exc}"
                )
        return sent

    def _on_observed_state(self, key: str, previous: State | None, new: State, source: str) -> None:
        """A node's cached state changed: report it when nobody asked for it."""
        if self._operation_in_progress():
            return
        callback = getattr(self, "state_change_callback", None)
        if callback is None:
            return
        try:
            callback(key, previous, new, source)
        except Exception as exc:  # pragma: no cover - reporting must not break state tracking
            self._log_warn(f"State change callback failed for {key}: {type(exc).__name__}: {exc}")

    def _notify_transition(self, key: str, operation: str, transition: str, phase: str,
                           detail: str | None = None) -> None:
        observer = getattr(self, "transition_observer", None)
        if observer is None:
            return
        try:
            observer(key, operation, transition, phase, detail)
        except Exception as exc:  # pragma: no cover - reporting must not break an operation
            self._log_warn(f"Transition observer failed for {key}: {type(exc).__name__}: {exc}")

    def lifecycle_observations(self) -> dict:
        """{key: (state, source, age_s)}: the cached state of every node, where it came from and its age."""
        observations = {}
        for key, managed_node_client in self._managed_node_clients.items():
            observe = getattr(managed_node_client, "state_observation", None)
            if observe is None:
                observations[key] = (managed_node_client.state, "none", None)
            else:
                observations[key] = observe()
        return observations
        
    def _monitor_managed_nodes(self):
        for key, managed_node_client in list(self._managed_node_clients.items()):
            managed_node_client: ManagedNodeClient
            try:
                managed_node_client.monitor_callback()
            except Exception as exc:
                self._log_warn(
                    f"Managed node monitor callback failed for {key}: {type(exc).__name__}: {exc}"
                )

    def start(self, *args, **kwargs) -> tuple[bool, list[dict]]:
        """Bring nodes up (see _run_start); state changes meanwhile are the supervisor's."""
        self._begin_operation()
        try:
            return self._run_start(*args, **kwargs)
        finally:
            self._end_operation()

    def stop(self, *args, **kwargs) -> tuple[bool, list[dict]]:
        """Bring nodes down (see _run_stop); state changes meanwhile are the supervisor's."""
        self._begin_operation()
        try:
            return self._run_stop(*args, **kwargs)
        finally:
            self._end_operation()

    def shutdown(self, *args, **kwargs) -> tuple[bool, list[str]]:
        """Shut nodes down (see _run_shutdown); state changes meanwhile are the supervisor's."""
        self._begin_operation()
        try:
            return self._run_shutdown(*args, **kwargs)
        finally:
            self._end_operation()

    def _run_start(
        self,
        activate: bool = True,
        message_callback: Optional[callable] = None,
        select_nodes: list[str] = [],
        restart_nodes: list[dict] = [],
        ignore_dependencies: bool = False,
        keep_dependents_active: bool = False
    ) -> tuple[bool, list[dict]]:
        """
            Method for starting the supervision process.
            keep_dependents_active: bring the selected nodes (and their
            dependencies) up without first bringing down the active nodes
            that depend on them (recovering a respawned node).
        """

        if len(select_nodes) > 0:
            failure = False
            message = "Starting system with selected nodes" + (" and their dependencies:" if not ignore_dependencies else ":")
            for select_node in select_nodes:
                message += f"\n\t{select_node}"

                if select_node not in self._managed_nodes_dict:
                    message = f"Node {select_node} not found in managed nodes."
                    self._log_error(message, message_callback)
                    failure = True
                    
            if failure:
                return False, []
                
            self._log_info(message, message_callback)
        
        if not rclpy.ok():
            return False, []

        # Gate on every node this start may transition: with dependencies,
        # the selection's dependency closure. A dependency whose state was
        # never read stays UNKNOWN and refuses its configure (powerline-slam,
        # 2026-10-05: tf after `start --select-nodes powerline_slam
        # --include-dependencies` 2 s after boot).
        if not select_nodes:
            wait_node_keys = None
        elif ignore_dependencies:
            wait_node_keys = select_nodes
        else:
            wait_node_keys = self._dependency_closure(select_nodes)
        managed_nodes_ready, missing_nodes = self.wait_for_managed_nodes(node_keys=wait_node_keys)
        unavailable_nodes: list[str] = []
        if not managed_nodes_ready:
            # An optional node whose process never offers its lifecycle
            # services degrades its capability; a required one fails the start.
            optional = self._optional_node_keys()
            if not missing_nodes or any(key not in optional for key in missing_nodes):
                return False, []
            unavailable_nodes = list(missing_nodes)
            self._log_warn(
                "Starting without optional nodes whose lifecycle services are unavailable: "
                + ", ".join(sorted(unavailable_nodes)),
                message_callback,
            )
        
        success, started_nodes = self._manage_nodes(
            'bringup',
            ("activation" if activate else "configuration"),
            message_callback=message_callback,
            select_nodes=select_nodes,
            remanage_nodes=restart_nodes,
            ignore_dependencies=ignore_dependencies,
            keep_dependents_active=keep_dependents_active,
            unavailable_nodes=unavailable_nodes,
        )
        
        if not success:
            return False, started_nodes
        
        return True, started_nodes
            
    def _run_stop(
        self,
        cleanup: bool = True,
        message_callback: Optional[callable] = None,
        select_nodes: list[str] = [],
        ignore_dependencies: bool = False
    ) -> tuple[bool, list[dict]]:
        """
            Method for stopping the supervision process.
        """
        
        if select_nodes is not None:
            message = "Stopping system with selected nodes and their dependencies:"
            
            failure = False
            for select_node in select_nodes:
                message += f"\n\t{select_node}"
                
                if select_node not in self._managed_nodes_dict:
                    message = f"Node {select_node} not found in managed nodes."
                    self._log_error(message, message_callback)
                    failure = True
                    
            if failure:
                return False, []
            
            self._log_info(message, message_callback)
        
        message = "Stopping supervision..."
        self._log_info(message, message_callback)

        stopped_nodes = []
    
        if len(self._managed_node_clients) > 0:
            success, stopped_nodes = self._manage_nodes(
                'bringdown',
                ("configuration" if cleanup else "activation"),
                message_callback=message_callback,
                select_nodes=select_nodes,
                ignore_dependencies=ignore_dependencies
            )
                
            if not success:
                return False, stopped_nodes
        
        return True, stopped_nodes

    def _run_shutdown(
        self,
        message_callback: Optional[callable] = None,
        select_nodes: list[str] = [],
        ignore_dependencies: bool = False
    ) -> tuple[bool,list[str]]:
        """
            Method for shutting down the system.
        """
        message = "Shutting down system..."
        self._log_info(message, message_callback)

        stop_success, _ = self.stop(
            message_callback=message_callback,
            select_nodes=select_nodes,
            ignore_dependencies=ignore_dependencies
        )
        if not stop_success:
            return False, []

        if len(self._managed_node_clients) != len(self._managed_nodes_dict):
            self._init_managed_node_clients()
        
        error_nodes = []
        
        for key, managed_node_client in list(self._managed_node_clients.items()):
            managed_node_client: ManagedNodeClient
            
            if len(select_nodes) > 0 and key not in select_nodes:
                continue
            
            message = f"Shutting down:\t{key}..."
            self._log_debug(message, message_callback)
            started = monotonic()
            self._notify_transition(key, 'shutdown', 'shutdown', 'begin')

            if not managed_node_client.request_shutdown():
                error_nodes.append(key)

                reason = (
                    f"shutdown failed in state {getattr(managed_node_client.state, 'label', '') or 'unknown'}"
                )
                detail = getattr(managed_node_client, "last_transition_failure", "")
                message = f"Shut down {key} failed: {reason}" + (f" ({detail})" if detail else "")
                self._log_error(message, message_callback)
                self._notify_transition(key, 'shutdown', 'shutdown', 'failed', reason)

            else:
                message = f"Shut down {key}: ok in {monotonic() - started:.1f} s"
                self._log_info(message, message_callback)
                self._notify_transition(key, 'shutdown', 'shutdown', 'done', "finalized")
                    
        return len(error_nodes) == 0, error_nodes
    
    def _get_node_states(self) -> dict:
        """
            Method for getting the states of the managed nodes.
        """
        clients = list(self._managed_node_clients.items())

        def read_state(item):
            key, managed_node_client = item
            refresh_state = getattr(managed_node_client, "refresh_state", None)
            if refresh_state is not None:
                request_state_timeout_ms = getattr(self, "_request_state_timeout_ms", 1000)
                state = refresh_state(timeout_ms=min(request_state_timeout_ms, 250))
            else:
                state = managed_node_client.state
            return key, state

        if len(clients) <= 1:
            return dict(read_state(item) for item in clients)

        # Lifecycle services are independent and all clients use the
        # supervisor's reentrant callback group.  Query them concurrently so a
        # status snapshot is bounded by one node timeout instead of the number
        # of nodes in the graph.
        worker_count = min(max(1, self._max_threads), len(clients))
        with ThreadPoolExecutor(max_workers=worker_count) as executor:
            return dict(executor.map(read_state, clients))

    def invalidate_node_state(self, node_key: str) -> None:
        """Forget a node's cached state because its process exited or was replaced."""
        managed_node_client = self._managed_node_clients.get(node_key)
        if managed_node_client is not None:
            managed_node_client.invalidate_state()

    def _optional_node_keys(self) -> set[str]:
        """Nodes that provide a mission capability (``optional`` in the config)."""
        return {
            key for key, node in self._managed_nodes_dict.items()
            if isinstance(node, dict) and node.get("optional")
        }

    def _degraded_store(self) -> tuple[dict, Lock]:
        store = getattr(self, "_degraded_nodes", None)
        lock = getattr(self, "_degraded_nodes_lock", None)
        if store is None or lock is None:
            self._degraded_nodes = store = {}
            self._degraded_nodes_lock = lock = Lock()
        return store, lock

    def degraded_nodes(self) -> dict[str, dict[str, str]]:
        """Optional nodes the last bringup could not bring up, with the reason.

        ``{key: {"capability": ..., "reason": ...}}``. A later bringup that
        brings a node up removes it.
        """
        store, lock = self._degraded_store()
        with lock:
            return {key: dict(value) for key, value in store.items()}

    def _transition_failure_reason(self, client, operation: str, transition: str) -> str:
        verbs = {
            'bringup': {'config': 'configure', 'active': 'activate'},
            'bringdown': {'config': 'cleanup', 'active': 'deactivate'},
        }
        detail = getattr(client, "last_transition_failure", "") or "the transition failed"
        return f"{verbs[operation][transition]} failed: {detail}"

    def refresh_node_state(self, key: str):
        """The node's state read now (a get_state round trip), or None when it cannot be read."""
        client = self._managed_node_clients.get(key)
        if client is None:
            return None
        try:
            return client.refresh_state()
        except Exception:  # silent: None means unknown; the caller proceeds as before
            return None

    def cached_node_states(self) -> dict:
        """Return the last transition-verified state without ROS round trips."""
        return {
            key: managed_node_client.state
            for key, managed_node_client in self._managed_node_clients.items()
        }

    def wait_for_managed_nodes(
        self,
        node_keys: list[str] | None = None,
        timeout_sec: float = 15.0,
        poll_sec: float = 0.2,
        on_wait=None,
    ) -> tuple[bool, list[str]]:
        """
            Wait until managed lifecycle services are discoverable and state can be read.
            on_wait(missing_keys) is called after every round that found some missing.
        """

        selected_keys = node_keys or list(self._managed_node_clients.keys())
        deadline = monotonic() + timeout_sec
        missing_keys = selected_keys

        while monotonic() < deadline:
            missing_keys = []
            for key in selected_keys:
                managed_node_client = self._managed_node_clients[key]
                refresh_state = getattr(managed_node_client, "refresh_state", None)
                state = refresh_state(timeout_ms=500) if refresh_state is not None else managed_node_client.state
                if state.id == State.PRIMARY_STATE_UNKNOWN:
                    missing_keys.append(key)

            if not missing_keys:
                return True, []
            if on_wait is not None:
                try:
                    on_wait(list(missing_keys))
                except Exception as exc:  # pragma: no cover - reporting must not break the wait
                    self._log_warn(f"Wait observer failed: {type(exc).__name__}: {exc}")

            sleep(min(poll_sec, max(0.0, deadline - monotonic())))

        if missing_keys:
            self._log_error(
                "Timed out waiting for lifecycle services from managed nodes: "
                + ", ".join(sorted(missing_keys))
            )

        return len(missing_keys) == 0, missing_keys

    def _dependency_closure(self, node_keys: list[str]) -> list[str]:
        """The given nodes and everything they depend on, transitively."""
        closure: list[str] = []
        pending = list(node_keys)
        while pending:
            key = pending.pop()
            if key in closure or key not in self._managed_nodes_dict:
                continue
            closure.append(key)
            node = self._managed_nodes_dict[key]
            for depend in ("config_depend", "active_depend"):
                pending.extend((node.get(depend) or {}).keys())
        return closure

    def _evaluate_dependency_chain(self) -> list[str]:
        """
            Method for evaluating the dependency chain. Returns a list of tuples (key, level) for dangling nodes, which is the nodes for which the dependencies are not satisfied.
        """
        
        dangling_nodes = []
        
        node_states = self._get_node_states()
        
        for key, node in self._managed_nodes_dict.items():
            active_depend = node.get("active_depend")
            config_depend = node.get("config_depend")
            
            if active_depend:
                for depend_key, depend_state in active_depend.items():
                    if depend_state == "active":
                        if node_states[key].id == State.PRIMARY_STATE_ACTIVE and node_states[depend_key].id != State.PRIMARY_STATE_ACTIVE:
                            dangling_nodes.append((key, "active"))
                            break
                        
                    elif depend_state == "config":
                        if node_states[key].id == State.PRIMARY_STATE_ACTIVE \
                                and (node_states[depend_key].id != State.PRIMARY_STATE_ACTIVE 
                                     and node_states[depend_key].id != State.PRIMARY_STATE_INACTIVE):
                            dangling_nodes.append((key, "active"))
                            break
                        
                    else:
                        raise RuntimeError("Invalid dependency state", depend_state)
                        
            if config_depend:
                for depend_key, depend_state in config_depend.items():
                    if depend_state == "active":
                        if (node_states[key].id == State.PRIMARY_STATE_ACTIVE 
                                or node_states[key].id == State.PRIMARY_STATE_INACTIVE) \
                                and node_states[depend_key].id != State.PRIMARY_STATE_ACTIVE:
                            dangling_nodes.append((key, "config"))
                            break
                        
                    elif depend_state == "config":
                        if (node_states[key].id == State.PRIMARY_STATE_ACTIVE 
                                or node_states[key].id == State.PRIMARY_STATE_INACTIVE) \
                                and (node_states[depend_key].id != State.PRIMARY_STATE_ACTIVE 
                                     and node_states[depend_key].id != State.PRIMARY_STATE_INACTIVE):
                            dangling_nodes.append((key, "config"))
                            break
                        
                    else:
                        raise RuntimeError("Invalid dependency state", depend_state)
                    
        return dangling_nodes
        
    def _log_info(
        self,
        message: str,
        message_callback: Optional[callable] = None
    ):
        """Helper function to log info messages and call the callback if defined."""
        self.node.get_logger().info(message)
        if message_callback:
            message_callback(message)
            
    def _log_debug(
        self,
        message: str,
        message_callback: Optional[callable] = None
    ):
        """Helper function to log debug messages and call the callback if defined."""
        self.node.get_logger().debug(message)
        if message_callback:
            message_callback(message)
    
    def _log_fatal(
        self,
        message: str,
        message_callback: Optional[callable] = None
    ):
        """Helper function to log fatal messages and call the callback if defined."""
        self.node.get_logger().fatal(message)
        if message_callback:
            message_callback(message)
    
    def _log_error(
        self,
        message: str,
        message_callback: Optional[callable] = None
    ):
        """Helper function to log error messages and call the callback if defined."""
        self.node.get_logger().error(message)
        if message_callback:
            message_callback(message)
            
    def _log_warn(
        self,
        message: str,
        message_callback: Optional[callable] = None
    ):
        """Helper function to log warning messages and call the callback if defined."""
        self.node.get_logger().warn(message)
        if message_callback:
            message_callback(message)

    def _evalaute_managed_tree_nodes(
        self,
        managed_tree_nodes: list[str]
    ) -> list[dict]:
        """
            Helper function to evaluate managed tree nodes.
        """
        managed_nodes = {}
        
        for key in managed_tree_nodes:
            node_key = self._transition_tree[key]["key"]
            transition = self._transition_tree[key]["transition"]
            
            if node_key not in managed_nodes:
                managed_nodes[node_key] = {
                    "key": node_key,
                    "transition": transition,
                }
            elif transition == "active":
                managed_nodes[node_key]["transition"] = transition
                
        return list(managed_nodes.values())

    def _expand_managed_tree_nodes(
        self,
        managed_tree_nodes: list[dict],
        operation: str,
    ) -> dict:
        """
            Helper function to expand managed tree nodes.
        """
        managed_nodes = {}
        
        def add_node(key: str):
            if key not in managed_nodes:
                managed_nodes[key] = self._transition_tree[key]
        
        for node in managed_tree_nodes:
            node_key = node["key"]
            transition = node["transition"]
            
            transition_key = f"{node_key}_{transition}"
            
            if operation == 'bringup' and transition == 'active':
                config_transition_key = f"{node_key}_config"
                add_node(config_transition_key)
                
            elif operation == 'bringdown' and transition == 'config':
                active_transition_key = f"{node_key}_active"
                add_node(active_transition_key)
                
            add_node(transition_key)
                
        return managed_nodes
        
    def _add_node_to_tree_recursive(
        self,
        key: str,
        transition_tree: dict,
        operation: str,
        ignore_dependencies: bool = False
    ) -> dict:
        """
            Helper function to add a node and its dependencies to the filtered transition tree.
        """
        transition_tree_copy = transition_tree.copy()
        dependencies = []

        tree_node = self._transition_tree[key]
        
        if key not in transition_tree_copy:
            transition_tree_copy[key] = tree_node
        
            dependencies.extend(tree_node["depends_on" if operation == 'bringup' else 'depends_by'])
            
            for dependency in dependencies:
                if ignore_dependencies:
                    dep_check_name = "_".join(dependency.split("_")[:-1])
                    key_check_name = "_".join(key.split("_")[:-1])

                    if dep_check_name != key_check_name:
                        continue
                    
                transition_tree_copy = self._add_node_to_tree_recursive(
                    dependency, 
                    transition_tree_copy,
                    operation,
                    ignore_dependencies=ignore_dependencies
                )
                
        return transition_tree_copy

    def _build_transition_tree(
        self,
        operation: str,
        level: str|dict,
        select_nodes: list[str],
        ignore_dependencies: bool = False
    ) -> dict:
        transition_tree = {}
            
        if isinstance(level, str):
            if level == 'configuration' and operation == 'bringup':
                for key, tree_node in self._transition_tree.items():
                    if (tree_node["transition"] == 'config' \
                            and (len(select_nodes) == 0 or tree_node["key"] in select_nodes)):
                        transition_tree = self._add_node_to_tree_recursive(
                            key,
                            transition_tree,
                            operation,
                            ignore_dependencies=len(select_nodes) > 0 and ignore_dependencies
                        )
                            
            elif level == 'activation' and operation == 'bringdown':
                for key, tree_node in self._transition_tree.items():
                    if (tree_node["transition"] == 'active' \
                            and (len(select_nodes) == 0 or tree_node["key"] in select_nodes)):
                        transition_tree = self._add_node_to_tree_recursive(
                            key,
                            transition_tree,
                            operation,
                            ignore_dependencies=len(select_nodes) > 0 and ignore_dependencies
                        )

            else:
                for key, tree_node in self._transition_tree.items():
                    if len(select_nodes) == 0 or tree_node["key"] in select_nodes:
                        transition_tree = self._add_node_to_tree_recursive(
                            key,
                            transition_tree,
                            operation,
                            ignore_dependencies=len(select_nodes) > 0 and ignore_dependencies
                        )
                        
        elif isinstance(level, dict):
            # transition_map = {
            #     "configuration": "config",
            #     "activation": "active"
            # }
            
            for key, _level in level.items():
                if key in select_nodes:
                    for tree_key, tree_node in self._transition_tree.items():
                        if tree_node["key"] == key and tree_node["transition"] == _level:
                            transition_tree = self._add_node_to_tree_recursive(
                                tree_key,
                                transition_tree,
                                operation,
                                ignore_dependencies=len(select_nodes) > 0 and ignore_dependencies
                            )
                            
                            break
                        
                else:
                    self._log_fatal(
                        f"Node {key} not found in selected nodes. When providing a dictionary for level, the keys must be in the select_nodes list."
                    )
                    
                    raise KeyError(f"Node {key} not found in selected nodes.")
                    
        return transition_tree

    def _get_transitions_from_level(
        self,
        level: str
    ) -> dict:
        """
            Getter for the transitions at a specific level.
        """
        transitions = {}
        
        for key, tree_node in self._transition_tree.items():
            if tree_node["transition"] == level:
                transitions[key] = tree_node
                
        return transitions
    
    def _merge_transitions(
        self,
        transitions_a: dict,
        transitions_b: dict,
        operation: str
    ):
        """
            Method for merging two transition dictionaries.
        """
        merged_transitions = transitions_a.copy()
        
        for key, tree_node in transitions_b.items():
            merged_transitions = self._add_node_to_tree_recursive(
                key,
                merged_transitions,
                operation
            )
            
        return merged_transitions
    
    def _get_ready_nodes(
        self,
        operation: str,
        transition_tree: dict
    ) -> list[str]:
        """
            Method for getting the ready nodes.
        """
        ready_nodes = []
        
        for key, tree_node in transition_tree.items():
            if len(tree_node["depends_on" if operation == 'bringup' else 'depends_by']) == 0:
                ready_nodes.append(key)
                
            else:
                no_keys_in_tree = True
                for depend_key in tree_node["depends_on" if operation == 'bringup' else 'depends_by']:
                    if depend_key in transition_tree:
                        no_keys_in_tree = False
                        break
                    
                if no_keys_in_tree:
                    ready_nodes.append(key)
                
        return ready_nodes

    def _manage_nodes(
        self, 
        operation: str, 
        level: str|dict,
        message_callback: Optional[callable] = None,
        select_nodes: list[str] = [],
        remanage_nodes: list[dict] = [],
        ignore_dependencies: bool = False,
        keep_dependents_active: bool = False,
        unavailable_nodes: list[str] = (),
    ) -> tuple[bool, list[dict]]:
        """
            General method for managing the state of the nodes.
            operation: 'bringup' or 'bringdown'
            level: 'activation' or 'configuration'
            message_callback: Optional callback for logging messages
            select_nodes: List of nodes to select for the operation
            remanage_nodes: List of nodes to remanage
            unavailable_nodes: optional nodes whose lifecycle services are
                unavailable; a bringup skips them like a failed optional node

            A bringup failure of an optional node (one that provides a mission
            capability) does not fail the bringup: the node and the optional
            nodes depending on it are skipped and recorded as degraded
            (degraded_nodes()); the rest comes up. A required node that would
            depend on a skipped one fails the bringup.
        """
        # Ensure valid operation and level inputs
        assert operation in ['bringup', 'bringdown'], "Invalid operation. Must be 'bringup' or 'bringdown'."
        assert level in ['activation', 'configuration'] or isinstance(level,dict), "Invalid level. Must be 'activation' or 'configuration'."

        if isinstance(level, dict):
            for key, _level in level.items():
                if key not in select_nodes:
                    self._log_error(
                        f"Node {key} not found in selected nodes. When providing a dictionary for level, the keys must be in the select_nodes list.",
                        message_callback
                    )
                    
                    return False, []

        # Log the start of the operation
        self._log_info(
            f"{operation.capitalize()} managed nodes at {level} level...",
            message_callback
        )
        
        # Check if there are dangling nodes. A respawned node is unconfigured
        # while the nodes depending on it are still active: recovering it must
        # not bring them down (and nothing would bring them back up).
        if operation == 'bringup':
            dangling_nodes = (
                self._evaluate_dependency_chain()
                if not ignore_dependencies and not keep_dependents_active else []
            )
            
            if len(dangling_nodes) > 0:
                message = "Dangling nodes detected. The following nodes have dependencies that are not satisfied:"
                for node in dangling_nodes:
                    message += f"\n\t{node[0]}: {node[1]}"
                    
                message += "\nBringing down dangling nodes..."
                self._log_warn(message, message_callback)
                
                success, managed_nodes = self._manage_nodes(
                    'bringdown',
                    {key: _level for key, _level in dangling_nodes},
                    message_callback=message_callback,
                    select_nodes=[node[0] for node in dangling_nodes]
                )
                
                if not success:
                    message = "Failed to bring down all dangling nodes. The following nodes were not brought down:"
                    for key, _level in dangling_nodes:
                        if key not in [node["key"] for node in managed_nodes]:
                            message += f"\n\t{key}: {_level}"
                        
                    message += "\nThe following nodes were brought down:"
                    for node in managed_nodes:
                        message += f"\n\t{node['key']}: {node['transition']}"
                        
                    self._log_error(message, message_callback)

                    return False, []

        # Remove nodes that are not relevant to the current operation
        transition_tree = self._build_transition_tree(
            operation,
            level,
            select_nodes,
            ignore_dependencies=ignore_dependencies
        )
        transition_tree = self._merge_transitions(
            transition_tree,
            self._expand_managed_tree_nodes(
                remanage_nodes, 
                operation
            ),
            operation
        )

        # Initialize lists for tracking nodes and threads
        threads = {}
        ready_tree_nodes = self._get_ready_nodes(
            operation, 
            transition_tree
        )
        started_tree_nodes = []
        managed_tree_nodes = []
        waiting_tree_nodes = list(transition_tree.keys())

        # Remove unneeded nodes from ready list
        for key in ready_tree_nodes.copy():
            if key not in transition_tree:
                ready_tree_nodes.remove(key)

        # Remove initial nodes from waiting list
        for key in ready_tree_nodes:
            waiting_tree_nodes.remove(key)

        # List to track errors
        errors = []

        # Bringup only: optional nodes' failed or skipped transitions, by tree
        # key, with the reason. They never become errors.
        optional_keys = self._optional_node_keys() if operation == 'bringup' else set()
        optional_failures: dict[str, str] = {}
        for tree_key, tree_node in transition_tree.items():
            if tree_node["key"] in unavailable_nodes and tree_node["key"] in optional_keys:
                optional_failures[tree_key] = "lifecycle services are not available (the process is not running?)"
                if tree_key in ready_tree_nodes:
                    ready_tree_nodes.remove(tree_key)
                if tree_key in waiting_tree_nodes:
                    waiting_tree_nodes.remove(tree_key)

        # Locks for thread safety
        managed_tree_nodes_lock = Lock()
        errors_lock = Lock()

        # cnt = 0
        # cnt_lock = Lock()
        
        def manage_node(node_key: str, transition: str):
            """
                Method for managing a single node state.
            """
            # Define verbs for logging purposes
            verbs = {
                'bringup': {'config': 'Configuring', 'active': 'Activating'},
                'bringdown': {'config': 'Cleaning up', 'active': 'Deactivating'}
            }
            verb_past = {
                'bringup': {'config': 'Configured', 'active': 'Activated'},
                'bringdown': {'config': 'Cleaned up', 'active': 'Deactivated'}
            }
            
            # Log the operation for the current node (the result is the INFO line)
            self._log_debug(
                f"{verbs[operation][transition]}:\t{node_key}...",
                message_callback
            )
            started = monotonic()
            self._notify_transition(node_key, operation, transition, 'begin')
            
            # Get the node client
            managed_node_client: ManagedNodeClient = self._managed_node_clients[node_key]

            nonlocal managed_tree_nodes
            nonlocal errors

            def record_failure(message: str) -> None:
                # The failure of an optional node is recorded, not an error.
                if node_key in optional_keys:
                    optional_failures[f"{node_key}_{transition}"] = self._transition_failure_reason(
                        managed_node_client, operation, transition
                    )
                else:
                    errors.append(message)
            
            success = False
            already_managed = False

            # Handle configuration and activation for bringup and bringdown operations
            if transition == 'config':
                if operation == 'bringup':
                    if managed_node_client.is_configured:
                        success = True
                        already_managed = True
                    elif managed_node_client.request_configure():
                        success = True
                    else:
                        with errors_lock:
                            record_failure(f"Failure on configuration of node {node_key}.")
                elif operation == 'bringdown':
                    if not managed_node_client.is_configured:
                        success = True
                        already_managed = True
                    elif managed_node_client.request_cleanup():
                        success = True
                    else:
                        with errors_lock:
                            record_failure(f"Failure on cleanup of node {node_key}.")
            elif transition == 'active':
                if operation == 'bringup':
                    if managed_node_client.is_active:
                        success = True
                        already_managed = True
                    elif managed_node_client.request_activate():
                        success = True
                    else:
                        with errors_lock:
                            record_failure(f"Failure on activation of node {node_key}.")
                elif operation == 'bringdown':
                    if not managed_node_client.is_active:
                        success = True
                        already_managed = True
                    elif managed_node_client.request_deactivate():
                        success = True
                    else:
                        with errors_lock:
                            record_failure(f"Failure on deactivation of node {node_key}.")
            else:
                with errors_lock:
                    record_failure(f"Invalid transition: {transition}")
            
            if success:
                with managed_tree_nodes_lock:
                    managed_tree_nodes.append(f"{node_key}_{transition}")

                if already_managed:
                    self._log_debug(
                        f"{verb_past[operation][transition]}:\t{node_key} already {verb_past[operation][transition].lower()}.",
                        message_callback
                    )
                    self._notify_transition(node_key, operation, transition, 'already')

                else:
                    self._log_info(
                        f"{verb_past[operation][transition]} {node_key}: ok in {monotonic() - started:.1f} s",
                        message_callback
                    )
                    self._notify_transition(node_key, operation, transition, 'done')
            else:
                reason = self._transition_failure_reason(managed_node_client, operation, transition)
                if node_key in optional_keys:
                    capability = (self._managed_nodes_dict.get(node_key) or {}).get("capability") or "?"
                    self._log_warn(
                        f"{verbs[operation][transition]} {node_key} failed "
                        f"(optional, capability {capability} unavailable): {reason}",
                        message_callback
                    )
                else:
                    self._log_error(
                        f"{verbs[operation][transition]} {node_key} failed: {reason}",
                        message_callback
                    )
                self._notify_transition(node_key, operation, transition, 'failed', reason)
                
        failed = False

        def propagate_optional_failures() -> bool:
            """Skip waiting transitions that need a failed optional one.

            Returns True when a required node would need one (an error)."""
            changed = True
            while changed:
                changed = False
                with errors_lock:
                    failed_keys = dict(optional_failures)
                for waiting_tree_key in waiting_tree_nodes.copy():
                    dependencies = (
                        self._transition_tree[waiting_tree_key]["depends_on"]
                        if operation == 'bringup'
                        else self._transition_tree[waiting_tree_key]["depends_by"]
                    )
                    blocking = next((dep for dep in dependencies if dep in failed_keys), None)
                    if blocking is None:
                        continue
                    blocking_node = self._transition_tree[blocking]["key"]
                    waiting_node = self._transition_tree[waiting_tree_key]["key"]
                    waiting_tree_nodes.remove(waiting_tree_key)
                    changed = True
                    if waiting_node == blocking_node:
                        reason = failed_keys[blocking]
                    else:
                        reason = f"not started: needs {blocking_node}, which did not come up ({failed_keys[blocking]})"
                    if waiting_node in optional_keys:
                        with errors_lock:
                            optional_failures[waiting_tree_key] = reason
                    else:
                        with errors_lock:
                            errors.append(
                                f"Required node {waiting_node} needs optional node {blocking_node}, "
                                f"which did not come up ({failed_keys[blocking]})."
                            )
            with errors_lock:
                return len(errors) > 0
        
        while len(ready_tree_nodes) > 0 or len(waiting_tree_nodes) > 0:
            
            if failed:
                break
            
            if propagate_optional_failures():
                break

            if len(threads) < self._max_threads:
                ready_tree_nodes_copy = ready_tree_nodes.copy()
                for tree_key in ready_tree_nodes_copy:
                    thread = Thread(
                        target=manage_node,
                        args=(
                            self._transition_tree[tree_key]["key"], 
                            self._transition_tree[tree_key]["transition"]
                        )
                    )
                    
                    thread.start()
                    threads[tree_key] = thread
                    started_tree_nodes.append(tree_key)
                    ready_tree_nodes.remove(tree_key)

            while True:
                one_finished = False
                
                with errors_lock:
                    if len(errors) > 0:
                        self._log_fatal(
                            f"Errors occurred during {operation}:",
                            message_callback
                        )
                        for error in errors:
                            self._log_fatal(
                                error,
                                message_callback
                            )

                        failed = True
                        
                        break
                    
                with managed_tree_nodes_lock:
                    started_tree_nodes_copy = started_tree_nodes.copy()
                    with errors_lock:
                        finished_keys = set(managed_tree_nodes) | set(optional_failures)
                    
                    for finished_tree_key in finished_keys:
                        if finished_tree_key in started_tree_nodes_copy:
                            one_finished = True
                            started_tree_nodes.remove(finished_tree_key)
                            threads[finished_tree_key].join()
                            threads.pop(finished_tree_key)

                # Nothing is running (every ready transition was skipped):
                # re-evaluate the waiting ones instead of waiting forever.
                if not started_tree_nodes and not ready_tree_nodes:
                    one_finished = True
                            
                if one_finished:
                    if propagate_optional_failures():
                        failed = True
                        break

                    waiting_tree_nodes_copy = waiting_tree_nodes.copy()
                    
                    for waiting_tree_key in waiting_tree_nodes_copy:
                        dependencies = self._transition_tree[waiting_tree_key]["depends_on"] if operation == 'bringup' else self._transition_tree[waiting_tree_key]["depends_by"]
                        # Only the transitions of this operation count (a
                        # filtered copy: the shared tree keeps its edges).
                        dependencies = [dep_key for dep_key in dependencies if dep_key in transition_tree]
                        
                        if all(dependency in managed_tree_nodes for dependency in dependencies):
                            ready_tree_nodes.append(waiting_tree_key)
                            waiting_tree_nodes.remove(waiting_tree_key)
                            
                    if len(started_tree_nodes) == 0 and len(ready_tree_nodes) == 0 and len(waiting_tree_nodes) > 0:
                        self._log_fatal(
                            f"Circular dependency detected. Unmanaged nodes: {waiting_tree_nodes}.",
                            message_callback
                        )
                        failed = True
                        break
                    
                    break
                
                sleep(0.1)

        for thread in threads.values():
            thread.join()

        with errors_lock:
            if len(errors) > 0:
                failed = True
            
        managed_nodes = self._evalaute_managed_tree_nodes(managed_tree_nodes)

        if operation == 'bringup':
            self._record_optional_failures(transition_tree, optional_failures, message_callback)

        if failed:
            message = f"Failed to {operation} system. Failure on the following nodes:"
            for tree_node in waiting_tree_nodes:
                message += f"\n\t{self._transition_tree[tree_node]['key']}_{self._transition_tree[tree_node]['transition']}"
            for tree_node in started_tree_nodes:
                message += f"\n\t{self._transition_tree[tree_node]['key']}_{self._transition_tree[tree_node]['transition']}"
            if errors:
                message += "\nErrors:"
                for error in errors:
                    message += f"\n\t{error}"
            message += "\nSuccessfully managed nodes:"
            for managed_node in managed_nodes:
                message += f"\n\t{managed_node['key']}: {managed_node['transition']}"
            self._log_fatal(
                message,
                message_callback
            )
            
            return False, managed_nodes
                            
        final_verbs = {
            'bringup': 'brought up',
            'bringdown': 'brought down'
        }
        
        self._log_info(
            f"Nodes successfully {final_verbs[operation]} to level {level}.",
            message_callback
        )

        return True, managed_nodes

    def _record_optional_failures(
        self,
        transition_tree: dict,
        optional_failures: dict[str, str],
        message_callback: Optional[callable] = None,
    ) -> None:
        """Update degraded_nodes() from one bringup's transitions."""
        failed_nodes: dict[str, str] = {}
        for tree_key, reason in optional_failures.items():
            node_key = self._transition_tree[tree_key]["key"]
            failed_nodes.setdefault(node_key, reason)
        brought_up = {tree_node["key"] for tree_node in transition_tree.values()} - set(failed_nodes)
        store, lock = self._degraded_store()
        with lock:
            for node_key in brought_up:
                store.pop(node_key, None)
            for node_key, reason in failed_nodes.items():
                node = self._managed_nodes_dict.get(node_key, {})
                store[node_key] = {
                    "capability": str(node.get("capability", "")),
                    "reason": reason,
                }
        if failed_nodes:
            message = "Brought up without these optional nodes (their capabilities are unavailable):"
            for node_key, reason in sorted(failed_nodes.items()):
                capability = self._managed_nodes_dict.get(node_key, {}).get("capability", "")
                message += f"\n\t{node_key} ({capability}): {reason}"
            self._log_warn(message, message_callback)

    @staticmethod
    def validate_supervision_config(supervision_config: dict):
        """
            Method for validating the supervision configuration.
        """
        
        assert 'monitor_period_ms' in supervision_config, 'Key "monitor_period_ms" not found in supervision configuration.'
        assert isinstance(supervision_config['monitor_period_ms'], int), 'Key "monitor_period_ms" must be an integer.'
        assert 'request_state_timeout_ms' in supervision_config, 'Key "request_state_timeout_ms" not found in supervision configuration.'
        assert isinstance(supervision_config['request_state_timeout_ms'], int), 'Key "request_state_timeout_ms" must be an integer.'
        assert 'max_threads' in supervision_config, 'Key "max_threads" not found in supervision configuration.'
        assert isinstance(supervision_config['max_threads'], int), 'Key "max_threads" must be an integer.'
        assert 'managed_nodes' in supervision_config, 'Key "managed_nodes" not found in supervision configuration.'
        
        managed_nodes: dict = supervision_config['managed_nodes']
        
        assert managed_nodes is not None and len(managed_nodes) > 0, 'Key "managed_nodes" must contain at least one node.'

        managed_node_keys_list = list(managed_nodes.keys())
        
        for key, node in managed_nodes.items():
            assert 'node_name' in node, 'Key "node_name" not found in managed node configuration.'
            assert isinstance(node['node_name'], str), 'Key "node_name" must be a string.'
            assert 'node_namespace' in node, 'Key "namespace" not found in managed node configuration.'
            assert isinstance(node['node_namespace'], str), 'Key "node_namespace" must be a string.'
            if "optional" in node:
                assert isinstance(node["optional"], bool), 'Key "optional" must be a boolean.'
            if "capability" in node:
                assert isinstance(node["capability"], str), 'Key "capability" must be a string.'
            
            if "active_depend" in node:
                for active_depend_key, active_depend_state in node["active_depend"].items():
                    assert str(active_depend_key) in managed_node_keys_list, f'Key "{active_depend_key}" not found in managed node configuration.'
                    assert active_depend_key != key, 'Node cannot depend on itself.'
                    assert str(active_depend_state) in ["active", "config"], 'Dependency must be either "active" or "config".'
                    
            if "config_depend" in node:
                for config_depend_key, config_depend_state in node["config_depend"].items():
                    assert str(config_depend_key) in managed_node_keys_list, f'Key "{config_depend_key}" not found in managed node configuration.'
                    assert config_depend_key != key, 'Node cannot depend on itself.'
                    assert str(config_depend_state) in ["active", "config"], 'Dependency must be either "active" or "config".'

    def _expand_managed_node_transitions(
        self, 
        managed_nodes: dict
    ) -> list:
        """
            Method for expanding the managed nodes into a list of transitions.
        """
        
        def create_entry(key, transition, depends_on):
            """
                Helper function for creating an entry in the managed node transitions list.
            """
            entry = {
                "key": key,
                "transition": transition,
                "depends_on": []
            }
            
            if depends_on:
                for depend_key, depend_transition in depends_on.items():
                    entry["depends_on"].append({
                        "key": depend_key,
                        "transition": depend_transition
                    })

            if transition == "active":
                entry["depends_on"].append({
                    "key": key,
                    "transition": "config"
                })
            
            return entry

        config_transitions = []
        active_transitions = []

        for key, node in managed_nodes.items():
            config_entry = create_entry(key, "config", node.get("config_depend"))
            active_entry = create_entry(key, "active", node.get("active_depend"))
            
            config_transitions.append(config_entry)
            active_transitions.append(active_entry)
            
        managed_node_transitions = config_transitions + active_transitions

        return managed_node_transitions
    
    def _construct_transition_tree(
        self,
        managed_node_transitions: list
    ) -> list:
        """
            Method for creating the transition tree.
        """
        
        managed_node_transitions_copy = deepcopy(managed_node_transitions)
        keys = [entry["key"] for entry in managed_node_transitions_copy]
        
        transition_tree = {}
        leaf_keys = []
        
        for entry in managed_node_transitions:
            key = entry["key"]
            transition = entry["transition"]
            depends_on = entry["depends_on"]
            
            tree_key = f"{key}_{transition}"
            
            if tree_key in transition_tree:
                raise Exception(f"Duplicate key found in managed node transitions: {key}")
            
            tree_entry = {
                "key": key,
                "transition": transition,
                "depends_on": [],
                "depends_by": []
            }
            
            for depend in depends_on:
                depend_key = depend["key"]
                depend_transition = depend["transition"]
                
                depend_tree_key = f"{depend_key}_{depend_transition}"
                
                if depend_key not in keys:
                    raise Exception(f"Dependency not found in managed node transitions: {depend_key}")
                
                tree_entry["depends_on"].append(depend_tree_key)
                
                if depend_tree_key in transition_tree:
                    transition_tree[depend_tree_key]["depends_by"].append(tree_key)
                    
            transition_tree[tree_key] = tree_entry

            if len(tree_entry["depends_on"]) == 0:
                leaf_keys.append(tree_key)
                    
            for other_tree_key in transition_tree:
                if tree_key in transition_tree[other_tree_key]["depends_on"]:
                    tree_entry["depends_by"].append(other_tree_key)

        root_keys = []
        
        for tree_key in transition_tree:
            if len(transition_tree[tree_key]["depends_by"]) == 0:
                root_keys.append(tree_key)
        
        return transition_tree, leaf_keys, root_keys
        
    @property
    def managed_nodes(self) -> list[str]:
        """
            Getter for the managed nodes.
        """
        return list(self._managed_nodes_dict.keys())
                
            
            
                
    
        
                

    
            
        
        
