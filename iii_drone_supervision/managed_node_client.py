"""Client helpers for interacting with managed lifecycle nodes.

`ManagedNodeClient` wraps the lifecycle service/action surface needed by the
supervision layer so the rest of the package can reason in terms of node state
and requested transitions instead of raw ROS calls.
"""

#########################################################################
# Imports:
#########################################################################

from threading import Event
from time import monotonic, sleep

import rclpy
from rclpy._rclpy_pybind11 import InvalidHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.lifecycle import Node

from lifecycle_msgs.msg import State, Transition, TransitionEvent
from lifecycle_msgs.srv import GetState, ChangeState

# lifecycle_msgs/Transition ids -> the names used in log lines.
TRANSITION_LABELS = {
    Transition.TRANSITION_CONFIGURE: "configure",
    Transition.TRANSITION_CLEANUP: "cleanup",
    Transition.TRANSITION_ACTIVATE: "activate",
    Transition.TRANSITION_DEACTIVATE: "deactivate",
    Transition.TRANSITION_UNCONFIGURED_SHUTDOWN: "shutdown",
    Transition.TRANSITION_INACTIVE_SHUTDOWN: "shutdown",
    Transition.TRANSITION_ACTIVE_SHUTDOWN: "shutdown",
}


#########################################################################
# Class:
#########################################################################

class ManagedNodeClient:
    def __init__(
        self,
        parent_node: Node,
        monitor_state: bool,
        monitor_period_ms: int,
        request_state_timeout_ms: int,
        node_name: str,
        node_namespace: str,
        monitor_callback_group: ReentrantCallbackGroup,
        **kwargs
    ):
        """
            Constructor of the ManagedNodeClient class.
        """
        
        self.monitor_state = monitor_state
        
        self.node_name = node_name
        if self.node_name[0] == '/':
            self.node_name = self.node_name[1:]
        if self.node_name[-1] == '/':
            self.node_name = self.node_name[:-1]
        
        self.node_namespace = node_namespace
        try:
            if self.node_namespace[0] == '/':
                self.node_namespace = self.node_namespace[1:]
            if self.node_namespace[-1] == '/':
                self.node_namespace = self.node_namespace[:-1]
        except IndexError:  # silent: not a valid value; the fallback stands in
            pass
                
        self.long_node_name = f'/{self.node_namespace}/{self.node_name}' if self.node_namespace != "" else f'/{self.node_name}'

        self.parent_node = parent_node
        
        self.monitor_callback_group = monitor_callback_group

        if not rclpy.ok():
            return
        
        self.get_state_client = self.parent_node.create_client(
            GetState,
            f'{self.long_node_name}/get_state',
            callback_group=self.monitor_callback_group
        )
        
        self.change_state_client = self.parent_node.create_client(
            ChangeState,
            f'{self.long_node_name}/change_state',
            callback_group=self.monitor_callback_group
        )

        self._request_state_timeout_ms = request_state_timeout_ms
        
        self._is_transitioning = False
        self._destroyed = False

        self._state: State = State()
        self._state.id = State.PRIMARY_STATE_UNKNOWN
        self._state.label = 'UNKNOWN'
        # Where the cached state came from ("query", "event" or "none") and
        # when (monotonic seconds); see state_observation().
        self._observed_source = "none"
        self._observed_at: float | None = None
        # Called as listener(previous_state, new_state, source) when the
        # cached state id changes; the supervisor sets it.
        self.state_listener = None
        # The one non-blocking get_state request in flight: (future, sent_at).
        self._async_request = None

        # A node can leave a state on its own (a wrapper whose process died
        # deactivates itself). Its transition events update the cached state
        # at once; transition events are not latched, so a missed one is
        # caught by the supervisor's periodic request_state_async().
        self.transition_event_subscriber = parent_node.create_subscription(
            TransitionEvent,
            f'{self.long_node_name}/transition_event',
            self.transition_event_callback,
            10,
            callback_group=self.monitor_callback_group,
        )

        self._update_state()
        
        if not rclpy.ok():
            return

        # self.monitor_timer = parent_node.create_timer(
        #     monitor_period_ms / 1000,
        #     self.monitor_callback
        # )
        
    def _update_state(
        self,
        overwrite_timeout_ms: int = None
    ) -> State:
        """
            Method for updating the state of the managed node.
        """

        request = GetState.Request()
        if getattr(self, "_destroyed", False) or getattr(self, "get_state_client", None) is None:
            return self._state
        
        timeout_ms = self._request_state_timeout_ms if overwrite_timeout_ms is None else overwrite_timeout_ms
        service_timeout_sec = 0.2
        if timeout_ms is not None and timeout_ms >= 0:
            service_timeout_sec = min(service_timeout_sec, timeout_ms / 1000)

        try:
            service_ready = self.get_state_client.wait_for_service(service_timeout_sec)
        except (InvalidHandle, RuntimeError) as exc:
            if self.monitor_state and rclpy.ok():
                self.parent_node.get_logger().warn(
                    f'ManagedNodeClient._request_state(): Failed to check state service of node "{self.long_node_name}": {type(exc).__name__}: {exc}'
                )
            self._state = State()
            self._state.id = State.PRIMARY_STATE_UNKNOWN
            self._state.label = 'UNKNOWN'
            return self._state

        if not service_ready:
            if self.monitor_state:
                if self._state is None or self._state.id != State.PRIMARY_STATE_UNKNOWN:
                    self.parent_node.get_logger().warn(f'ManagedNodeClient._request_state(): Failed to get state of node "{self.long_node_name}", get_state server not responding.')
                self._state = State()
                self._state.id = State.PRIMARY_STATE_UNKNOWN
                self._state.label = 'UNKNOWN'
            return self._state

        event = Event()
        
        def future_callback(future):
            nonlocal event
            event.set()

        try:
            future = self.get_state_client.call_async(request)
        except (InvalidHandle, RuntimeError) as exc:
            if self.monitor_state and rclpy.ok():
                self.parent_node.get_logger().warn(
                    f'ManagedNodeClient._request_state(): Failed to request state of node "{self.long_node_name}": {type(exc).__name__}: {exc}'
                )
            self._state = State()
            self._state.id = State.PRIMARY_STATE_UNKNOWN
            self._state.label = 'UNKNOWN'
            return self._state
        
        future.add_done_callback(future_callback)

        start = monotonic()

        finished = False

        while rclpy.ok():
            finished = event.wait(0.1)
            
            if finished:
                break

            if timeout_ms >= 0 and (monotonic() - start) * 1000 > timeout_ms:
                break

        result: GetState.Response | None = future.result() if finished else None
        
        # with self.monitor_node_lock:
        #     future = self.get_state_client.call_async(request)
        
        #     rclpy.spin_until_future_complete(
        #         self.monitor_node, 
        #         future,
        #         timeout_sec=self._request_state_timeout_ms / 1000 if overwrite_timeout_ms is None else overwrite_timeout_ms / 1000
        #     )

        #     result: GetState.Response = future.result()

        #     if result is None:
        #         self.get_state_client.remove_pending_request(future)
        
        state: State = None
            
        if finished and result is not None:
            if self._state is not None and self._state.id == State.PRIMARY_STATE_UNKNOWN:
                self.parent_node.get_logger().info(f'Reacquired state of node "{self.long_node_name}".')
                
            state = result.current_state
        else:
            get_state_client = getattr(self, "get_state_client", None)
            if get_state_client is not None:
                get_state_client.remove_pending_request(future)
            if self.monitor_state:
                if rclpy.ok():
                    if self._state is not None and self._state.id != State.PRIMARY_STATE_UNKNOWN:
                        self.parent_node.get_logger().warn(f'Failed to get state of node "{self.long_node_name}".')
                state = State()
                state.id = State.PRIMARY_STATE_UNKNOWN
                state.label = 'UNKNOWN'
            
        if self.monitor_state or state is not None and state.id != State.PRIMARY_STATE_UNKNOWN:
            answered = finished and result is not None
            self._observe(state, "query" if answered else "none")
        
        return self._state

    def _observe(self, state: State, source: str) -> None:
        """Cache ``state`` as observed from ``source`` and tell the listener."""
        previous = getattr(self, "_state", None)
        self._state = state
        self._observed_source = source
        self._observed_at = monotonic()
        listener = getattr(self, "state_listener", None)
        if listener is None or state is None:
            return
        if previous is not None and previous.id == state.id:
            return
        try:
            listener(previous, state, source)
        except Exception as exc:  # pragma: no cover - a listener must not break state tracking
            try:
                self.parent_node.get_logger().warn(
                    f'State listener for "{self.long_node_name}" failed: {type(exc).__name__}: {exc}'
                )
            except Exception:  # silent: reporting never fails its caller
                pass

    def state_observation(self) -> tuple[State, str, float | None]:
        """The cached state, its source ("query", "event", "none") and its age in seconds."""
        observed_at = getattr(self, "_observed_at", None)
        age = None if observed_at is None else max(0.0, monotonic() - observed_at)
        return self._state, getattr(self, "_observed_source", "none"), age

    def request_state_async(self, answer_timeout_s: float = 5.0) -> bool:
        """Ask the node for its state without waiting; the answer updates the cache.

        At most one request is in flight. A request unanswered after
        ``answer_timeout_s`` is dropped and the cached state kept (a failed
        refresh does not invent a state; a dead process is reported by its
        exit). An answer is discarded when another observation (a transition
        event or a synchronous refresh) arrived after the request was sent:
        that observation is at least as new.
        """
        if getattr(self, "_destroyed", False):
            return False
        client = getattr(self, "get_state_client", None)
        if client is None:
            return False
        now = monotonic()
        pending = getattr(self, "_async_request", None)
        if pending is not None:
            future, sent_at = pending
            if not future.done() and now - sent_at < answer_timeout_s:
                return False
            if not future.done():
                try:
                    client.remove_pending_request(future)
                except Exception:  # silent: teardown or cleanup, best effort
                    pass
            self._async_request = None
        try:
            if not client.service_is_ready():
                return False
            future = client.call_async(GetState.Request())
        except (InvalidHandle, RuntimeError):  # silent: a status read never fails; the fallback stands in
            return False
        self._async_request = (future, now)
        future.add_done_callback(lambda done, sent_at=now: self._on_async_state(done, sent_at))
        return True

    def _on_async_state(self, future, sent_at: float) -> None:
        pending = getattr(self, "_async_request", None)
        if pending is not None and pending[0] is future:
            self._async_request = None
        if getattr(self, "_destroyed", False):
            return
        try:
            result = future.result()
        except Exception:  # silent: reporting never fails its caller
            return
        if result is None:
            return
        observed_at = getattr(self, "_observed_at", None)
        if observed_at is not None and observed_at > sent_at:
            return
        self._observe(result.current_state, "query")

    def invalidate_state(self) -> None:
        """
            Forget the cached state, e.g. when the node's process exits or is
            replaced: without state monitoring a failed refresh keeps the cached
            state, which would otherwise report the dead process's state for
            its successor.
        """

        state = State()
        state.id = State.PRIMARY_STATE_UNKNOWN
        state.label = 'UNKNOWN'
        self._state = state
        self._observed_source = "none"
        self._observed_at = monotonic()

    def refresh_state(self, timeout_ms: int | None = None) -> State:
        """
            Public state refresh used before explicit lifecycle operations.
        """

        return self._update_state(overwrite_timeout_ms=timeout_ms)
    
    def _request_transition(
        self, 
        transition_id: int
    ) -> bool:
        """
            Method for requesting a transition of the managed node.
        """
        
        request = ChangeState.Request()
        # Why the last requested transition failed, for status reporting.
        self.last_transition_failure = ""
        if getattr(self, "_destroyed", False) or getattr(self, "change_state_client", None) is None:
            self.last_transition_failure = "the lifecycle client is not available"
            return False

        request.transition.id = transition_id
        label = TRANSITION_LABELS.get(transition_id, f"transition {transition_id}")
        # The supervisor logs the outcome with ``last_transition_failure`` (one
        # decision, one line); the details here are DEBUG.
        
        # Cleanup may destroy a large set of application services at once. DDS
        # graph discovery can briefly withdraw the lifecycle endpoints during
        # that churn even though the node is still alive. Give the endpoint a
        # bounded chance to reappear instead of recording a false shutdown
        # failure after an otherwise successful cleanup transition.
        service_timeout_sec = min(2.0, self._request_state_timeout_ms / 1000)
        try:
            service_ready = self.change_state_client.wait_for_service(service_timeout_sec)
        except (InvalidHandle, RuntimeError) as exc:
            self.parent_node.get_logger().debug(
                f'{label} {self.long_node_name}: checking the change_state service failed: {type(exc).__name__}: {exc}'
            )
            self.last_transition_failure = f"the change_state service failed: {type(exc).__name__}: {exc}"
            return False

        if not service_ready:
            self.parent_node.get_logger().debug(
                f'{label} {self.long_node_name}: the change_state service is not responding'
            )
            self.last_transition_failure = "the node's change_state service is not responding (is the process running?)"
            return False
        
        event = Event()
        
        def future_callback(future):
            nonlocal event
            event.set()

        self._is_transitioning = True

        try:
            future = self.change_state_client.call_async(request)
        except (InvalidHandle, RuntimeError) as exc:
            self.parent_node.get_logger().debug(
                f'{label} {self.long_node_name}: the change_state request failed: {type(exc).__name__}: {exc}'
            )
            self.last_transition_failure = f"the transition request failed: {type(exc).__name__}: {exc}"
            self._is_transitioning = False
            return False
        
        future.add_done_callback(future_callback)

        start = monotonic()
        finished = False

        while rclpy.ok():
            finished = event.wait(0.1)
            
            if finished:
                break

            if (monotonic() - start) * 1000 > self._request_state_timeout_ms:
                break

        result = future.result() if finished else None

        # with self.monitor_node_lock:
        #     # future = self.change_state_client.call(request)
        #     future = self.change_state_client.call_async(request)
        
        #     rclpy.spin_until_future_complete(
        #         self.monitor_node, 
        #         future,
        #         timeout_sec=self._request_state_timeout_ms / 1000.,
        #     )

        #     result = future.result()

        #     if result is None:
        #         self.change_state_client.remove_pending_request(future)
        #         return False
        
        if not finished or result is None:
            change_state_client = getattr(self, "change_state_client", None)
            if change_state_client is not None:
                change_state_client.remove_pending_request(future)
            self._is_transitioning = False
            self.last_transition_failure = (
                f"no answer within {self._request_state_timeout_ms / 1000:.0f} s (the node may still be transitioning)"
            )
            return False
        
        self._is_transitioning = False

        if not result.success:
            self.parent_node.get_logger().debug(
                f'{label} {self.long_node_name}: the node returned FAILURE or ERROR'
            )
            self.last_transition_failure = "the node returned FAILURE or ERROR (its log has the cause)"
        
        return result.success

    def transition_event_callback(self, msg: TransitionEvent):
        """
            Callback for the transition event subscriber: the node changed
            state, whoever asked for it.
        """

        if getattr(self, "_destroyed", False):
            return
        self._observe(msg.goal_state, "event")
        
    def monitor_callback(self):
        """
            Callback for the monitor timer.
        """
        if self._destroyed:
            return

        self._update_state()
        
    @property
    def state(self) -> State:
        """
            Property for the state of the managed node.
        """
        
        return self._state

    @property
    def is_configured(self) -> bool:
        """
            Property for the configuration status of the managed node.
        """
        
        return self._state.id == State.PRIMARY_STATE_INACTIVE or self._state.id == State.PRIMARY_STATE_ACTIVE
    
    @property
    def is_active(self) -> bool:
        """
            Property for the activation status of the managed node.
        """
        
        return self._state.id == State.PRIMARY_STATE_ACTIVE

    def _verify_state_after_transition(self, state_id: int) -> bool:
        state = self.refresh_state(timeout_ms=self._request_state_timeout_ms)
        if state.id != state_id:
            self.last_transition_failure = (
                f"the node reported success but is {getattr(state, 'label', '') or state.id} afterwards"
            )
        return state.id == state_id

    def _wait_for_state(
        self, 
        state_id: int,
        initial_state_id: int,
        ignore_state_ids: list = [],
        timeout_ms: int = -1
    ) -> bool:
        """
            Method for waiting for the managed node to reach a certain state.
        """

        # self.start_time = self.parent_node.get_clock().now()

        # sleep_rate = self.parent_node.create_rate(10)
        
        # while timeout_ms < 0 or (self.parent_node.get_clock().now() - self.start_time).nanoseconds / 1e6 < timeout_ms:
        deadline = monotonic() + (timeout_ms / 1000.0) if timeout_ms > 0 else None

        while rclpy.ok():
            self._update_state(overwrite_timeout_ms=timeout_ms if timeout_ms > 0 else None)
            
            if self._state.id == state_id:
                return True

            if self._state.id != initial_state_id and self._state.id not in ignore_state_ids:
                return False
            
            if deadline is not None and monotonic() >= deadline:
                break

            sleep(0.1)
            
        return False

    def request_configure(self) -> bool:
        """
            Method for requesting the managed node to configure.
        """

        if not self._state.id == State.PRIMARY_STATE_UNCONFIGURED:
            self.last_transition_failure = (
                f"the node is {getattr(self._state, 'label', '') or self._state.id}, not Unconfigured"
            )
            return False
        
        if not self._request_transition(Transition.TRANSITION_CONFIGURE):
            return False

        if not self.monitor_state:
            return self._verify_state_after_transition(State.PRIMARY_STATE_INACTIVE)
        
        return self._wait_for_state(
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_UNCONFIGURED,
            ignore_state_ids=[State.TRANSITION_STATE_CONFIGURING]
        )

    def request_activate(self) -> bool:
        """
            Method for requesting the managed node to activate.
        """

        if not self._state.id == State.PRIMARY_STATE_INACTIVE:
            self.last_transition_failure = (
                f"the node is {getattr(self._state, 'label', '') or self._state.id}, not Inactive"
            )
            return False
        
        if not self._request_transition(Transition.TRANSITION_ACTIVATE):
            return False
        
        if not self.monitor_state:
            return self._verify_state_after_transition(State.PRIMARY_STATE_ACTIVE)
        
        return self._wait_for_state(
            State.PRIMARY_STATE_ACTIVE,
            State.PRIMARY_STATE_INACTIVE,
            ignore_state_ids=[State.TRANSITION_STATE_ACTIVATING]
        )
    
    def request_deactivate(self) -> bool:
        """
            Method for requesting the managed node to deactivate.
        """

        if not self._state.id == State.PRIMARY_STATE_ACTIVE:
            return False
        
        if not self._request_transition(Transition.TRANSITION_DEACTIVATE):
            return False
        
        if not self.monitor_state:
            return self._verify_state_after_transition(State.PRIMARY_STATE_INACTIVE)
        
        return self._wait_for_state(
            State.PRIMARY_STATE_INACTIVE,
            State.PRIMARY_STATE_ACTIVE,
            ignore_state_ids=[State.TRANSITION_STATE_DEACTIVATING]
        )
    
    def request_cleanup(self) -> bool:
        """
            Method for requesting the managed node to cleanup.
        """

        if not self._state.id == State.PRIMARY_STATE_INACTIVE:
            return False
        
        if not self._request_transition(Transition.TRANSITION_CLEANUP):
            return False

        if not self.monitor_state:
            return self._verify_state_after_transition(State.PRIMARY_STATE_UNCONFIGURED)
        
        return self._wait_for_state(
            State.PRIMARY_STATE_UNCONFIGURED,
            State.PRIMARY_STATE_INACTIVE,
            ignore_state_ids=[State.TRANSITION_STATE_CLEANINGUP]
        )
    
    def request_shutdown(self) -> bool:
        """
            Method for requesting the managed node to shutdown.
        """

        initial_state_id = None

        if self._state.id == State.PRIMARY_STATE_UNCONFIGURED:
            transition = Transition.TRANSITION_UNCONFIGURED_SHUTDOWN
            initial_state_id = State.PRIMARY_STATE_UNCONFIGURED
            
        elif self._state.id == State.PRIMARY_STATE_INACTIVE:
            transition = Transition.TRANSITION_INACTIVE_SHUTDOWN
            initial_state_id = State.PRIMARY_STATE_INACTIVE
            
        elif self._state.id == State.PRIMARY_STATE_ACTIVE:
            transition = Transition.TRANSITION_ACTIVE_SHUTDOWN
            initial_state_id = State.PRIMARY_STATE_ACTIVE
            
        else:
            return False
        
        if not self._request_transition(transition):
            return False

        if not self.monitor_state:
            return self._verify_state_after_transition(State.PRIMARY_STATE_FINALIZED)
        
        return self._wait_for_state(
            State.PRIMARY_STATE_FINALIZED,
            initial_state_id
        )

    def destroy(self) -> None:
        self._destroyed = True

        if not rclpy.ok():
            return

        if getattr(self, "get_state_client", None) is not None:
            self.parent_node.destroy_client(self.get_state_client)
            self.get_state_client = None

        if getattr(self, "change_state_client", None) is not None:
            self.parent_node.destroy_client(self.change_state_client)
            self.change_state_client = None

        if getattr(self, "transition_event_subscriber", None) is not None:
            self.parent_node.destroy_subscription(self.transition_event_subscriber)
            self.transition_event_subscriber = None
