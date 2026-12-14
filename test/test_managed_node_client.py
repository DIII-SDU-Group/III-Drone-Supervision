import threading
import time
from types import SimpleNamespace

from lifecycle_msgs.msg import State

from iii_drone_supervision.managed_node_client import ManagedNodeClient


class _FakeLogger:
    def info(self, *_args, **_kwargs):
        pass

    def warn(self, *_args, **_kwargs):
        pass

    def error(self, *_args, **_kwargs):
        pass


class _FakeClock:
    def now(self):
        return SimpleNamespace()


class _FakeNode:
    def get_clock(self):
        return _FakeClock()

    def get_logger(self):
        return _FakeLogger()


class _DelayedFuture:
    def __init__(self, response, delay_s):
        self._response = None
        self._callbacks = []
        self._resolved_event = threading.Event()

        def resolve():
            time.sleep(delay_s)
            self._response = response
            self._resolved_event.set()
            for callback in list(self._callbacks):
                callback(self)

        threading.Thread(target=resolve, daemon=True).start()

    def add_done_callback(self, callback):
        self._callbacks.append(callback)
        if self._resolved_event.is_set():
            callback(self)

    def result(self):
        return self._response


class _FakeGetStateClient:
    def __init__(self, response, delay_s):
        self._response = response
        self._delay_s = delay_s
        self.pending_removed = False

    def wait_for_service(self, _timeout):
        return True

    def call_async(self, _request):
        return _DelayedFuture(self._response, self._delay_s)

    def remove_pending_request(self, _future):
        self.pending_removed = True


class _FakeChangeStateClient:
    def __init__(self, *, minimum_service_wait_s: float):
        self.minimum_service_wait_s = minimum_service_wait_s
        self.observed_service_wait_s = None

    def wait_for_service(self, timeout_s):
        self.observed_service_wait_s = timeout_s
        return timeout_s >= self.minimum_service_wait_s

    def call_async(self, _request):
        return _DelayedFuture(SimpleNamespace(success=True), 0.0)

    def remove_pending_request(self, _future):
        pass


def _make_state(state_id: int, label: str) -> State:
    state = State()
    state.id = state_id
    state.label = label
    return state


def test_update_state_waits_for_response_within_timeout(monkeypatch):
    monkeypatch.setattr("iii_drone_supervision.managed_node_client.rclpy.ok", lambda: True)

    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client.parent_node = _FakeNode()
    client.monitor_state = True
    client._request_state_timeout_ms = 500
    client._is_transitioning = False
    client._state = _make_state(State.PRIMARY_STATE_UNKNOWN, "UNKNOWN")
    client.long_node_name = "/test_node"
    client.get_state_client = _FakeGetStateClient(
        SimpleNamespace(current_state=_make_state(State.PRIMARY_STATE_UNCONFIGURED, "unconfigured")),
        delay_s=0.2,
    )

    state = client._update_state()

    assert state.id == State.PRIMARY_STATE_UNCONFIGURED
    assert state.label == "unconfigured"
    assert not client.get_state_client.pending_removed


def test_wait_for_state_polls_until_target_state(monkeypatch):
    monkeypatch.setattr("iii_drone_supervision.managed_node_client.rclpy.ok", lambda: True)

    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client._state = _make_state(State.PRIMARY_STATE_UNCONFIGURED, "unconfigured")

    observed_states = iter(
        [
            _make_state(State.PRIMARY_STATE_UNCONFIGURED, "unconfigured"),
            _make_state(State.PRIMARY_STATE_INACTIVE, "inactive"),
        ]
    )

    def fake_update_state(overwrite_timeout_ms=None):
        del overwrite_timeout_ms
        client._state = next(observed_states)
        return client._state

    client._update_state = fake_update_state

    assert client._wait_for_state(
        State.PRIMARY_STATE_INACTIVE,
        State.PRIMARY_STATE_UNCONFIGURED,
        timeout_ms=500,
    )


def test_transition_tolerates_bounded_lifecycle_service_rediscovery(monkeypatch):
    monkeypatch.setattr("iii_drone_supervision.managed_node_client.rclpy.ok", lambda: True)

    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client.parent_node = _FakeNode()
    client._request_state_timeout_ms = 30000
    client._is_transitioning = False
    client._destroyed = False
    client.long_node_name = "/test_node"
    client.change_state_client = _FakeChangeStateClient(minimum_service_wait_s=1.0)

    assert client._request_transition(1)
    assert client.change_state_client.observed_service_wait_s == 2.0


class _UnavailableGetStateClient:
    def wait_for_service(self, _timeout):
        return False


def test_invalidated_state_is_not_restored_by_a_failed_refresh(monkeypatch):
    # Without state monitoring a failed refresh keeps the cached state. When the
    # node's process is replaced, the dead process's "active" must not be
    # reported for its unconfigured successor.
    monkeypatch.setattr("iii_drone_supervision.managed_node_client.rclpy.ok", lambda: True)

    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client.parent_node = _FakeNode()
    client.monitor_state = False
    client._request_state_timeout_ms = 500
    client._is_transitioning = False
    client._state = _make_state(State.PRIMARY_STATE_ACTIVE, "active")
    client.long_node_name = "/test_node"
    client.get_state_client = _UnavailableGetStateClient()

    assert client.refresh_state(timeout_ms=200).id == State.PRIMARY_STATE_ACTIVE

    client.invalidate_state()

    assert client.refresh_state(timeout_ms=200).id == State.PRIMARY_STATE_UNKNOWN
    assert not client.is_active
    assert not client.is_configured


class _AsyncFuture:
    """A get_state future the test resolves by hand."""

    def __init__(self):
        self._result = None
        self._done = False
        self._callbacks = []

    def done(self):
        return self._done

    def result(self):
        return self._result

    def add_done_callback(self, callback):
        self._callbacks.append(callback)

    def resolve(self, response):
        self._result = response
        self._done = True
        for callback in list(self._callbacks):
            callback(self)


class _AsyncGetStateClient:
    def __init__(self):
        self.futures = []
        self.removed = []
        self.ready = True

    def service_is_ready(self):
        return self.ready

    def call_async(self, _request):
        future = _AsyncFuture()
        self.futures.append(future)
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)


def _tracking_client(state_id: int, label: str):
    client = ManagedNodeClient.__new__(ManagedNodeClient)
    client.parent_node = _FakeNode()
    client.monitor_state = False
    client.long_node_name = "/managed_nodes/cable_camera_manager"
    client._destroyed = False
    client._state = _make_state(state_id, label)
    client._observed_source = "query"
    client._observed_at = time.monotonic() - 1.0
    client._async_request = None
    client.get_state_client = _AsyncGetStateClient()
    client.changes = []
    client.state_listener = lambda previous, new, source: client.changes.append((previous.label, new.label, source))
    return client


def _answer(state_id: int, label: str):
    return SimpleNamespace(current_state=_make_state(state_id, label))


def test_a_transition_the_node_made_on_its_own_updates_the_cached_state_at_once():
    # The 2026-12-08 field case: the camera wrapper's process monitor
    # deactivated it; supervision had verified ACTIVE and kept saying so.
    client = _tracking_client(State.PRIMARY_STATE_ACTIVE, "active")

    client.transition_event_callback(
        SimpleNamespace(goal_state=_make_state(State.TRANSITION_STATE_DEACTIVATING, "deactivating"))
    )
    client.transition_event_callback(SimpleNamespace(goal_state=_make_state(State.PRIMARY_STATE_INACTIVE, "inactive")))

    state, source, age = client.state_observation()
    assert (state.label, source) == ("inactive", "event")
    assert age is not None and age < 1.0
    assert not client.is_active
    assert client.changes == [("active", "deactivating", "event"), ("deactivating", "inactive", "event")]


def test_a_missed_deactivation_is_caught_by_the_next_non_blocking_query():
    client = _tracking_client(State.PRIMARY_STATE_ACTIVE, "active")

    assert client.request_state_async() is True
    client.get_state_client.futures[0].resolve(_answer(State.PRIMARY_STATE_INACTIVE, "inactive"))

    state, source, _age = client.state_observation()
    assert (state.label, source) == ("inactive", "query")
    assert client.changes == [("active", "inactive", "query")]
    assert client._async_request is None


def test_a_missed_activation_is_caught_by_the_next_non_blocking_query():
    # A node that activated (or was restarted) while nobody listened.
    client = _tracking_client(State.PRIMARY_STATE_INACTIVE, "inactive")

    assert client.request_state_async() is True
    client.get_state_client.futures[0].resolve(_answer(State.PRIMARY_STATE_ACTIVE, "active"))

    assert client.is_active
    assert client.state_observation()[1] == "query"
    assert client.changes == [("inactive", "active", "query")]


def test_an_answer_older_than_a_later_event_is_discarded():
    client = _tracking_client(State.PRIMARY_STATE_ACTIVE, "active")
    assert client.request_state_async() is True
    # The node deactivated after answering; the event overtook the answer.
    time.sleep(0.01)
    client.transition_event_callback(SimpleNamespace(goal_state=_make_state(State.PRIMARY_STATE_INACTIVE, "inactive")))
    client.get_state_client.futures[0].resolve(_answer(State.PRIMARY_STATE_ACTIVE, "active"))

    assert client.state.label == "inactive"
    assert client.state_observation()[1] == "event"


def test_an_unanswered_query_is_not_repeated_before_its_timeout_and_keeps_the_cached_state():
    client = _tracking_client(State.PRIMARY_STATE_ACTIVE, "active")

    assert client.request_state_async(answer_timeout_s=0.2) is True
    # One request in flight: later sweeps send nothing until it times out.
    assert client.request_state_async(answer_timeout_s=0.2) is False
    assert len(client.get_state_client.futures) == 1

    time.sleep(0.25)
    assert client.request_state_async(answer_timeout_s=0.2) is True
    assert client.get_state_client.removed == [client.get_state_client.futures[0]]
    assert len(client.get_state_client.futures) == 2
    # A missing answer invents no state (a dead process is reported by its exit).
    assert client.state.label == "active"
    assert client.changes == []


def test_no_query_is_sent_to_a_node_without_a_lifecycle_service():
    client = _tracking_client(State.PRIMARY_STATE_ACTIVE, "active")
    client.get_state_client.ready = False

    assert client.request_state_async() is False
    assert client.get_state_client.futures == []


def test_a_restart_after_a_process_exit_reports_the_new_state():
    client = _tracking_client(State.PRIMARY_STATE_ACTIVE, "active")
    client.invalidate_state()
    assert client.state_observation()[0].id == State.PRIMARY_STATE_UNKNOWN

    for goal in (
        _make_state(State.PRIMARY_STATE_INACTIVE, "inactive"),
        _make_state(State.PRIMARY_STATE_ACTIVE, "active"),
    ):
        client.transition_event_callback(SimpleNamespace(goal_state=goal))

    assert client.is_active
