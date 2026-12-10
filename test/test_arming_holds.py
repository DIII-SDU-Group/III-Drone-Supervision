"""The system daemon's holds at III's arming authority (arming_holds)."""

import os
import threading
import time

import pytest

from iii_drone_supervision.arming_holds import (
    OP_HOLD,
    OP_RELEASE,
    ArmingHolds,
    AuthorityStatus,
    HeldEntry,
    HoldBook,
)


class Clock:
    def __init__(self):
        self.now = 50.0

    def __call__(self):
        return self.now


def test_a_hold_is_sent_at_once_and_refreshed_until_released():
    clock = Clock()
    book = HoldBook(refresh_s=3.0, clock=clock)
    book.hold("px4_log_download", "PX4 log download running")
    assert book.due() == [(OP_HOLD, "system_daemon/px4_log_download", "PX4 log download running", 10.0)]
    assert book.due() == []
    clock.now += 2.9
    assert book.due() == []
    clock.now += 0.1
    assert [request[0] for request in book.due()] == [OP_HOLD]
    # A changed reason goes out at once.
    book.hold("px4_log_download", "PX4 log download running (2 of 3)")
    assert book.due()[0][2] == "PX4 log download running (2 of 3)"
    assert book.release("px4_log_download") is True
    assert book.due() == [(OP_RELEASE, "system_daemon/px4_log_download", "", 0.0)]
    assert book.due() == []
    assert book.release("px4_log_download") is False


def test_several_holds_of_the_daemon_are_independent():
    clock = Clock()
    book = HoldBook(clock=clock)
    book.hold("lifecycle", "III system start running")
    book.hold("px4_reboot", "flight controller reboot running")
    assert {request[1] for request in book.due()} == {"system_daemon/lifecycle", "system_daemon/px4_reboot"}
    book.release("lifecycle")
    assert book.wanted() == {"system_daemon/px4_reboot": "flight controller reboot running"}
    assert book.due() == [(OP_RELEASE, "system_daemon/lifecycle", "", 0.0)]


def test_unsent_requests_and_holds_the_authority_lost_go_out_again():
    clock = Clock()
    book = HoldBook(clock=clock)
    book.hold("lifecycle", "III system boot running")
    requests = book.due()
    book.unsent(requests)  # no authority yet
    assert book.due() == requests
    # The authority restarted and lists no hold of ours: sent again at once.
    clock.now += 2.0
    book.note_status(AuthorityStatus(received_at=clock.now, px4_registered=True))
    assert [request[0] for request in book.due()] == [OP_HOLD]
    # Listed: nothing to send before the refresh.
    clock.now += 2.0
    listed = HeldEntry("system_daemon/lifecycle", "III system boot running", 4.0, 10.0, 8.0, True)
    book.note_status(AuthorityStatus(received_at=clock.now, px4_registered=True, holds=(listed,)))
    assert book.due() == []
    # A release sent while the authority is gone is kept until it is there.
    book.release("lifecycle")
    releases = book.due()
    book.unsent(releases)
    assert book.due() == releases


def test_overlapping_operation_holds_have_their_own_owners():
    """Two overlapping operations never release each other's hold."""
    clock = Clock()
    book = HoldBook(clock=clock)
    first = book.acquire("lifecycle", "III system start running", timeout_s=60.0)
    second = book.acquire("lifecycle", "III system service restart running", timeout_s=60.0)
    assert first == "system_daemon/lifecycle/1" and second == "system_daemon/lifecycle/2"
    assert {request[1] for request in book.due()} == {first, second}
    assert book.release_owner(first) is True
    assert book.wanted() == {second: "III system service restart running"}
    assert book.due() == [(OP_RELEASE, first, "", 0.0)]
    assert book.release_owner(first) is False
    # A condition hold of the same name is independent of both.
    book.hold("lifecycle", "condition")
    assert set(book.wanted()) == {second, "system_daemon/lifecycle"}


def test_an_operation_hold_ends_at_its_timeout():
    """D7: a hung operation does not hold arming forever."""
    clock = Clock()
    book = HoldBook(refresh_s=3.0, clock=clock)
    owner = book.acquire("lifecycle", "III system stop running", timeout_s=7.0)
    assert book.due()[0][:2] == (OP_HOLD, owner)
    clock.now += 6.9
    assert [request[0] for request in book.due()] == [OP_HOLD]  # refreshed meanwhile
    clock.now += 0.1
    assert book.due() == [(OP_RELEASE, owner, "", 0.0)]
    assert book.take_expired() == [(owner, "III system stop running")]
    assert book.take_expired() == []
    assert book.wanted() == {}
    # Releasing it later is harmless.
    assert book.release_owner(owner) is False
    # A condition hold has no timeout.
    book.hold("px4_log_download", "PX4 log download running")
    clock.now += 3600.0
    assert [request[0] for request in book.due()] == [OP_HOLD]


def test_holds_that_cannot_reach_the_authority_are_reported_and_logged(caplog):
    """An unreachable authority is visible: status, a WARN, and an INFO when it is back."""
    caplog.set_level("INFO", logger="iii.arming_holds")

    class Client:
        ready = False

        def service_is_ready(self):
            return self.ready

        def call_async(self, request):
            class Done:
                def done(self):
                    return False
            return Done()

    clock = Clock()
    holds = ArmingHolds(clock=clock)
    holds._client = Client()
    holds._request_type = lambda: type("Request", (), {})()
    holds._thread = type("Alive", (), {"is_alive": lambda self: True})()
    assert holds.unreachable() == "III's arming authority has not reported since the system daemon started"
    holds.book.note_status(AuthorityStatus(received_at=clock.now, px4_registered=True))
    assert holds.unreachable() == "III's arming authority's hold service is not available"
    owner = holds.acquire("px4_parameter_baseline", "PX4 parameter baseline being written", 30.0)
    holds._send()
    holds._send()
    warnings = [r.getMessage() for r in caplog.records if r.levelname == "WARNING"]
    assert len(warnings) == 1
    assert "III's arming authority is unreachable" in warnings[0] and owner in warnings[0]
    assert "PX4 does not deny arming for them" in warnings[0]
    status = holds.status()
    assert status["reachable"] is False and "not available" in status["unreachable"]
    Client.ready = True
    caplog.clear()
    holds._send()
    assert [r.levelname for r in caplog.records if "reachable again" in r.getMessage()] == ["INFO"]
    assert holds.unreachable() is None
    clock.now += 10.0
    assert "has not reported for 10 s" in holds.unreachable()


def test_a_lifecycle_hold_waiting_for_the_authority_is_info(caplog):
    """A boot's own hold waits for the authority (a boot entity): expected, not a warning."""
    caplog.set_level("INFO", logger="iii.arming_holds")

    class Client:
        def service_is_ready(self):
            return False

    holds = ArmingHolds(clock=Clock())
    holds._client = Client()
    holds._request_type = lambda: type("Request", (), {})()
    owner = holds.acquire("lifecycle", "III system boot running", 30.0)
    holds._send()
    records = [r for r in caplog.records if owner in r.getMessage()]
    assert [r.levelname for r in records] == ["INFO"]


def test_an_expired_operation_hold_is_logged(caplog):
    caplog.set_level("INFO", logger="iii.arming_holds")
    class Client:
        def service_is_ready(self):
            return True

        def call_async(self, request):
            class Done:
                def done(self):
                    return False
            return Done()

    clock = Clock()
    holds = ArmingHolds(clock=clock)
    holds._client = Client()
    holds._request_type = lambda: type("Request", (), {})()
    owner = holds.acquire("lifecycle", "III system restart running", 5.0)
    holds._send()
    clock.now += 5.0
    holds._send()
    assert f"the hold {owner} (III system restart running) ended at its operation's timeout" in caplog.text


class FakeAuthority:
    """The arming authority's ROS side: the hold service and its status; PX4
    asks every ``ask_s`` and is told about every hold."""

    def __init__(self, rclpy, msg, srv, service, topic, ask_s=0.3):
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        self.msg = msg
        self.node = rclpy.create_node(f"fake_arming_authority_{os.getpid()}")
        self.lock = threading.Lock()
        self.holds = {}
        self.requests = []
        self.px4_requests = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.node.create_publisher(msg.ArmingAuthorityStatus, topic, qos)
        self.node.create_service(srv.SetArmingHold, service, self.serve)
        self.node.create_timer(ask_s, self.px4_asks)
        self.node.create_timer(0.1, self.publish)
        self.executor = SingleThreadedExecutor(context=self.node.context)
        self.executor.add_node(self.node)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        while not self.stop.is_set():
            self.executor.spin_once(timeout_sec=0.05)

    def serve(self, request, response):
        with self.lock:
            self.requests.append((request.op, request.owner, request.reason, request.ttl_s))
            if request.op == OP_HOLD:
                self.holds.setdefault(request.owner, [request.reason, False])[0] = request.reason
            else:
                self.holds.pop(request.owner, None)
        response.accepted = True
        response.ttl_s = request.ttl_s
        response.px4_registered = True
        return response

    def px4_asks(self):
        with self.lock:
            self.px4_requests += 1
            for hold in self.holds.values():
                hold[1] = True

    def publish(self):
        status = self.msg.ArmingAuthorityStatus()
        status.px4_registered = True
        status.px4_detail = "registered with PX4"
        with self.lock:
            status.px4_requests = self.px4_requests
            for owner, (reason, reported) in self.holds.items():
                status.holds.append(self.msg.ArmingHold(owner=owner, reason=reason, ttl_s=10.0, expires_in_s=10.0,
                                                        reported_to_px4=reported))
            status.arming_denied = any(hold[1] for hold in self.holds.values())
        self.pub.publish(status)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2.0)
        self.node.destroy_node()


def test_a_download_holds_arming_at_the_authority_over_ros_and_keeps_refreshing():
    rclpy = pytest.importorskip("rclpy")
    msg = pytest.importorskip("iii_drone_interfaces.msg")
    srv = pytest.importorskip("iii_drone_interfaces.srv")
    if not hasattr(msg, "ArmingAuthorityStatus"):
        pytest.skip("iii_drone_interfaces without the arming authority messages")
    from iii_drone_supervision.flight_data.arming_lock import DownloadArmingLock

    # Test names: a running system in the same ROS domain is not disturbed.
    prefix = f"/arming_holds_test_{os.getpid()}"
    service, topic = f"{prefix}/hold", f"{prefix}/status"
    holds = ArmingHolds(node_name=f"arming_holds_test_{os.getpid()}", refresh_s=0.3, poll_s=0.05,
                        hold_service=service, status_topic=topic)
    holds.start()
    if holds.status()["client_error"]:
        pytest.skip(holds.status()["client_error"])
    lock = DownloadArmingLock(lambda: holds, poll_s=0.05, ack_timeout_s=10.0)
    try:
        # No authority: the download is refused, nothing is held.
        assert "has not reported" in lock.ready()
        authority = FakeAuthority(rclpy, msg, srv, service, topic)
        try:
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline and lock.ready() is not None:
                time.sleep(0.05)
            assert lock.ready() is None
            # Confirmed only once the authority reports the hold told to PX4.
            assert lock.engage() is None
            with authority.lock:
                held = [r for r in authority.requests if r[1] == "system_daemon/px4_log_download"]
            assert held and held[0][:3] == (OP_HOLD, "system_daemon/px4_log_download", "PX4 log download running")
            assert lock.held() is None
            # Refreshed while the download runs.
            time.sleep(1.2)
            with authority.lock:
                refreshes = [r for r in authority.requests if r[0] == OP_HOLD]
            assert len(refreshes) >= 3
            assert holds.status()["authority"]["holds"][0]["owner"] == "system_daemon/px4_log_download"
            lock.release()
            with authority.lock:
                assert authority.requests[-1][:2] == (OP_RELEASE, "system_daemon/px4_log_download")
                assert authority.holds == {}
            assert lock.status()["detail"] == "released"
        finally:
            authority.close()
        # The authority stops: no download may start.
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline and lock.ready() is None:
            time.sleep(0.1)
        assert "has not reported for" in lock.ready()
    finally:
        holds.stop()
