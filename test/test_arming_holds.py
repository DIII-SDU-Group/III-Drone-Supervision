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
