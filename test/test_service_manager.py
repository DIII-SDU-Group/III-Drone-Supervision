import time
from types import SimpleNamespace

from iii_drone_supervision import service_manager
from iii_drone_supervision.service_manager import (
    Px4MessageFormatReadinessMonitor,
    ServiceProcess,
    TopicReadinessMonitor,
)
from iii_drone_supervision.system_spec import Px4MessageFormatReadinessSpec, SystemServiceSpec, TopicReadinessSpec


class _FakeNode:
    def __init__(self):
        self.publishers = []

    def create_subscription(self, *args, **kwargs):
        return object()

    def create_publisher(self, *args, **kwargs):
        self.publishers.append((args, kwargs))
        return _FakePublisher()

    def destroy_subscription(self, subscription):
        return None

    def destroy_publisher(self, publisher):
        return None


class _FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def test_service_process_writes_prepared_log_before_start(tmp_path):
    spec = SystemServiceSpec(
        service_id="demo_service",
        command_factory=lambda profile: "python3 -c \"print('ready')\"",
        readiness_topics=(),
        restart_on_exit=False,
    )
    service = ServiceProcess(spec, "sim", None, tmp_path)

    try:
        snapshot = service.snapshot()
        assert snapshot.alive is False
        assert snapshot.ready is False
        assert snapshot.ready_reason == "service process is not running"
        assert snapshot.current_log_path == str(tmp_path / "output.log")

        log_text = (tmp_path / "output.log").read_text(encoding="utf-8")
        assert "SERVICE PREPARED" in log_text
        assert "loaded by the daemon and not running yet" in log_text
        assert "iii system service start demo_service" in log_text
    finally:
        service.destroy()


def test_service_process_tracks_state_and_writes_current_run_log(tmp_path):
    spec = SystemServiceSpec(
        service_id="demo_service",
        command_factory=lambda profile: "python3 -c \"import time; print('service output', flush=True); time.sleep(1)\"",
        readiness_topics=(),
        restart_on_exit=False,
        stop_timeout_sec=1.0,
    )
    service = ServiceProcess(spec, "sim", None, tmp_path)

    try:
        result = service.start()
        assert result["success"] is True

        deadline = time.time() + 2.0
        snapshot = service.snapshot()
        while time.time() < deadline and not snapshot.alive:
            time.sleep(0.05)
            snapshot = service.snapshot()

        assert snapshot.alive is True
        assert snapshot.ready is True
        assert snapshot.ready_reason == "no readiness checks configured"

        deadline = time.time() + 2.0
        while time.time() < deadline:
            if "service output" in (tmp_path / "output.log").read_text(encoding="utf-8"):
                break
            time.sleep(0.05)

        service.stop()
        log_text = (tmp_path / "output.log").read_text(encoding="utf-8")
        assert "SERVICE START" in log_text
        assert "service output" in log_text
        assert "SERVICE END" in log_text
    finally:
        service.destroy()


def test_service_start_reports_an_unresolvable_command_without_raising(tmp_path):
    # A restart after an exit runs on the watcher thread; a raising command
    # factory (the pose relay resolves its parameter file) must not kill it.
    def unresolvable(_profile):
        raise RuntimeError("configuration is blocked")

    spec = SystemServiceSpec(
        service_id="demo_service",
        command_factory=unresolvable,
        readiness_topics=(),
        restart_on_exit=False,
    )
    service = ServiceProcess(spec, "opti_track", None, tmp_path)

    try:
        assert service.start() == {"success": False, "error": "configuration is blocked"}
        snapshot = service.snapshot()
        assert snapshot.alive is False
        assert snapshot.start_count == 0
        assert (
            "failed to resolve the command of service demo_service: configuration is blocked"
            in (tmp_path / "output.log").read_text(encoding="utf-8")
        )
    finally:
        service.destroy()


def test_topic_readiness_requires_stable_fresh_messages(monkeypatch):
    now = 100.0
    monkeypatch.setattr(service_manager.time, "monotonic", lambda: now)

    monitor = TopicReadinessMonitor(
        _FakeNode(),
        "demo_service",
        (
            TopicReadinessSpec(
                topic="/ready",
                message_type="std_msgs/msg/Header",
                timeout_sec=1.0,
                stable_for_sec=0.5,
            ),
        ),
    )

    try:
        monitor._mark_seen("/ready", object())
        ready, reason = monitor.readiness()
        assert ready is False
        assert "fresh for 0.0/0.5s" in reason

        now = 100.6
        ready, reason = monitor.readiness()
        assert ready is True
        assert reason == "ready"

        now = 102.0
        ready, reason = monitor.readiness()
        assert ready is False
        assert "/ready stale for" in reason

        monitor._mark_seen("/ready", object())
        ready, reason = monitor.readiness()
        assert ready is False
        assert "fresh for 0.0/0.5s" in reason
    finally:
        monitor.destroy()


def test_pose_relay_readiness_follows_its_fresh_pose_heartbeat(monkeypatch):
    # The relay publishes the 2 Hz heartbeat only while it forwards fresh
    # poses. Header has no `timestamp`, so readiness is arrival-based.
    from std_msgs.msg import Header

    from iii_drone_supervision.system_spec import get_system_profile

    now = 100.0
    monkeypatch.setattr(service_manager.time, "monotonic", lambda: now)
    relay = get_system_profile("opti_track").service_map()["opti_track_pose_relay"]
    monitor = TopicReadinessMonitor(_FakeNode(), relay.service_id, relay.readiness_topics)
    topic = "/opti_track/pose_relay/fresh"

    try:
        assert monitor.readiness() == (False, f"waiting for topic(s): {topic}")

        monitor._mark_seen(topic, Header())
        assert monitor.readiness()[0] is False
        for _ in range(4):
            now += 0.5
            monitor._mark_seen(topic, Header())
        assert monitor.readiness() == (True, "ready")

        # Stale motion capture, no calibration or an unset rigid body stops the heartbeat.
        now += 2.5
        ready, reason = monitor.readiness()
        assert ready is False
        assert reason == f"{topic} stale for 2.5s"
    finally:
        monitor.destroy()


def test_the_pose_relays_health_is_its_status_detail_and_names_why_it_is_not_ready(monkeypatch):
    from diagnostic_msgs.msg import DiagnosticStatus

    from iii_drone_supervision.system_spec import get_system_profile

    now = 100.0
    monkeypatch.setattr(service_manager.time, "monotonic", lambda: now)
    relay = get_system_profile("opti_track").service_map()["opti_track_pose_relay"]
    assert relay.status_topic.topic == "/opti_track/pose_relay/health"
    monitor = service_manager.ServiceReadinessMonitor(_FakeNode(), relay)
    service = ServiceProcess.__new__(ServiceProcess)
    service.spec = relay
    service._monitor = monitor
    service._lock = service_manager.Lock()
    service._process = SimpleNamespace(poll=lambda: None, pid=4242)
    for name, value in (("_start_count", 1), ("_exit_count", 0), ("_generation", 1), ("_command", "relay"),
                        ("_log_path", None), ("_last_returncode", None), ("_started_at", now),
                        ("_stop_requested", False), ("_next_restart_in", None), ("_restarting_reason", None),
                        ("_consecutive_restarts", 0), ("_gave_up", False), ("_escalated", False),
                        ("_last_failure", None)):
        setattr(service, name, value)
    try:
        assert service.snapshot().status_detail is None
        health = DiagnosticStatus()
        health.message = "not calibrated: no calibration file at /cal/calibration.yaml; pose stream: ok"
        monitor._status_monitor._mark(health)
        snapshot = service.snapshot()
        assert snapshot.status_detail == health.message
        assert snapshot.ready is False
        assert snapshot.ready_reason == (
            "waiting for topic(s): /opti_track/pose_relay/fresh; opti_track_pose_relay: " + health.message
        )

        # A stale status is no detail.
        now += 3.5
        assert service.snapshot().status_detail is None
        assert service.snapshot().ready_reason == "waiting for topic(s): /opti_track/pose_relay/fresh"
    finally:
        monitor.destroy()


def test_topic_readiness_reset_forgets_previous_generation(monkeypatch):
    now = 100.0
    monkeypatch.setattr(service_manager.time, "monotonic", lambda: now)

    monitor = TopicReadinessMonitor(
        _FakeNode(),
        "demo_service",
        (
            TopicReadinessSpec(
                topic="/ready",
                message_type="std_msgs/msg/Header",
                timeout_sec=1.0,
                stable_for_sec=0.0,
            ),
        ),
    )

    try:
        monitor._mark_seen("/ready", object())
        ready, reason = monitor.readiness()
        assert ready is True
        assert reason == "ready"

        monitor.reset()
        ready, reason = monitor.readiness()
        assert ready is False
        assert "waiting for topic(s): /ready" in reason
    finally:
        monitor.destroy()


def test_topic_readiness_snapshot_never_runs_synchronous_probe(monkeypatch):
    monitor = TopicReadinessMonitor(
        _FakeNode(),
        "demo_service",
        (
            TopicReadinessSpec(
                topic="/ready",
                message_type="std_msgs/msg/Header",
                timeout_sec=1.0,
                stable_for_sec=0.0,
            ),
        ),
    )
    monkeypatch.setattr(
        monitor,
        "_probe_topic_once",
        lambda _topic: (_ for _ in ()).throw(AssertionError("blocking probe called")),
    )

    try:
        ready, reason = monitor.readiness()
        assert ready is False
        assert reason == "waiting for topic(s): /ready"
    finally:
        monitor.destroy()


def test_px4_message_format_probe_uses_best_effort_publisher_qos():
    node = _FakeNode()
    monitor = Px4MessageFormatReadinessMonitor(
        node,
        (
            Px4MessageFormatReadinessSpec(
                topic_name="/fmu/in/register_ext_component_request",
                timeout_sec=1.0,
            ),
        ),
    )

    try:
        assert node.publishers
        _, _, publisher_qos = node.publishers[0][0]
        assert publisher_qos.reliability == service_manager.qos.QoSReliabilityPolicy.BEST_EFFORT
    finally:
        monitor.destroy()


def test_px4_message_format_probe_uses_dedicated_executor(monkeypatch):
    topic_name = "/fmu/in/register_ext_component_request"
    parent_node = _FakeNode()
    monitor = Px4MessageFormatReadinessMonitor(
        parent_node,
        (Px4MessageFormatReadinessSpec(topic_name=topic_name, timeout_sec=1.0),),
    )

    class FakeProbeNode(_FakeNode):
        context = object()

        def __init__(self):
            super().__init__()
            self.callback = None

        def create_subscription(self, _message_type, _topic, callback, _qos_profile):
            self.callback = callback
            return object()

        def destroy_node(self):
            return None

    probe_node = FakeProbeNode()

    class FakeExecutor:
        def __init__(self):
            self.node = None
            self.removed = False
            self.shutdown_called = False

        def add_node(self, node):
            self.node = node

        def spin_once(self, timeout_sec):
            assert timeout_sec == 0.1
            probe_node.callback(
                SimpleNamespace(
                    success=True,
                    topic_name=monitor._encode_topic_name(topic_name),
                )
            )

        def remove_node(self, node):
            assert node is self.node
            self.removed = True

        def shutdown(self):
            self.shutdown_called = True

    executor = FakeExecutor()

    def fail_global_spin(*_args, **_kwargs):
        raise AssertionError("global executor used")

    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    monkeypatch.setattr(service_manager.rclpy, "create_node", lambda _name: probe_node)
    monkeypatch.setattr(service_manager.rclpy, "spin_once", fail_global_spin)
    monkeypatch.setattr(
        service_manager.rclpy.executors,
        "SingleThreadedExecutor",
        lambda *, context: executor if context is probe_node.context else None,
    )

    try:
        monitor._probe_topic_once(topic_name)
        assert monitor._last_success[topic_name] > 0
        assert executor.removed is True
        assert executor.shutdown_called is True
    finally:
        monitor.destroy()


def test_px4_message_format_probe_success_is_latched(monkeypatch):
    now = 100.0
    monkeypatch.setattr(service_manager.time, "monotonic", lambda: now)
    node = _FakeNode()
    monitor = Px4MessageFormatReadinessMonitor(
        node,
        (
            Px4MessageFormatReadinessSpec(
                topic_name="/fmu/in/register_ext_component_request",
                timeout_sec=1.0,
            ),
        ),
    )

    try:
        monitor._last_success["/fmu/in/register_ext_component_request"] = now
        ready, reason = monitor.readiness()
        assert ready is True
        assert reason == "ready"

        now = 200.0
        ready, reason = monitor.readiness()
        assert ready is True
        assert reason == "ready"
    finally:
        monitor.destroy()


def test_px4_message_format_reset_forgets_previous_generation(monkeypatch):
    now = 100.0
    monkeypatch.setattr(service_manager.time, "monotonic", lambda: now)
    node = _FakeNode()
    monitor = Px4MessageFormatReadinessMonitor(
        node,
        (
            Px4MessageFormatReadinessSpec(
                topic_name="/fmu/in/register_ext_component_request",
                timeout_sec=1.0,
            ),
        ),
    )

    try:
        monitor._last_success["/fmu/in/register_ext_component_request"] = now
        ready, reason = monitor.readiness()
        assert ready is True
        assert reason == "ready"

        monitor.reset()
        ready, reason = monitor.readiness()
        assert ready is False
        assert "waiting for PX4 message-format response" in reason
    finally:
        monitor.destroy()


def test_px4_readiness_snapshot_never_runs_synchronous_probe(monkeypatch):
    topic_name = "/fmu/in/register_ext_component_request"
    monitor = Px4MessageFormatReadinessMonitor(
        _FakeNode(),
        (Px4MessageFormatReadinessSpec(topic_name=topic_name, timeout_sec=1.0),),
    )
    monkeypatch.setattr(
        monitor,
        "_probe_topic_once",
        lambda _topic: (_ for _ in ()).throw(AssertionError("blocking probe called")),
    )

    try:
        ready, reason = monitor.readiness()
        assert ready is False
        assert topic_name in reason
    finally:
        monitor.destroy()


def test_automatic_restarts_back_off_and_the_backoff_is_bounded(tmp_path):
    spec = SystemServiceSpec(
        service_id="arming_authority",
        command_factory=lambda profile: "true",
        restart_delay_sec=2.0,
        restart_backoff_max_sec=30.0,
        scope="boot",
    )
    service = ServiceProcess(spec, "real", None, tmp_path)
    delays = []
    for quick_exits in range(1, 8):
        service._quick_exits = quick_exits
        delays.append(service.restart_delay())
    assert delays == [2.0, 4.0, 8.0, 16.0, 30.0, 30.0, 30.0]


def test_an_exit_and_an_automatic_restart_are_timeline_events(tmp_path, monkeypatch):
    events = []
    spec = SystemServiceSpec(
        service_id="arming_authority",
        command_factory=lambda profile: "exit 3",
        restart_delay_sec=0.05,
        restart_backoff_max_sec=0.1,
        scope="boot",
    )
    # rclpy is not initialized here: pretend it is, so the watcher restarts.
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "real", None, tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    try:
        assert service.start()["success"] is True
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and service.restart_state()["restarts"] < 2:
            time.sleep(0.02)
        state = service.restart_state()
        assert state["restarts"] >= 2 and state["quick_exits"] >= 2
        assert any(
            name == "node_stopped" and fields["node"] == "arming_authority"
            and fields["reason"] == "process exited (return code 3)" and "restart_in_s" in fields
            for name, fields in events
        )
        assert any(name == "node_started" and "restarted automatically" in fields["reason"] for name, fields in events)
        log = (tmp_path / "output.log").read_text()
        assert "exited unexpectedly (return code 3); restarting in" in log
    finally:
        service.stop()
    count = service.restart_state()["restarts"]
    time.sleep(0.3)
    assert service.restart_state()["restarts"] == count  # a stop is final


def test_a_stack_service_gives_up_after_its_restarts_in_a_row(tmp_path, monkeypatch):
    events = []
    spec = SystemServiceSpec(
        service_id="relay",
        command_factory=lambda profile: "exit 4",
        restart_delay_sec=0.02,
        restart_backoff_max_sec=0.05,
        restart_max_attempts=3,
    )
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "real", None, tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    try:
        assert service.start()["success"] is True
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not service.restart_state()["gave_up"]:
            time.sleep(0.02)
        state = service.restart_state()
        assert state["gave_up"] is True
        assert state["restarts"] == 3 and state["consecutive_restarts"] == 3
        time.sleep(0.2)
        assert service.restart_state()["restarts"] == 3  # no more restarts
        snapshot = service.snapshot()
        assert snapshot.state == "exited"
        assert "gave up after 3 automatic restarts in a row" in snapshot.state_detail
        assert "iii system service start relay" in snapshot.state_detail
        failed = [fields for name, fields in events if name == "recovery_failed"]
        assert len(failed) == 1 and failed[0]["gave_up"] is True
        assert failed[0]["reason"] == "exited with return code 4"
        # The operator's start begins again from zero.
        service.reset_restarts()
        assert service.restart_state()["gave_up"] is False
    finally:
        service.stop()


def test_a_service_ready_again_after_an_automatic_restart_is_recovered(tmp_path, monkeypatch):
    events = []
    marker = tmp_path / "crashed-once"
    spec = SystemServiceSpec(
        service_id="relay",
        command_factory=lambda profile: f"test -f {marker} || {{ touch {marker}; exit 1; }}; exec sleep 30",
        restart_delay_sec=0.02,
        restart_backoff_max_sec=0.05,
    )
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "real", None, tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    try:
        assert service.start()["success"] is True
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not any(name == "node_recovered" for name, _f in events):
            time.sleep(0.02)
        recovered = [fields for name, fields in events if name == "node_recovered"]
        assert recovered == [{"node": "relay", "reason": "exited with return code 1", "attempt": 1}]
        assert service.snapshot().ready is True
    finally:
        service.stop()


def test_a_boot_level_entity_never_gives_up_but_escalates(tmp_path, monkeypatch):
    events = []
    spec = SystemServiceSpec(
        service_id="arming_authority",
        command_factory=lambda profile: "exit 5",
        restart_delay_sec=0.02,
        restart_backoff_max_sec=0.05,
        restart_max_attempts=2,
        scope="boot",
    )
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "real", None, tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    try:
        assert service.start()["success"] is True
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and service.restart_state()["restarts"] < 5:
            time.sleep(0.02)
        state = service.restart_state()
        assert state["restarts"] >= 5
        assert state["gave_up"] is False and state["escalated"] is True
        failed = [fields for name, fields in events if name == "recovery_failed"]
        # Reported once, when it passed its restarts in a row.
        assert len(failed) == 1 and failed[0]["gave_up"] is False
    finally:
        service.stop()


def test_a_running_process_without_its_heartbeat_is_restarted(tmp_path, monkeypatch):
    events = []
    spec = SystemServiceSpec(
        service_id="arming_authority",
        command_factory=lambda profile: "sleep 30",
        restart_delay_sec=0.05,
        restart_backoff_max_sec=0.1,
        health_restart_after_sec=1.0,
        scope="boot",
    )
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "real", None, tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    # Its heartbeat never arrives.
    monkeypatch.setattr(service._monitor, "readiness", lambda: (False, "waiting for topic(s): /arming_authority/status"))
    try:
        service.start()
        first_pid = service.snapshot().pid
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline and service.restart_state()["restarts"] < 1:
            time.sleep(0.05)
        assert service.restart_state()["restarts"] >= 1
        assert service.snapshot().alive and service.snapshot().pid != first_pid
        assert any(name == "node_stopped" and "heartbeat missing" in fields["reason"] for name, fields in events)
    finally:
        service.stop()


def _configuration_server_spec(**changes):
    import dataclasses

    from iii_drone_supervision.system_spec import get_system_profile

    spec = get_system_profile("sim").service_map()["configuration_server"]
    return dataclasses.replace(spec, **changes)


def test_the_configuration_server_is_restarted_with_a_backoff_after_an_exit(tmp_path, monkeypatch):
    events = []
    # The real entry with a command that exits at once (a server that cannot load).
    spec = _configuration_server_spec(
        command_factory=lambda profile: "exit 1", restart_delay_sec=0.05, restart_backoff_max_sec=0.1
    )
    assert spec.boot_scoped and spec.restart_on_exit
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "sim", _FakeNode(), tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    try:
        assert "boot-level entity: it starts with `iii system boot`" in (tmp_path / "output.log").read_text()
        assert service.start()["success"] is True
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and service.restart_state()["restarts"] < 2:
            time.sleep(0.02)
        assert service.restart_state()["restarts"] >= 2
        assert any(
            name == "node_stopped" and fields["node"] == "configuration_server"
            and fields["reason"] == "process exited (return code 1)"
            for name, fields in events
        )
    finally:
        service.stop()
    # The production backoff: 2 s doubling to 30 s for quick exits in a row.
    production = ServiceProcess(_configuration_server_spec(), "sim", _FakeNode(), tmp_path / "production")
    delays = []
    for quick_exits in range(1, 7):
        production._quick_exits = quick_exits
        delays.append(production.restart_delay())
    assert delays == [2.0, 4.0, 8.0, 16.0, 30.0, 30.0]


def test_a_stop_gives_the_configuration_server_time_to_finish_its_write(tmp_path):
    # SIGTERM first; the process drains its write in progress and exits on its own.
    spec = _configuration_server_spec(
        command_factory=lambda profile: "exec python3 -c \"import signal, sys, time; "
        "signal.signal(signal.SIGTERM, lambda *a: (time.sleep(0.5), print('drained', flush=True), sys.exit(0))); "
        "print('up', flush=True); time.sleep(30)\"",
        restart_on_exit=False,
    )
    service = ServiceProcess(spec, "sim", _FakeNode(), tmp_path)
    try:
        service.start()
        deadline = time.monotonic() + 5.0
        # The command itself is in the log: wait for the process's own line.
        while time.monotonic() < deadline and "\nup\n" not in (tmp_path / "output.log").read_text():
            time.sleep(0.05)
        started = time.monotonic()
        assert service.stop()["success"] is True
        assert time.monotonic() - started < spec.stop_timeout_sec
        time.sleep(0.2)
        log = (tmp_path / "output.log").read_text()
        assert "drained" in log and "returncode=0" in log, log
    finally:
        service.destroy()


def test_wait_while_starting_waits_only_within_the_ready_timeout_of_the_start(tmp_path, monkeypatch):
    spec = SystemServiceSpec(
        service_id="demo_boot",
        command_factory=lambda profile: "sleep 30",
        ready_timeout_sec=0.6,
        restart_on_exit=False,
        scope="boot",
    )
    service = ServiceProcess(spec, "sim", None, tmp_path)
    readiness = {"ready": False}
    monkeypatch.setattr(service._monitor, "readiness", lambda: (readiness["ready"], "waiting for topic(s): /x"))
    try:
        assert service.wait_while_starting() == (False, "service process is not running")
        service.start()
        started = time.monotonic()
        ready, reason = service.wait_while_starting()
        assert not ready and "waiting for topic" in reason
        assert 0.3 <= time.monotonic() - started < 2.0
        # Long past its start: not waited for again.
        started = time.monotonic()
        assert service.wait_while_starting()[0] is False
        assert time.monotonic() - started < 0.3
        readiness["ready"] = True
        assert service.wait_while_starting() == (True, "waiting for topic(s): /x")
    finally:
        service.destroy()


def test_the_agents_entity_lines_are_left_out_and_its_session_lines_and_warnings_stay(tmp_path):
    # W7 10.5: the Micro XRCE-DDS Agent logged ~90 info lines per session start
    # (one per DDS entity PX4 creates), which broke a short flight's log-rate
    # budget; the session lines and every warning or error must stay.
    from iii_drone_supervision.system_spec import get_system_profile

    # Every profile, the Pi's real one (cross-built agent) included.
    for profile in ("sim", "real", "opti_track", "hil"):
        agent = next(spec for spec in get_system_profile(profile).services if spec.service_id == "micro_ros_agent")
        assert agent.output_omit, profile
        assert "-v 4" in agent.command_factory(profile), profile
    esc = "\x1b"
    lines = [
        f"[1.0] info     | Root.cpp          | create_client           | create                 | client_key: 0x01, session_id: 0x81",
        f"[1.1] info     | SessionManager.hpp | establish_session       | session established    | client_key: 0x01",
        f"[1.2] {esc}[32minfo{esc}[m     | ProxyClient.cpp   | {esc}[37mcreate_topic            {esc}[m | topic created          | topic_id: 0x800(2)",
        f"[1.3] info     | ProxyClient.cpp   | create_datawriter       | datawriter created     | datawriter_id: 0x800(5)",
        f"[1.4] info     | ProxyClient.cpp   | create_participant      | participant created    | participant_id: 0x000(1)",
        f"[1.5] info     | ProxyClient.cpp   | delete_datareader       | datareader deleted     | datareader_id: 0x800(6)",
        f"[1.6] warning  | ProxyClient.cpp   | create_datawriter       | datawriter creation error | datawriter_id: 0x801(5)",
        f"[1.7] info     | Root.cpp          | delete_client           | delete                 | client_key: 0x01",
        f"[1.8] info     | SessionManager.hpp | destroy_session         | session closed         | client_key: 0x01",
        f"[1.9] error    | UDPv4AgentLinux.cpp | recv_message          | socket error           | errno: 104",
    ]
    output = tmp_path / "agent_output.txt"
    output.write_text("".join(line + "\n" for line in lines))  # with its terminal colours
    spec = SystemServiceSpec(
        service_id="fake_agent",
        command_factory=lambda profile: f"cat {output}",
        restart_on_exit=False,
        stop_timeout_sec=1.0,
        output_omit=agent.output_omit,
    )
    service = ServiceProcess(spec, "sim", None, tmp_path)
    try:
        assert service.start()["success"] is True
        deadline = time.time() + 5.0
        while time.time() < deadline and "SERVICE END" not in (tmp_path / "output.log").read_text(encoding="utf-8"):
            time.sleep(0.05)
        log_text = (tmp_path / "output.log").read_text(encoding="utf-8")
    finally:
        service.destroy()
    for kept in ("create_client", "session established", "datawriter creation error", "delete_client",
                 "session closed", "socket error"):
        assert kept in log_text, kept
    for omitted in ("topic created", "datawriter created", "participant created", "datareader deleted"):
        assert omitted not in log_text, omitted


def test_an_exit_during_the_daemons_stop_is_its_stop_and_never_restarted(tmp_path, monkeypatch):
    """SIGTERM (docs/supervision-and-process-management.md): the daemon stops its children itself."""
    events = []
    spec = SystemServiceSpec(
        service_id="micro_ros_agent",
        command_factory=lambda profile: "sleep 0.3",
        restart_delay_sec=0.05,
        restart_backoff_max_sec=0.1,
        scope="boot",
    )
    monkeypatch.setattr(service_manager.rclpy, "ok", lambda: True)
    service = ServiceProcess(spec, "real", None, tmp_path, on_event=lambda name, fields: events.append((name, fields)))
    try:
        assert service.start()["success"] is True
        service.begin_daemon_stop()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not any(name == "node_stopped" for name, _ in events):
            time.sleep(0.02)
        time.sleep(0.3)
        assert [(name, fields["reason"]) for name, fields in events if name == "node_stopped"] == [
            ("node_stopped", "daemon stop (return code 0)")]
        assert not any(name in ("node_started", "node_recovered") for name, _ in events)
        assert service.restart_state()["restarts"] == 0
        assert "exited unexpectedly" not in (tmp_path / "output.log").read_text()
    finally:
        service.stop()
