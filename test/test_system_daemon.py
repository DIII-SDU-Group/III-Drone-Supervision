import asyncio
import time

from iii_drone_supervision.system_daemon import _handle_request


class _FakeManager:
    booted = False

    def boot(self, profile, reason=None):
        return {"profile": profile} if reason is None else {"profile": profile, "reason": reason}

    def start(self, **kwargs):
        return kwargs

    def stop(self, **kwargs):
        return kwargs

    def restart(self, **kwargs):
        return kwargs

    def shutdown_runtime(self, **kwargs):
        return kwargs

    def status(self):
        return {"booted": False}

    def runtime_snapshot(self):
        return {"booted": False, "active": False}

    def managed_node_ids(self):
        return ["a", "b"]

    def service_ids(self):
        return ["micro_ros_agent"]

    def service_start(self, service_id):
        return {"service": service_id, "success": True}

    def service_stop(self, service_id):
        return {"service": service_id, "success": True}

    def service_restart(self, service_id):
        return {"service": service_id, "success": True}

    def tmux_session_spec(self):
        return {"session_name": "iii_sim", "windows": []}

    def log_dir(self, entity_id):
        return f"/tmp/{entity_id}"


def test_daemon_handle_request_routes_known_commands():
    manager = _FakeManager()

    assert asyncio.run(_handle_request(manager, {"command": "ping"}))["ok"]
    assert asyncio.run(_handle_request(manager, {"command": "runtime_status"}))["result"] == {
        "booted": False,
        "active": False,
    }
    assert asyncio.run(_handle_request(manager, {"command": "boot", "profile": "sim"}))["result"] == {"profile": "sim"}
    assert asyncio.run(_handle_request(manager, {"command": "list_nodes"}))["result"]["managed_nodes"] == ["a", "b"]
    assert (
        asyncio.run(_handle_request(manager, {"command": "list_services"}))["result"]["services"]
        == ["micro_ros_agent"]
    )
    assert asyncio.run(
        _handle_request(manager, {"command": "service_start", "service_id": "micro_ros_agent"})
    )["result"] == {"service": "micro_ros_agent", "success": True}
    assert (
        asyncio.run(_handle_request(manager, {"command": "log_dir", "entity_id": "pl_mapper"}))["result"]["log_dir"]
        == "/tmp/pl_mapper"
    )


def test_daemon_handle_request_reports_unknown_commands():
    manager = _FakeManager()

    response = asyncio.run(_handle_request(manager, {"command": "missing"}))

    assert not response["ok"]
    assert "Unknown command" in response["error"]


def test_blocking_start_does_not_starve_daemon_asyncio_loop():
    class _BlockingManager(_FakeManager):
        def start(self, **kwargs):
            time.sleep(0.15)
            return kwargs

    async def exercise():
        started_at = time.monotonic()
        request = asyncio.create_task(
            _handle_request(
                _BlockingManager(),
                {
                    "command": "start",
                    "activate": True,
                    "select_nodes": [],
                    "include_dependencies": False,
                },
            )
        )
        await asyncio.sleep(0.02)
        loop_delay = time.monotonic() - started_at
        response = await request
        return loop_delay, response

    loop_delay, response = asyncio.run(exercise())

    assert loop_delay < 0.1
    assert response["ok"] is True


class _FlightData:
    def __init__(self, blocking=False):
        self.blocking = blocking
        self.gated = []

    def status(self):
        return {"root": "/x", "profile": "sim", "flight": None}

    def status_software(self):
        return {"source": "git", "summary": "abc1234"}

    def command_gate(self, command):
        self.gated.append(command)
        if self.blocking and command in ("restart", "shutdown", "kill_session", "service_stop", "service_restart"):
            return {"ok": False, "code": "PX4_LOG_DOWNLOAD_IN_PROGRESS", "error": "PX4 log still downloading", "px4_log": {}}
        return None


def test_daemon_reports_flight_data_in_status_and_on_its_own():
    manager = _FakeManager()
    flight_data = _FlightData()

    status = asyncio.run(_handle_request(manager, {"command": "status"}, flight_data))["result"]
    assert status == {
        "booted": False,
        "flight_data": {"root": "/x", "profile": "sim", "flight": None},
        # Live visualization (iii viz) is reported beside it; off without the module.
        "visualization": {"forwarding": False, "available": False},
        # III's arming authority (registration and holds); no client here.
        "arming": {"client_running": False, "detail": "the daemon has no arming hold client"},
        # The software the flights record (iii system status shows it).
        "software": {"source": "git", "summary": "abc1234"},
    }
    response = asyncio.run(_handle_request(manager, {"command": "flight_data_status"}, flight_data))
    assert response == {"ok": True, "result": {"flight_data": flight_data.status()}}
    # Without the module the status says so instead of failing.
    assert asyncio.run(_handle_request(manager, {"command": "status"}))["result"]["flight_data"]["available"] is False


def test_daemon_refuses_gated_commands_while_the_newest_px4_log_downloads():
    from iii_drone_supervision.system_daemon import _kill_session

    manager = _FakeManager()
    flight_data = _FlightData(blocking=True)

    response = asyncio.run(_handle_request(manager, {"command": "shutdown", "select_nodes": [], "include_dependencies": False}, flight_data))
    assert response["ok"] is False and response["code"] == "PX4_LOG_DOWNLOAD_IN_PROGRESS"
    assert _kill_session(flight_data)["code"] == "PX4_LOG_DOWNLOAD_IN_PROGRESS"
    # Stops are never refused.
    stop = {"command": "stop", "cleanup": False, "select_nodes": [], "include_dependencies": False}
    assert asyncio.run(_handle_request(manager, stop, flight_data))["ok"] is True

    flight_data.blocking = False
    assert _kill_session(flight_data) == {"ok": True, "result": {"allowed": True}}


def test_daemon_answers_a_px4_log_download_request_at_once():
    class _FlightData:
        def request_px4_download(self, flights, *, all_flights=False, **options):
            if all_flights:
                return {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "the aircraft is armed"}
            if options.get("px4_logs"):
                return {"ok": False, "code": "PX4_LOG_ARMING_CHECK_NOT_RUNNING", "error": "boot and start III"}
            return {"ok": True, "request": {"id": "1", "flights": flights, "state": "queued", **options}}

        def command_gate(self, command):
            return None

    request = {"command": "flight_data_px4_download", "flights": ["2026-12-02_14-02-10Z"]}
    response = asyncio.run(_handle_request(_FakeManager(), request, _FlightData()))
    assert response == {"ok": True, "result": {"request": {"id": "1", "flights": ["2026-12-02_14-02-10Z"],
                                                           "state": "queued"}}}
    refused = asyncio.run(_handle_request(_FakeManager(), {"command": "flight_data_px4_download", "all": True},
                                          _FlightData()))
    assert refused == {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "the aircraft is armed"}
    listing = asyncio.run(_handle_request(_FakeManager(), {"command": "flight_data_px4_download", "list": True},
                                          _FlightData()))
    assert listing["result"]["request"]["list_logs"] is True
    named = asyncio.run(_handle_request(_FakeManager(), {"command": "flight_data_px4_download",
                                                         "px4_logs": [{"kind": "latest"}]}, _FlightData()))
    assert named == {"ok": False, "code": "PX4_LOG_ARMING_CHECK_NOT_RUNNING", "error": "boot and start III"}


class _FakeHolds:
    def __init__(self):
        self.calls = []
        self.count = 0

    def hold(self, name, reason):
        self.calls.append(("hold", name, reason))

    def release(self, name):
        self.calls.append(("release", name))

    def acquire(self, name, reason, timeout_s):
        self.count += 1
        owner = f"system_daemon/{name}/{self.count}"
        self.calls.append(("acquire", owner, reason, timeout_s))
        return owner

    def release_owner(self, owner):
        self.calls.append(("release", owner))

    def unreachable(self):
        return None

    def authority(self):
        return None

    def status(self):
        return {"client_running": True, "detail": "registered with PX4", "authority": {"holds": []}}


def test_a_lifecycle_command_holds_arming_while_it_runs():
    from iii_drone_supervision.system_daemon import _DaemonRuntime

    holds = _FakeHolds()
    seen = []

    class Manager(_FakeManager):
        def start(self, **kwargs):
            seen.append(list(holds.calls))
            return kwargs

    runtime = _DaemonRuntime(Manager(), arming_holds=holds)

    async def run():
        task = asyncio.create_task(runtime.run())
        response = await asyncio.to_thread(
            runtime.dispatch,
            {"command": "start", "activate": True, "select_nodes": [], "include_dependencies": True,
             "daemon_timeout_sec": 45},
        )
        ping = await asyncio.to_thread(runtime.dispatch, {"command": "ping"})
        runtime.stop()
        await task
        return response, ping

    response, ping = asyncio.run(run())
    assert response["ok"] and ping["ok"]
    # Held while start ran (its own owner, ending at the command's timeout),
    # released after; a query holds nothing.
    acquired = ("acquire", "system_daemon/lifecycle/1", "III system start running", 45.0)
    assert seen == [[acquired]]
    assert holds.calls == [acquired, ("release", "system_daemon/lifecycle/1")]
    assert response["result"]["arming_hold"] == {"owner": "system_daemon/lifecycle/1", "held": True, "detail": "held"}


def test_the_status_carries_the_arming_authority():
    status = asyncio.run(_handle_request(_FakeManager(), {"command": "status"}, arming_holds=_FakeHolds()))
    assert status["result"]["arming"]["detail"] == "registered with PX4"
    status = asyncio.run(_handle_request(_FakeManager(), {"command": "status"}))
    assert status["result"]["arming"]["client_running"] is False



def _run_slow_start(progressing: bool, *, run_s: float = 1.5, stall_s: float = 0.5):
    import time as _time
    from iii_drone_supervision.system_daemon import _DaemonRuntime

    runtime_box = {}

    class Manager(_FakeManager):
        def start(self, **kwargs):
            deadline = _time.monotonic() + run_s
            tick = 0
            while _time.monotonic() < deadline:
                _time.sleep(0.1)
                if progressing:
                    tick += 1
                    runtime_box["runtime"].progress.queue({"command": "status", "operation_id": f"tick-{tick}"})
            return kwargs

    runtime = _DaemonRuntime(Manager(), arming_holds=_FakeHolds())
    runtime_box["runtime"] = runtime

    async def run():
        task = asyncio.create_task(runtime.run())
        response = await asyncio.to_thread(
            runtime.dispatch,
            {"command": "start", "activate": True, "select_nodes": [], "include_dependencies": True,
             "daemon_timeout_sec": stall_s},
        )
        # Let a stalled command finish before the loop stops.
        await asyncio.sleep(run_s)
        runtime.stop()
        await task
        return response

    return asyncio.run(run())


def test_a_lifecycle_command_longer_than_its_timeout_succeeds_while_it_makes_progress():
    # Workstation 2026-12-10: a boot of 254 s was reported failed at 240 s.
    response = _run_slow_start(True)
    assert response["ok"], response


def test_a_lifecycle_command_that_makes_no_progress_times_out_on_the_stall():
    response = _run_slow_start(False)
    assert not response["ok"]
    assert "made no progress for" in response["error"]


def test_sigterm_marks_the_daemon_stopping_first_then_closes_the_flight_before_the_nodes():
    from iii_drone_supervision import system_daemon

    order = []

    class Manager:
        def begin_daemon_stop(self):
            order.append("manager stopping")

        def close(self):
            order.append("nodes stopped")

    class FlightData:
        def begin_daemon_stop(self, signal_name, announced):
            order.append(f"flight data stopping ({signal_name})")

        def close(self, reason):
            order.append(f"flight closed ({reason})")

    class Holds:
        def stop(self):
            order.append("holds stopped")

    manager, flight_data = Manager(), FlightData()
    system_daemon.begin_daemon_stop(manager, flight_data, "SIGTERM", None)
    system_daemon.finish_daemon_stop(manager, flight_data, Holds())
    assert order == ["manager stopping", "flight data stopping (SIGTERM)", "flight closed (daemon_stop)",
                     "holds stopped", "nodes stopped"]
