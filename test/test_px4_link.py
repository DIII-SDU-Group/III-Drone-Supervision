import asyncio
import threading

import pytest

from iii_drone_supervision.flight_data.px4_link import (
    DEFAULT_GRPC_PORT,
    Px4Link,
    Px4LinkUnavailable,
    Px4Telemetry,
    grpc_port_from_environment,
)
from px4_fakes import FakeSystem, FakeVehicle, wait_until


def _link(system, **kwargs) -> Px4Link:
    kwargs.setdefault("heartbeat_timeout_s", 0.1)
    return Px4Link(
        system_factory=lambda address, port: system,
        backoff_initial_s=0.01,
        backoff_max_s=0.05,
        **kwargs,
    )


def test_port_comes_from_the_environment():
    assert grpc_port_from_environment({}) == DEFAULT_GRPC_PORT == 50051
    assert grpc_port_from_environment({"III_PX4_LINK_GRPC_PORT": "50060"}) == 50060
    assert grpc_port_from_environment({"III_PX4_LINK_GRPC_PORT": "nonsense"}) == 50051


def test_follows_telemetry_and_reports_changes():
    system = FakeSystem()
    seen: list[Px4Telemetry] = []
    link = _link(system, on_telemetry=seen.append)
    link.start()
    try:
        assert wait_until(lambda: link.telemetry().connected and link.telemetry().armed is False)
        assert link.telemetry().landed_state == "ON_GROUND"
        assert link.connected_since() is not None
        assert wait_until(lambda: link.gps_fix() == "NO_FIX")

        system.vehicle.armed = True
        system.vehicle.in_air = True
        system.vehicle.landed_state = "IN_AIR"
        assert wait_until(
            lambda: link.telemetry().armed is True
            and link.telemetry().in_air is True
            and link.telemetry().landed_state == "IN_AIR"
        )
        assert any(t.armed is True for t in seen)
        # Only changes are reported, not every stream sample.
        count = len(seen)
        threading.Event().wait(0.1)
        assert len(seen) == count

        system.vehicle.connected = False
        assert wait_until(lambda: not link.telemetry().connected)
        assert link.telemetry().armed is None
        assert link.connected_since() is None
        with pytest.raises(Px4LinkUnavailable):
            link.run(lambda s: asyncio.sleep(0), 1.0)
        system.vehicle.connected = True
        assert wait_until(lambda: link.telemetry().connected)
    finally:
        link.stop()
    assert not link.telemetry().connected


def test_the_heartbeat_is_the_connection_never_a_connection_state_subscription(caplog):
    """mavsdk_server never drops a connection-state subscription and calls all
    of them at every PX4 discovery and heartbeat timeout (mavsdk_streams)."""
    system = FakeSystem()
    link = _link(system)
    caplog.set_level("INFO", logger="iii.flight_data.px4_link")
    link.start()
    try:
        assert wait_until(lambda: link.connected)
        system.vehicle.connected = False
        assert wait_until(lambda: not link.telemetry().connected)
        system.vehicle.connected = True
        assert wait_until(lambda: link.telemetry().connected)
        assert system.core.connection_state_calls == 0
        status = link.status()
        assert status["heartbeat_age_s"] is not None
        streams = status["streams"]
        assert streams["client"] == "system_daemon"
        # In air comes from the landed state: three streams, not four.
        assert set(streams["streams"]) == {"armed", "landed_state", "gps_info"}
    finally:
        link.stop()
    text = caplog.text
    assert "following armed, landed_state, gps_info" in text
    assert "no connection-state subscription" in text
    assert "no PX4 heartbeat for" in text and "PX4 heartbeat back after" in text


def test_in_air_follows_the_landed_state_as_mavsdk_derives_it():
    system = FakeSystem()
    link = _link(system)
    link.start()
    try:
        assert wait_until(lambda: link.telemetry().in_air is False)
        for state, in_air in (("TAKING_OFF", True), ("UNKNOWN", True), ("ON_GROUND", False),
                              ("IN_AIR", True), ("LANDING", True), ("ON_GROUND", False)):
            system.vehicle.landed_state = state
            assert wait_until(
                lambda: link.telemetry().landed_state == state and link.telemetry().in_air is in_air
            ), state
    finally:
        link.stop()


def test_run_is_serialized_and_bounded():
    system = FakeSystem()
    link = _link(system)
    link.start()
    try:
        assert wait_until(lambda: link.connected)
        active = []
        overlaps = []

        async def work(s):
            active.append(1)
            if len(active) > 1:
                overlaps.append(True)
            await asyncio.sleep(0.05)
            active.pop()
            return s

        results = []
        threads = [
            threading.Thread(target=lambda: results.append(link.run(work, 2.0))) for _ in range(4)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(5)
        assert results == [system] * 4
        assert not overlaps

        with pytest.raises(TimeoutError):
            link.run(lambda s: asyncio.sleep(1.0), 0.05)
        with pytest.raises(ValueError):
            link.run(lambda s: _raise(ValueError("boom")), 1.0)
    finally:
        link.stop()


async def _raise(exc):
    raise exc


def test_reconnects_with_back_off_and_never_raises():
    vehicle = FakeVehicle()
    calls = {"count": 0}

    def factory(address, port):
        calls["count"] += 1
        if calls["count"] < 3:
            raise ConnectionError("mavsdk_server not up")
        return FakeSystem(vehicle)

    link = Px4Link(system_factory=factory, backoff_initial_s=0.01, backoff_max_s=0.02, heartbeat_timeout_s=0.1)
    link.start()
    try:
        assert wait_until(lambda: link.connected)
        assert calls["count"] == 3
        assert link.status()["connection_attempts"] == 3
    finally:
        link.stop()


def test_a_broken_stream_reconnects():
    vehicle = FakeVehicle()
    systems = []

    class Breaking(FakeSystem):
        def __init__(self):
            super().__init__(vehicle)
            original = self.telemetry.armed

            async def armed():
                async for value in original():
                    yield value
                    if len(systems) == 1:
                        raise RuntimeError("Socket closed")

            self.telemetry.armed = armed

    def factory(address, port):
        system = Breaking()
        systems.append(system)
        return system

    link = Px4Link(system_factory=factory, backoff_initial_s=0.01, backoff_max_s=0.02, heartbeat_timeout_s=0.1)
    link.start()
    try:
        assert wait_until(lambda: len(systems) >= 2 and link.connected)
        assert systems[0].closed
        assert "Socket closed" in (link.status()["last_error"] or "") or link.connected
    finally:
        link.stop()


def test_without_a_server_it_waits_quietly():
    link = Px4Link(port=1, backoff_initial_s=0.01, backoff_max_s=0.02, heartbeat_timeout_s=0.1)
    link.start()
    try:
        assert wait_until(lambda: link.status()["connection_attempts"] >= 2)
        assert not link.connected
        assert "not serving" in link.status()["last_error"]
        with pytest.raises(Px4LinkUnavailable):
            link.run(lambda s: asyncio.sleep(0), 1.0)
    finally:
        link.stop()



def test_importing_mavsdk_keeps_the_daemons_event_loop_policy(monkeypatch):
    """mavsdk installs uvloop's policy, which breaks ROS launch's process spawning."""
    import asyncio
    import sys
    import types

    from iii_drone_supervision.flight_data import px4_link

    class ForeignPolicy(asyncio.DefaultEventLoopPolicy):
        pass

    module = types.ModuleType("mavsdk_grpc")

    class System:
        pass

    module.System = System
    original = asyncio.get_event_loop_policy()

    def install_foreign_policy(name, *args, **kwargs):
        if name == "mavsdk_grpc":
            asyncio.set_event_loop_policy(ForeignPolicy())
            return module
        return real_import(name, *args, **kwargs)

    import builtins

    real_import = builtins.__import__
    monkeypatch.setattr(builtins, "__import__", install_foreign_policy)
    monkeypatch.delitem(sys.modules, "mavsdk_grpc", raising=False)
    try:
        assert px4_link._import_system() is System
        assert asyncio.get_event_loop_policy() is original
    finally:
        asyncio.set_event_loop_policy(original)
