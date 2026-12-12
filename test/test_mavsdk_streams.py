"""The PX4 link clients' stream timing (flight_data.mavsdk_streams)."""

import asyncio
import logging
import time

from iii_drone_supervision.flight_data import mavsdk_streams
from iii_drone_supervision.flight_data.mavsdk_streams import StreamMonitor


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def _monitor(caplog, clock=None):
    logger = logging.getLogger("test.mavsdk_streams")
    logger.propagate = True
    caplog.set_level(logging.INFO, logger="test.mavsdk_streams")
    return StreamMonitor("runtime_api", logger, heartbeat_timeout_s=3.0, monotonic=clock or Clock())


def _warnings(caplog):
    return [r.getMessage() for r in caplog.records if r.levelno == logging.WARNING]


def test_samples_held_back_after_a_gap_name_the_client_and_the_stream(caplog):
    clock = Clock()
    monitor = _monitor(caplog, clock)
    for _ in range(3):
        monitor.sample("armed")
        clock.now += 1.0
    clock.now += 1.6  # 2.6 s without a heartbeat sample (no link loss yet), then three at once
    for _ in range(3):
        monitor.sample("armed")
        clock.now += 0.01
    lines = _warnings(caplog)
    assert len(lines) == 1
    assert "PX4 link client runtime_api: stream armed delivered 3 samples within 0.02 s after 2.6 s" in lines[0]
    assert "held back between PX4 and this client" in lines[0]
    snapshot = monitor.snapshot()
    assert snapshot["streams"]["armed"] == {"samples": 6, "max_gap_s": 2.6, "held_back": 1}


def test_a_quiet_px4_that_resumes_at_its_rate_is_no_held_back_burst(caplog):
    clock = Clock()
    monitor = _monitor(caplog, clock)
    monitor.sample("armed")
    clock.now += 4.0  # PX4 silent (a reboot, a slow SIM), then 1 Hz again
    for _ in range(3):
        monitor.sample("armed")
        clock.now += 1.0
    assert _warnings(caplog) == []
    assert monitor.snapshot()["streams"]["armed"]["held_back"] == 0


def test_samples_at_px4_rediscovery_are_no_held_back_burst(caplog):
    """After a link loss (a SITL restart, a flight controller reboot) the server
    hands over a few samples at once when it rediscovers PX4; the loss and
    return lines report that, not a held-back WARN (2026-12-12 int3 SIM check)."""
    clock = Clock()
    monitor = _monitor(caplog, clock)
    monitor.sample("armed")
    clock.now += 34.5
    for _ in range(3):
        monitor.sample("armed")
    assert _warnings(caplog) == []
    assert monitor.snapshot()["streams"]["armed"] == {"samples": 4, "max_gap_s": 34.5, "held_back": 0}


def test_heartbeat_freshness_follows_the_heartbeat_stream_only(caplog):
    clock = Clock()
    monitor = _monitor(caplog, clock)
    assert monitor.heartbeat_age() is None and not monitor.heartbeat_fresh()
    monitor.sample("armed")
    clock.now += 2.9
    monitor.sample("in_air")
    assert monitor.heartbeat_fresh()
    clock.now += 0.2
    assert not monitor.heartbeat_fresh()
    monitor.heartbeat_lost("commands refused")
    clock.now += 2.0
    monitor.sample("armed")
    monitor.heartbeat_back()
    messages = [r.getMessage() for r in caplog.records]
    assert "PX4 link client runtime_api: no PX4 heartbeat for 3.1 s (timeout 3.0 s): commands refused" in messages
    assert "PX4 link client runtime_api: PX4 heartbeat back after 5.1 s without one" in messages


def test_a_blocked_loop_warns_once_per_interval_and_counts_the_rest(caplog):
    clock = Clock()
    monitor = _monitor(caplog, clock)
    monitor.loop_lag(0.2)
    monitor.loop_lag(1.4)
    clock.now += 5.0
    monitor.loop_lag(2.0)
    clock.now += mavsdk_streams.WARN_INTERVAL_S
    monitor.loop_lag(1.1)
    lines = _warnings(caplog)
    assert len(lines) == 2
    assert "its event loop was blocked for 1.4 s (limit 1.0 s)" in lines[0]
    assert lines[1].endswith("(1 more since the last such line)")
    snapshot = monitor.snapshot()
    assert snapshot["loop_blocked"] == 3 and snapshot["loop_blocked_max_s"] == 2.0


def test_the_loop_probe_sees_a_blocking_call_on_the_clients_loop(caplog):
    monitor = _monitor(caplog, time.monotonic)

    async def scenario():
        probe = asyncio.create_task(monitor.probe_loop(period_s=0.05))
        await asyncio.sleep(0.1)
        time.sleep(1.1)  # a blocking call in an async consumer
        await asyncio.sleep(0.1)
        probe.cancel()
        await asyncio.gather(probe, return_exceptions=True)

    asyncio.run(scenario())
    assert monitor.snapshot()["loop_blocked"] == 1
    assert any("its event loop was blocked for 1." in line for line in _warnings(caplog))
