from datetime import datetime, timezone
import time

import pytest

from iii_drone_supervision.flight_data.px4_clock import (
    ClockSyncState,
    Px4ClockKeeper,
    date_command,
    decide,
    describe_offset,
    parse_chronyc_tracking,
    parse_date_output,
)
from iii_drone_supervision.flight_data.px4_link import Px4Link
from px4_fakes import FakeSystem, wait_until

SETTLED = ClockSyncState(True, True, "synchronized to 10.0.0.1")
UNSETTLED = ClockSyncState(True, False, "chrony is not synchronized (Not synchronised)")


@pytest.fixture
def link():
    system = FakeSystem()
    link = Px4Link(system_factory=lambda a, p: system, backoff_initial_s=0.01, backoff_max_s=0.02, heartbeat_timeout_s=0.1)
    link.system = system
    link.start()
    assert wait_until(lambda: link.connected and link.gps_fix() == "NO_FIX")
    yield link
    link.stop()


def _keeper(link, profile="opti_track", host=SETTLED, events=None, **kwargs):
    return Px4ClockKeeper(
        link,
        profile,
        host_clock=lambda: host,
        on_event=(lambda name, fields: events.append((name, fields))) if events is not None else None,
        shell_subscribe_s=0.02,
        **kwargs,
    )


def test_decide_conditions():
    base = dict(offset_seconds=-120.0, gps_fix="NO_FIX", host_clock=SETTLED, armed=False)
    assert decide(**base).set_clock
    assert not decide(**{**base, "offset_seconds": None}).set_clock
    assert not decide(**{**base, "gps_fix": "FIX_3D"}).set_clock
    assert not decide(**{**base, "host_clock": UNSETTLED}).set_clock
    assert not decide(**{**base, "armed": True}).set_clock
    assert not decide(**{**base, "armed": None}).set_clock
    assert not decide(**{**base, "offset_seconds": 4.9}).set_clock
    assert decide(**{**base, "offset_seconds": 5.0}).set_clock


def test_date_helpers():
    when = datetime(2026, 12, 2, 9, 5, 7, tzinfo=timezone.utc)
    assert date_command(when) == 'date -u -s "Dec 02 09:05:07 2026"'
    assert parse_date_output("nsh> date -u\nWed, Dec 02 09:05:07 2026\nnsh> ") == when
    assert parse_date_output("no date") is None
    assert describe_offset(-3.0) == "3.0 s behind"
    assert describe_offset(600) == "10 min ahead"
    assert describe_offset(-7300) == "2 h 1 min behind"


def test_chrony_tracking_parse():
    good = "A9FEA9FE,169.254.169.254,3,1764666000.0,0.000010,-0.000001,0.0,0,0,0,0,0,0,Normal\n"
    assert parse_chronyc_tracking(good).settled
    assert not parse_chronyc_tracking(good.replace("Normal", "Not synchronised")).settled
    assert not parse_chronyc_tracking(good.replace("0.000010", "1.5")).settled
    assert not parse_chronyc_tracking("garbage").settled


def test_sets_a_clock_that_is_off_without_gps(link):
    link.system.vehicle.clock_offset = -3600.0
    events = []
    keeper = _keeper(link, events=events)
    decision = keeper.check_now()
    assert decision is not None and decision.set_clock
    sent = link.system.vehicle.shell_sent
    assert sent[0] == "date -u"
    assert sent[1].startswith('date -u -s "')
    assert sent[2] == "date -u"
    assert abs(link.system.vehicle.clock_offset) < 2.0
    assert events and events[0][0] == "px4_clock_set"
    assert events[0][1]["offset_seconds"] == pytest.approx(-3600, abs=2)
    status = keeper.status()
    assert status["enabled"] is True
    assert status["source"] == "onboard computer"
    assert abs(status["offset_seconds"]) < 2.0
    # Set recently: not again within the retry window, even if PX4 drifts away.
    link.system.vehicle.clock_offset = -600.0
    decision = keeper.check_now()
    assert decision is not None and not decision.set_clock
    assert "recently" in decision.reason


def test_a_reboot_lifts_the_pause_after_a_setting(link):
    vehicle = link.system.vehicle
    vehicle.clock_offset = -3600.0
    keeper = _keeper(link)
    assert keeper.check_now().set_clock
    # PX4 reboots (the link drops and connects again) and restores an old time.
    vehicle.connected = False
    assert wait_until(lambda: link.connected_since() is None)
    vehicle.connected = True
    assert wait_until(lambda: link.connected_since() is not None)
    # The fake streams only changes: report the disarmed state again.
    vehicle.armed = True
    assert wait_until(lambda: link.telemetry().armed is True)
    vehicle.armed = False
    assert wait_until(lambda: link.telemetry().armed is False)
    vehicle.clock_offset = -600.0
    decision = keeper.check_now()
    assert decision is not None and decision.set_clock
    assert abs(vehicle.clock_offset) < 2.0


@pytest.mark.parametrize(
    "change, reason",
    [
        ({"armed": True}, "disarmed"),
        ({"gps_fix": "FIX_3D"}, "GPS"),
    ],
)
def test_leaves_the_clock_alone(link, change, reason):
    vehicle = link.system.vehicle
    vehicle.clock_offset = -3600.0
    for key, value in change.items():
        setattr(vehicle, key, value)
    if "armed" in change:
        assert wait_until(lambda: link.telemetry().armed is True)
    if "gps_fix" in change:
        assert wait_until(lambda: link.gps_fix() == "FIX_3D")
    keeper = _keeper(link)
    decision = keeper.check_now()
    assert decision is not None and not decision.set_clock
    assert reason in decision.reason
    assert all(not command.startswith("date -u -s") for command in vehicle.shell_sent)


def test_needs_a_settled_onboard_clock_and_a_real_offset(link):
    link.system.vehicle.clock_offset = -3600.0
    decision = _keeper(link, host=UNSETTLED).check_now()
    assert not decision.set_clock and "onboard clock" in decision.reason
    link.system.vehicle.clock_offset = 1.0
    decision = _keeper(link).check_now()
    assert not decision.set_clock and "threshold" in decision.reason


def test_disabled_off_the_aircraft_profiles(link):
    keeper = _keeper(link, profile="sim")
    keeper.start()
    keeper.stop()
    assert keeper.status() == {
        "enabled": False,
        "offset_seconds": None,
        "source": "not managed",
        "detail": "this profile's PX4 keeps its own clock",
        "gps_fix": None,
        "last_set_at": None,
        "last_set_offset_seconds": None,
        "last_error": None,
    }
    assert _keeper(link, profile="real").enabled


def test_checks_soon_after_connecting_then_periodically(link):
    link.system.vehicle.clock_offset = -3600.0
    keeper = _keeper(link, first_check_s=0.05, check_interval_s=0.3, poll_s=0.01)
    keeper.start()
    try:
        assert wait_until(lambda: any(c.startswith("date -u -s") for c in link.system.vehicle.shell_sent), 3)
        count = link.system.vehicle.shell_sent.count("date -u")
        assert wait_until(lambda: link.system.vehicle.shell_sent.count("date -u") > count, 3)
    finally:
        keeper.stop()


def test_a_failed_check_is_tried_again_soon_while_disarmed(link):
    vehicle = link.system.vehicle
    vehicle.clock_offset = -3600.0
    vehicle.fail_shell_times = 2  # PX4's shell not answering yet (just rebooted)
    keeper = _keeper(link, first_check_s=0.05, check_interval_s=30.0, poll_s=0.01, check_retry_s=(0.05, 0.05, 0.05))
    keeper.start()
    try:
        # Well before the 30 s interval.
        assert wait_until(lambda: any(c.startswith("date -u -s") for c in vehicle.shell_sent), 3)
        assert vehicle.shell_sent.count("date -u") >= 3
    finally:
        keeper.stop()


def test_a_failed_check_waits_for_the_interval_while_armed_or_after_its_tries(link):
    vehicle = link.system.vehicle
    vehicle.armed = True
    assert wait_until(lambda: link.telemetry().armed is True)
    vehicle.fail_shell_times = 100
    keeper = _keeper(link, first_check_s=0.05, check_interval_s=30.0, poll_s=0.01, check_retry_s=(0.05, 0.05, 0.05))
    keeper.start()
    try:
        assert wait_until(lambda: vehicle.shell_sent.count("date -u") == 1, 3)
        time.sleep(0.4)
        assert vehicle.shell_sent.count("date -u") == 1
    finally:
        keeper.stop()

    vehicle.armed = False
    assert wait_until(lambda: link.telemetry().armed is False)
    vehicle.shell_sent.clear()
    keeper = _keeper(link, first_check_s=0.05, check_interval_s=30.0, poll_s=0.01, check_retry_s=(0.05, 0.05, 0.05))
    keeper.start()
    try:
        assert wait_until(lambda: vehicle.shell_sent.count("date -u") == 4, 3)
        time.sleep(0.4)
        assert vehicle.shell_sent.count("date -u") == 4  # 4 tries, then the 30 s rhythm
    finally:
        keeper.stop()


def test_a_failing_link_is_recorded_not_raised():
    class Down:
        def run(self, *args, **kwargs):
            raise RuntimeError("the PX4 link is not connected")

        def gps_fix(self):
            return None

    keeper = Px4ClockKeeper(Down(), "real", host_clock=lambda: SETTLED)
    assert keeper.check_now() is None
    assert "not connected" in keeper.status()["last_error"]
