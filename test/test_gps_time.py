import ctypes

from iii_drone_supervision.flight_data import gps_time
from iii_drone_supervision.flight_data.gps_time import ChronyShm, GpsTimeFeeder, gps_sample

UTC_USEC = 1_797_000_000_000_000  # 2026-12


def test_a_sample_needs_a_3d_fix_and_a_plausible_utc():
    assert gps_sample(2, UTC_USEC, 2_000_000, 1_900_000, 5) is None  # 2D fix
    assert gps_sample(3, 0, 2_000_000, 1_900_000, 5) is None  # no UTC yet
    assert gps_sample(3, 1_000_000, 2_000_000, 1_900_000, 5) is None  # a simulator's epoch
    assert gps_sample(3, UTC_USEC, 2_000_000, 500_000, 5) is None  # 1.5 s old at publication
    # The UTC at publication: the measurement's UTC plus the delay to the publication.
    assert gps_sample(3, UTC_USEC, 2_000_000, 1_900_000, 42) == ((UTC_USEC + 100_000) * 1000, 42)
    assert gps_sample(6, UTC_USEC, 2_000_000, 0, 42) == (UTC_USEC * 1000, 42)


def test_the_shm_sample_follows_the_ntp_shm_protocol():
    assert ctypes.sizeof(gps_time._ShmTime) == 96
    segment = gps_time._ShmTime()
    ChronyShm(segment).write(1_797_000_000_123_456_789, 1_797_000_000_100_000_000)
    assert segment.mode == 1 and segment.count == 2 and segment.valid == 1
    assert (segment.clockTimeStampSec, segment.clockTimeStampUSec, segment.clockTimeStampNSec) == (
        1_797_000_000, 123_456, 123_456_789)
    assert (segment.receiveTimeStampSec, segment.receiveTimeStampUSec) == (1_797_000_000, 100_000)
    assert segment.leap == 0 and segment.precision == gps_time.PRECISION


class _Shm:
    def __init__(self):
        self.samples = []

    def write(self, utc_ns, received_ns):
        self.samples.append((utc_ns, received_ns))


def test_the_feeder_hands_chrony_one_sample_a_second_only_with_a_fix():
    now = [100.0]
    shm = _Shm()
    feeder = GpsTimeFeeder(attach=lambda: shm, clock=lambda: now[0])
    feeder.on_gps(1, UTC_USEC, 2_000_000, 1_900_000, 1)
    assert shm.samples == [] and feeder.status()["state"] == "no_fix"
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, (UTC_USEC + 100_000) * 1000 - 250_000_000)
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, 1)  # within the second: not sent
    assert len(shm.samples) == 1
    status = feeder.status()
    assert status["state"] == "feeding" and status["offset_s"] == 0.25 and status["samples"] == 1
    now[0] += 1.0
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, 1)
    assert len(shm.samples) == 2


def test_without_chronys_segment_the_feeder_is_unavailable_and_retries_later():
    now = [0.0]
    attaches = []
    feeder = GpsTimeFeeder(attach=lambda: attaches.append(1), clock=lambda: now[0])
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, 1)
    assert feeder.status()["state"] == "unavailable" and len(attaches) == 1
    now[0] += 5.0
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, 1)
    assert len(attaches) == 1
    now[0] += gps_time.RETRY_ATTACH_S
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, 1)
    assert len(attaches) == 2


def test_the_feeder_is_off_where_the_profile_has_no_gps_time():
    shm = _Shm()
    feeder = GpsTimeFeeder(attach=lambda: shm, enabled=lambda: False)
    feeder.on_gps(3, UTC_USEC, 2_000_000, 1_900_000, 1)
    assert shm.samples == [] and feeder.status()["state"] == "off"


def test_attach_without_a_segment_is_none():
    # No chrony SHM reference clock in a test environment (unit 9 is never configured).
    assert ChronyShm.attach(9) is None
