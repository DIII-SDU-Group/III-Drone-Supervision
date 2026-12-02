from types import SimpleNamespace

from iii_drone_supervision.flight_data import retention


def _flight(root, flight_id, size):
    folder = root / flight_id[:10] / flight_id
    (folder / "rosbag").mkdir(parents=True)
    (folder / "rosbag" / "bag_0.mcap").write_bytes(b"x" * size)
    return folder


def _usage(free):
    return lambda path: SimpleNamespace(total=10**12, used=0, free=free)


def test_retention_limits_from_the_environment(monkeypatch):
    monkeypatch.delenv("III_FLIGHT_DATA_MAX_BYTES", raising=False)
    monkeypatch.delenv("III_FLIGHT_DATA_MIN_FREE_BYTES", raising=False)
    assert retention.retention_limits() == (40_000_000_000, 15_000_000_000)
    monkeypatch.setenv("III_FLIGHT_DATA_MAX_BYTES", "2e9")
    monkeypatch.setenv("III_FLIGHT_DATA_MIN_FREE_BYTES", "garbage")
    assert retention.retention_limits() == (2_000_000_000, 15_000_000_000)


def test_enforce_deletes_oldest_whole_flights_beyond_max_bytes(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    _flight(tmp_path, "2026-12-02_10-00-00Z", 100)
    _flight(tmp_path, "2026-12-02_11-00-00Z", 100)

    deleted = retention.enforce(
        tmp_path, open_flight_id="2026-12-02_11-00-00Z",
        max_bytes=250, min_free_bytes=0, disk_usage=_usage(10**12),
    )

    assert deleted == ["2026-12-01_10-00-00Z"]
    assert not (tmp_path / "2026-12-01").exists()  # emptied date folder removed
    assert (tmp_path / "2026-12-02" / "2026-12-02_10-00-00Z").exists()


def test_enforce_never_deletes_the_open_flight(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 500)
    _flight(tmp_path, "2026-12-02_10-00-00Z", 100)

    deleted = retention.enforce(
        tmp_path, open_flight_id="2026-12-01_10-00-00Z",
        max_bytes=50, min_free_bytes=0, disk_usage=_usage(10**12),
    )

    assert deleted == ["2026-12-02_10-00-00Z"]
    assert (tmp_path / "2026-12-01" / "2026-12-01_10-00-00Z").exists()


def test_enforce_deletes_for_low_free_space(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    _flight(tmp_path, "2026-12-01_11-00-00Z", 100)
    _flight(tmp_path, "2026-12-01_12-00-00Z", 100)

    deleted = retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=10**9, min_free_bytes=1150, disk_usage=_usage(1000),
    )

    assert deleted == ["2026-12-01_10-00-00Z", "2026-12-01_11-00-00Z"]


def test_enforce_counts_and_deletes_unclaimed_px4_logs_in_time_order(tmp_path):
    _flight(tmp_path, "2026-12-02_10-00-00Z", 100)
    px4 = tmp_path / "unknown" / "px4"
    px4.mkdir(parents=True)
    (px4 / "2026-12-01_08-00-00Z.ulg").write_bytes(b"x" * 100)
    (px4 / "2026-12-03_08-00-00Z.ulg.part").write_bytes(b"x" * 100)

    assert retention.profile_usage(tmp_path) == 200
    deleted = retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=150, min_free_bytes=0, disk_usage=_usage(10**12),
    )

    assert deleted == ["unknown/px4/2026-12-01_08-00-00Z.ulg"]
    assert (px4 / "2026-12-03_08-00-00Z.ulg.part").exists()


def test_enforce_keeps_everything_within_limits(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    assert retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=1000, min_free_bytes=10, disk_usage=_usage(100),
    ) == []
    assert retention.enforce(tmp_path / "missing", open_flight_id=None, max_bytes=0, min_free_bytes=0) == []
