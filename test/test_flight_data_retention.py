import json
from types import SimpleNamespace

from iii_drone_supervision.flight_data import retention


def _flight(root, flight_id, size):
    folder = root / flight_id[:10] / flight_id
    (folder / "rosbag").mkdir(parents=True)
    (folder / "rosbag" / "bag_0.mcap").write_bytes(b"x" * size)
    return folder


def _pull(folder):
    """What ``iii flight-data pull`` writes once its copy matches."""
    files = sorted(retention.flight_files(folder).items())
    (folder / ".pulled.json").write_text(json.dumps({"pulled_at": "2026-12-04T20:00:00Z", "files": files}))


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
        max_bytes=250, min_free_bytes=0, keep_unpulled=False, disk_usage=_usage(10**12),
    ).deleted

    assert deleted == ["2026-12-01_10-00-00Z"]
    assert not (tmp_path / "2026-12-01").exists()  # emptied date folder removed
    assert (tmp_path / "2026-12-02" / "2026-12-02_10-00-00Z").exists()


def test_enforce_never_deletes_the_open_flight(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 500)
    _flight(tmp_path, "2026-12-02_10-00-00Z", 100)

    deleted = retention.enforce(
        tmp_path, open_flight_id="2026-12-01_10-00-00Z",
        max_bytes=50, min_free_bytes=0, keep_unpulled=False, disk_usage=_usage(10**12),
    ).deleted

    assert deleted == ["2026-12-02_10-00-00Z"]
    assert (tmp_path / "2026-12-01" / "2026-12-01_10-00-00Z").exists()


def test_enforce_deletes_pulled_flights_for_low_free_space(tmp_path):
    for flight_id in ("2026-12-01_10-00-00Z", "2026-12-01_11-00-00Z", "2026-12-01_12-00-00Z"):
        _pull(_flight(tmp_path, flight_id, 100))

    deleted = retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=10**9, min_free_bytes=1201, disk_usage=_usage(1000),
    ).deleted

    assert deleted == ["2026-12-01_10-00-00Z", "2026-12-01_11-00-00Z"]


def test_enforce_counts_and_deletes_unclaimed_px4_logs_in_time_order(tmp_path):
    _flight(tmp_path, "2026-12-02_10-00-00Z", 100)
    px4 = tmp_path / "unknown" / "px4"
    px4.mkdir(parents=True)
    (px4 / "2026-12-01_08-00-00Z.ulg").write_bytes(b"x" * 100)
    (px4 / "2026-12-03_08-00-00Z.ulg.part").write_bytes(b"x" * 100)

    assert retention.profile_usage(tmp_path) == 200
    deleted = retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=150, min_free_bytes=0, keep_unpulled=False,
        disk_usage=_usage(10**12),
    ).deleted

    assert deleted == ["unknown/px4/2026-12-01_08-00-00Z.ulg"]
    assert (px4 / "2026-12-03_08-00-00Z.ulg.part").exists()


def test_enforce_keeps_everything_within_limits(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    assert retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=1000, min_free_bytes=10, disk_usage=_usage(100),
    ).deleted == []
    assert retention.enforce(tmp_path / "missing", open_flight_id=None, max_bytes=0, min_free_bytes=0).deleted == []


def test_policy_keeps_unpulled_flights_and_the_free_space_floor_except_in_sim():
    assert retention.policy("real") == (True, True)
    assert retention.policy("opti_track") == (True, True)
    assert retention.policy("hil") == (True, True)
    assert retention.policy("sim") == (False, False)


def test_hard_floor_from_the_environment(monkeypatch):
    monkeypatch.delenv("III_FLIGHT_DATA_HARD_FLOOR_BYTES", raising=False)
    assert retention.hard_floor_bytes() == 2_000_000_000
    monkeypatch.setenv("III_FLIGHT_DATA_HARD_FLOOR_BYTES", "5e8")
    assert retention.hard_floor_bytes() == 500_000_000


def test_unpulled_flights_are_never_deleted_for_free_space_or_the_budget(tmp_path):
    old = _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    _pull(_flight(tmp_path, "2026-12-01_11-00-00Z", 100))
    newest = _flight(tmp_path, "2026-12-01_12-00-00Z", 100)

    result = retention.enforce(
        tmp_path, open_flight_id=None, max_bytes=50, min_free_bytes=10**9, disk_usage=_usage(1000),
    )

    assert result.deleted == ["2026-12-01_11-00-00Z"]
    assert result.kept_unpulled == ["2026-12-01_10-00-00Z", "2026-12-01_12-00-00Z"]
    assert result.kept_unpulled_bytes == 200
    assert result.over_budget and result.low_space and result.total_bytes == 200
    assert old.exists() and newest.exists()


def test_a_flight_changed_since_its_pull_counts_as_unpulled(tmp_path):
    folder = _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    _pull(folder)
    assert retention.is_pulled(folder)
    (folder / "px4").mkdir()
    (folder / "px4" / "log.ulg").write_bytes(b"x" * 10)  # downloaded after the pull
    assert not retention.is_pulled(folder)
    (folder / "px4" / "log.ulg.part").write_bytes(b"x")  # a download in progress does not count
    _pull(folder)
    assert retention.is_pulled(folder)
    (folder / ".pulled.json").write_text("{torn")
    assert not retention.is_pulled(folder)

    result = retention.enforce(tmp_path, open_flight_id=None, max_bytes=0, min_free_bytes=0,
                               disk_usage=_usage(10**12))
    assert result.deleted == [] and result.kept_unpulled == ["2026-12-01_10-00-00Z"]


def test_unclaimed_px4_logs_go_only_once_pulled(tmp_path):
    px4 = tmp_path / "unknown" / "px4"
    px4.mkdir(parents=True)
    (px4 / "2026-12-01_08-00-00Z.ulg").write_bytes(b"x" * 100)
    (px4 / "2026-12-01_09-00-00Z.ulg").write_bytes(b"x" * 100)
    (tmp_path / "unknown" / ".pulled.json").write_text(json.dumps({"files": [["px4/2026-12-01_08-00-00Z.ulg", 100]]}))

    result = retention.enforce(tmp_path, open_flight_id=None, max_bytes=0, min_free_bytes=0,
                               disk_usage=_usage(10**12))

    assert result.deleted == ["unknown/px4/2026-12-01_08-00-00Z.ulg"]
    assert result.kept_unpulled == ["unknown/px4/2026-12-01_09-00-00Z.ulg"]


def test_sim_free_space_never_deletes_but_the_budget_does(tmp_path):
    _flight(tmp_path, "2026-12-01_10-00-00Z", 100)
    _flight(tmp_path, "2026-12-01_11-00-00Z", 100)
    keep_unpulled, free_space_floor = retention.policy("sim")

    # Another process filled the disk: nothing goes.
    result = retention.enforce(tmp_path, open_flight_id=None, max_bytes=10**9, min_free_bytes=10**9,
                               keep_unpulled=keep_unpulled, free_space_floor=free_space_floor,
                               disk_usage=_usage(10))
    assert result.deleted == [] and not result.low_space and result.kept_unpulled == []

    # Over the size cap: the oldest goes, pulled or not.
    result = retention.enforce(tmp_path, open_flight_id=None, max_bytes=150, min_free_bytes=10**9,
                               keep_unpulled=keep_unpulled, free_space_floor=free_space_floor,
                               disk_usage=_usage(10))
    assert result.deleted == ["2026-12-01_10-00-00Z"] and not result.over_budget


def test_px4_logs_of_no_flight_count_as_unpulled_until_the_pull_notes_each(tmp_path):
    only = tmp_path / "px4-only"
    only.mkdir()
    (only / "2026-12-04_14-06-04Z.ulg").write_bytes(b"x" * 100)
    (only / "2026-12-04_14-38-54Z.ulg").write_bytes(b"x" * 100)
    (only / "2026-12-04_14-50-10Z.ulg.part").write_bytes(b"x" * 10)  # still downloading
    _flight(tmp_path, "2026-12-04_15-00-00Z", 100)
    assert retention.profile_usage(tmp_path) == 300

    result = retention.enforce(tmp_path, open_flight_id=None, max_bytes=0, min_free_bytes=0,
                               disk_usage=_usage(10**12))
    assert result.deleted == []
    assert result.kept_unpulled == ["px4-only/2026-12-04_14-06-04Z.ulg", "px4-only/2026-12-04_14-38-54Z.ulg",
                                    "2026-12-04_15-00-00Z"]

    # The pull noted one log; the other was noted at another size (changed since): kept.
    (only / ".pulled.json").write_text(json.dumps({"files": [["2026-12-04_14-06-04Z.ulg", 100],
                                                             ["2026-12-04_14-38-54Z.ulg", 99]]}))
    assert retention.px4_only_log_pulled(tmp_path, only / "2026-12-04_14-06-04Z.ulg")
    assert not retention.px4_only_log_pulled(tmp_path, only / "2026-12-04_14-38-54Z.ulg")
    result = retention.enforce(tmp_path, open_flight_id=None, max_bytes=0, min_free_bytes=0,
                               disk_usage=_usage(10**12))
    assert result.deleted == ["px4-only/2026-12-04_14-06-04Z.ulg"]
    assert result.kept_unpulled == ["px4-only/2026-12-04_14-38-54Z.ulg", "2026-12-04_15-00-00Z"]
    assert (only / "2026-12-04_14-50-10Z.ulg.part").exists() and (only / ".pulled.json").exists()
