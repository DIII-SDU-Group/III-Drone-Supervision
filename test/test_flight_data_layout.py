from datetime import datetime, timezone
from pathlib import Path

import yaml

from iii_drone_supervision.flight_data import layout
from iii_drone_supervision.flight_data.layout import (
    flight_data_root,
    list_flights,
    new_flight_dir,
    profile_root,
    unknown_px4_dir,
    write_atomically,
)


START = datetime(2026, 12, 2, 14, 2, 10, tzinfo=timezone.utc)


def test_flight_data_root_prefers_the_environment(monkeypatch, tmp_path):
    monkeypatch.setenv("III_FLIGHT_DATA_ROOT", str(tmp_path / "fd"))
    assert flight_data_root() == tmp_path / "fd"


def test_flight_data_root_uses_the_workspace(monkeypatch, tmp_path):
    monkeypatch.delenv("III_FLIGHT_DATA_ROOT", raising=False)
    monkeypatch.setenv("WORKSPACE_DIR", str(tmp_path))
    assert flight_data_root() == tmp_path / "flight-data"


def test_flight_data_root_falls_back_to_the_runtime_host(monkeypatch):
    monkeypatch.delenv("III_FLIGHT_DATA_ROOT", raising=False)
    monkeypatch.delenv("WORKSPACE_DIR", raising=False)
    monkeypatch.setattr(layout, "_workspace_root", lambda: None)
    assert flight_data_root() == Path("/home/iii/ws/flight-data")


def test_profile_root_and_unknown_px4(tmp_path):
    assert profile_root("opti_track", tmp_path) == tmp_path / "opti_track"
    assert profile_root("", tmp_path) == tmp_path / "unknown"
    assert profile_root("../x", tmp_path) == tmp_path / ".._x"
    assert unknown_px4_dir(tmp_path / "sim") == tmp_path / "sim" / "unknown" / "px4"


def test_new_flight_dir_suffixes_a_clash(tmp_path):
    first = new_flight_dir(tmp_path, START)
    second = new_flight_dir(tmp_path, START)
    third = new_flight_dir(tmp_path, START.replace(tzinfo=None))

    assert first == ("2026-12-02_14-02-10Z", tmp_path / "2026-12-02" / "2026-12-02_14-02-10Z")
    assert second[0] == "2026-12-02_14-02-10Z_2"
    assert third[0] == "2026-12-02_14-02-10Z_3"
    assert all(path.is_dir() for _, path in (first, second, third))


def test_new_flight_dir_converts_to_utc(tmp_path):
    from datetime import timedelta

    local = START.astimezone(timezone(timedelta(hours=1)))
    flight_id, path = new_flight_dir(tmp_path, local)
    assert flight_id == "2026-12-02_14-02-10Z"


def _flight(root, flight_id, **data):
    date = flight_id[:10]
    folder = root / date / flight_id
    folder.mkdir(parents=True)
    if data:
        (folder / "flight.yaml").write_text(yaml.safe_dump(data))
    return folder


def test_list_flights_reads_flight_yaml_in_start_order(tmp_path):
    _flight(tmp_path, "2026-12-02_14-02-10Z_10", started_at="2026-12-02T14:02:10Z")
    _flight(tmp_path, "2026-12-02_14-02-10Z_2", started_at="2026-12-02T14:02:10Z")
    _flight(
        tmp_path, "2026-12-01_09-00-00Z",
        started_at="2026-12-01T09:00:00Z", ended_at="2026-12-01T09:30:00Z", flown=True, end_reason="cut",
    )
    _flight(tmp_path, "2026-12-02_14-02-10Z")  # no flight.yaml: the id gives the start
    _flight(tmp_path, "2026-12-03_00-00-00Z", started_at="2026-12-03T00:00:00Z", cut_off=True, flown=False)
    (tmp_path / "unknown" / "px4").mkdir(parents=True)
    (tmp_path / "2026-12-02" / "not-a-flight").mkdir()

    spans = list_flights(tmp_path)

    assert [span.id for span in spans] == [
        "2026-12-01_09-00-00Z",
        "2026-12-02_14-02-10Z",
        "2026-12-02_14-02-10Z_2",
        "2026-12-02_14-02-10Z_10",
        "2026-12-03_00-00-00Z",
    ]
    first = spans[0]
    assert first.started_at == datetime(2026, 12, 1, 9, tzinfo=timezone.utc)
    assert first.ended_at == datetime(2026, 12, 1, 9, 30, tzinfo=timezone.utc)
    assert first.flown is True and first.end_reason == "cut" and not first.open
    assert spans[1].flown is None and spans[1].ended_at is None and spans[1].open
    assert spans[-1].cut_off and not spans[-1].open
    assert layout.find_flight(tmp_path, "2026-12-02_14-02-10Z_2") == spans[2].path
    assert layout.find_flight(tmp_path, "2026-12-09_00-00-00Z") is None


def test_list_flights_of_a_missing_profile_is_empty(tmp_path):
    assert list_flights(tmp_path / "missing") == []


def test_write_atomically_replaces_whole_and_leaves_no_temporary(tmp_path):
    path = tmp_path / "flight.yaml"
    write_atomically(path, "a: 1\n")
    write_atomically(path, "a: 2\n")
    assert path.read_text() == "a: 2\n"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["flight.yaml"]
