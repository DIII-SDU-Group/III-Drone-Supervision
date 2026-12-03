from datetime import datetime, timedelta, timezone
import json

import pytest
import yaml

from iii_drone_supervision.flight_data import layout
from iii_drone_supervision.flight_data.record import (
    FlightRecord,
    close_stale_open_flights,
    read_timeline,
)


START = datetime(2026, 12, 2, 14, 2, 10, tzinfo=timezone.utc)


def _read(record):
    return yaml.safe_load((record.path / "flight.yaml").read_text())


def _open(tmp_path, **kwargs):
    kwargs.setdefault("profile", "opti_track")
    kwargs.setdefault("reason", "iii_boot")
    kwargs.setdefault("source", "v2.2-3-gabc")
    kwargs.setdefault("host", "iii")
    kwargs.setdefault("now", START)
    return FlightRecord.open(tmp_path / "opti_track", **kwargs)


def test_open_writes_flight_yaml_and_flight_opened(tmp_path):
    record = _open(tmp_path, previous_id="2026-12-02_13-40-02Z", reason="cut")

    assert record.id == "2026-12-02_14-02-10Z"
    assert record.path == tmp_path / "opti_track" / "2026-12-02" / "2026-12-02_14-02-10Z"
    assert _read(record) == {
        "id": "2026-12-02_14-02-10Z",
        "profile": "opti_track",
        "host": "iii",
        "source": "v2.2-3-gabc",
        "started_at": "2026-12-02T14:02:10Z",
        "start_reason": "cut",
        "previous": "2026-12-02_13-40-02Z",
        "next": None,
        "flown": None,
        "takeoffs": 0,
        "airborne_seconds": 0.0,
        "missions": [],
        "custom_operations": 0,
        "px4_logs": [],
        "rosbag": None,
    }
    assert record.timeline() == [
        {"t": "2026-12-02T14:02:10.000Z", "event": "flight_opened", "reason": "cut",
         "previous": "2026-12-02_13-40-02Z"},
    ]
    assert [p.name for p in record.path.iterdir() if p.name.startswith(".")] == []


def test_open_suffixes_a_clash(tmp_path):
    first = _open(tmp_path)
    second = _open(tmp_path, previous_id=first.id, reason="cut")
    assert second.id == "2026-12-02_14-02-10Z_2"


def test_flight_bookkeeping_and_close(tmp_path):
    record = _open(tmp_path)
    record.observe("armed", at=START + timedelta(seconds=10))
    record.observe("takeoff", at=START + timedelta(seconds=12))
    record.observe("mission_started", at=START + timedelta(seconds=20), mission_id="opti-track-hover")
    record.observe("landed", at=START + timedelta(seconds=112))
    record.observe("custom_operation_started", at=START + timedelta(seconds=120), operation_id="op")
    record.note_takeoff(START + timedelta(seconds=200))
    record.note_takeoff(START + timedelta(seconds=205))  # already airborne: ignored
    record.set_px4_log("2026-12-02_14-03-01Z.ulg", 0, "downloading")
    record.set_px4_log("2026-12-02_14-03-01Z.ulg", 16009415, "pulled")
    record.set_rosbag(directory="rosbag", size_bytes=0, topic_count=31, manifest="opti_track")
    record.set_rosbag(size_bytes=1234)
    record.set_next("2026-12-02_14-12-40Z")

    assert record.close("cut", START + timedelta(seconds=210.5)) is True
    assert record.close("shutdown", START + timedelta(seconds=999)) is False

    data = _read(record)
    assert data["takeoffs"] == 2
    assert data["airborne_seconds"] == 110.5
    assert data["flown"] is True
    assert data["missions"] == ["opti-track-hover"]
    assert data["custom_operations"] == 1
    assert data["px4_logs"] == [{"file": "2026-12-02_14-03-01Z.ulg", "size": 16009415, "state": "pulled"}]
    assert data["rosbag"] == {"directory": "rosbag", "size_bytes": 1234, "topic_count": 31, "manifest": "opti_track"}
    assert data["next"] == "2026-12-02_14-12-40Z"
    assert data["ended_at"] == "2026-12-02T14:05:40Z"
    assert data["end_reason"] == "cut"
    events = [event["event"] for event in record.timeline()]
    assert events == [
        "flight_opened", "armed", "takeoff", "mission_started", "landed",
        "custom_operation_started", "flight_closed",
    ]
    assert record.timeline()[-1]["reason"] == "cut"
    assert record.timeline()[3]["mission_id"] == "opti-track-hover"


def test_close_without_takeoff_is_not_flown(tmp_path):
    record = _open(tmp_path)
    record.close("shutdown", START + timedelta(minutes=5))
    assert _read(record)["flown"] is False
    assert layout.list_flights(tmp_path / "opti_track")[0].flown is False


def test_load_is_read_only_and_attach_writes(tmp_path):
    record = _open(tmp_path)
    loaded = FlightRecord.load(record.path)
    assert loaded.id == record.id and loaded.started_at == START and not loaded.closed
    with pytest.raises(RuntimeError):
        loaded.event("x")
    with pytest.raises(RuntimeError):
        loaded.set_next("y")

    attached = FlightRecord.attach(record.path)
    attached.set_px4_log("a.ulg", 10, "pulled")
    assert _read(record)["px4_logs"] == [{"file": "a.ulg", "size": 10, "state": "pulled"}]
    assert _read(record)["start_reason"] == "iii_boot"  # the rest is kept


def test_timeline_survives_a_torn_last_line(tmp_path):
    record = _open(tmp_path)
    with record.timeline_path.open("ab") as stream:
        stream.write(b'{"t": "2026-12-02T14:02:11.000Z", "eve')  # power loss mid-write

    attached = FlightRecord.attach(record.path)
    attached.event("armed", at=START + timedelta(seconds=2))

    events = read_timeline(record.timeline_path)
    assert [event["event"] for event in events] == ["flight_opened", "armed"]
    lines = record.timeline_path.read_text().splitlines()
    assert json.loads(lines[-1])["event"] == "armed"


def test_event_fields_are_json_serialized(tmp_path):
    record = _open(tmp_path)
    entry = record.event("node_stopped", at=START, stopped=("a", "b"), kept=["c"], path=record.path)
    assert entry["event"] == "node_stopped"
    last = record.timeline()[-1]
    assert last["stopped"] == ["a", "b"] and last["path"] == str(record.path)


def test_flight_yaml_rewrite_is_atomic(tmp_path, monkeypatch):
    record = _open(tmp_path)
    before = (record.path / "flight.yaml").read_text()

    def fail(*args, **kwargs):
        raise OSError("power loss")

    monkeypatch.setattr(layout.os, "replace", fail)
    with pytest.raises(OSError):
        record.update(next="x")
    assert (record.path / "flight.yaml").read_text() == before


def test_close_stale_open_flights_marks_them_cut_off(tmp_path):
    profile_root = tmp_path / "opti_track"
    stale = _open(tmp_path)
    stale.observe("takeoff", at=START + timedelta(seconds=5))
    idle = _open(tmp_path, now=START + timedelta(minutes=1))
    done = _open(tmp_path, now=START + timedelta(minutes=2))
    done.close("cut", START + timedelta(minutes=3))
    current = _open(tmp_path, now=START + timedelta(minutes=4))
    now = START + timedelta(hours=1)

    closed = close_stale_open_flights(profile_root, now, keep=current.id)

    assert closed == [stale.id, idle.id]
    stale_data = _read(stale)
    assert stale_data["cut_off"] is True and "ended_at" not in stale_data and "end_reason" not in stale_data
    assert stale_data["flown"] is True
    assert _read(idle)["flown"] is False
    timeline = stale.timeline()
    assert [event["event"] for event in timeline[-2:]] == ["error", "flight_closed"]
    assert timeline[-1]["reason"] == "power_loss_or_crash"
    assert timeline[-1]["t"] == "2026-12-02T15:02:10.000Z"
    # Idempotent: cut off flights are not closed again.
    assert close_stale_open_flights(profile_root, now, keep=current.id) == []
    spans = {span.id: span for span in layout.list_flights(profile_root)}
    assert spans[stale.id].cut_off and spans[current.id].open
