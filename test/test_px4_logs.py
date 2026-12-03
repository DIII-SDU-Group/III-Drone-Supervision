from datetime import datetime, timezone
import json
import os
import threading
import time

import pytest

from iii_drone_supervision.flight_data.px4_link import Px4Link
from iii_drone_supervision.flight_data.px4_logs import (
    LEDGER_FILE,
    Px4LogDownloader,
    Px4LogEntry,
    assign_flight,
    flight_spans,
)
from px4_fakes import FakeSystem, Flight, wait_until

STATUS_KEYS = {
    "state", "blocking", "file", "flight_id", "size_bytes", "progress", "eta_seconds",
    "pending_count", "last_staged", "last_error", "detail",
}


def utc(text: str) -> datetime:
    return datetime.fromisoformat(text.replace("Z", "+00:00")).astimezone(timezone.utc)


class Rig:
    def __init__(self, tmp_path):
        self.system = FakeSystem()
        self.vehicle = self.system.vehicle
        self.link = Px4Link(
            system_factory=lambda a, p: self.system, backoff_initial_s=0.01, backoff_max_s=0.02
        )
        self.root = tmp_path / "opti_track"
        self.root.mkdir()
        self.gate_open = True
        self.events: list[tuple[str, str | None, dict]] = []
        self.flights: list[Flight] = []
        self.downloader: Px4LogDownloader | None = None

    def flight(self, start: str, end: str | None) -> Flight:
        flight_id = utc(start).strftime("%Y-%m-%d_%H-%M-%SZ")
        path = self.root / flight_id[:10] / flight_id
        path.mkdir(parents=True)
        flight = Flight(flight_id, path, utc(start), utc(end) if end else None)
        self.flights.append(flight)
        return flight

    def start(self, **kwargs) -> Px4LogDownloader:
        self.link.start()
        assert wait_until(lambda: self.link.connected and self.link.telemetry().armed is not None)
        options = dict(
            poll_s=0.01,
            stable_s=0.03,
            drain_quiet_s=0.1,
            drain_stall_s=0.5,
        )
        options.update(kwargs)
        self.downloader = Px4LogDownloader(
            self.link,
            profile_root=lambda: self.root,
            flights=lambda: list(self.flights),
            on_event=lambda name, flight_id, fields: self.events.append((name, flight_id, fields)),
            gate=lambda: self.gate_open,
            **options,
        )
        self.downloader.start()
        return self.downloader

    def status(self) -> dict:
        assert self.downloader is not None
        return self.downloader.status()

    def downloaded_ids(self) -> list[int]:
        return [entry_id for entry_id, _path, _at in self.vehicle.downloads]

    def staged(self, name: str) -> list[str]:
        return sorted(str(p.relative_to(self.root)) for p in self.root.rglob(name))

    def stop(self) -> None:
        if self.downloader is not None:
            self.downloader.stop()
        self.link.stop()


@pytest.fixture
def rig(tmp_path):
    rig = Rig(tmp_path)
    yield rig
    rig.stop()


def test_entries_and_assignment_rules():
    assert Px4LogEntry(3, "2026-12-02T10:40:00Z", 10).file_name == "2026-12-02_10-40-00Z.ulg"
    undated = Px4LogEntry(4, "1970-01-01T00:00:00Z", 99)
    assert undated.when is None
    assert str(undated.relative_path) == "undated/log_id4_99.ulg"

    f1 = Flight("f1", "/f1", utc("2026-12-02T10:00:00Z"), utc("2026-12-02T10:30:00Z"))
    cut_off = Flight("f2", "/f2", "2026-12-02T10:30:00Z", None)
    open_ = Flight("f3", "/f3", "2026-12-02T11:00:00Z", None)
    spans = flight_spans([open_, f1, cut_off])
    assert [s.id for s in spans] == ["f1", "f2", "f3"]
    assert spans[1].end == utc("2026-12-02T11:00:00Z")  # cut off: ends at the next start
    assert spans[2].end is None

    def assign(closed: str):
        # PX4 lists a log with its last-written time: when it was closed.
        span = assign_flight(Px4LogEntry(1, closed, 1), spans)
        return span.id if span else None

    assert assign("2026-12-02T10:10:00Z") == "f1"
    assert assign("2026-12-02T10:45:00Z") == "f2"
    assert assign("2026-12-02T12:00:00Z") == "f3"
    # Closed by the disarm that cut f1 at 10:30:00, a moment after f2 opened.
    assert assign("2026-12-02T10:30:00Z") == "f1"
    assert assign("2026-12-02T10:30:02Z") == "f1"
    # Closed before any flight (e.g. yesterday's last log): unknown, not f1.
    assert assign("2026-12-02T09:55:00Z") is None
    assert assign("2026-12-01T12:58:45Z") is None
    assert assign_flight(undated, spans) is None


def test_newest_first_after_a_cut_then_back_fill(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", "2026-12-02T10:30:00Z")
    f2 = rig.flight("2026-12-02T10:30:00Z", "2026-12-02T11:00:00Z")
    rig.flight("2026-12-02T11:00:00Z", None)
    v = rig.vehicle
    v.add_entry(0, "2026-12-02T09:00:00Z", 5000)   # before any flight -> unknown
    v.add_entry(1, "2026-12-02T10:05:00Z", 6000)   # PX4 boot log, closed in f1 -> f1
    v.add_entry(2, "2026-12-02T10:10:00Z", 7000)   # -> f1
    v.add_entry(3, "2026-12-02T11:00:01Z", 400_000)  # closed at f2's cut -> f2, first
    v.add_entry(4, "1970-01-01T00:00:00Z", 3000)   # undated -> unknown/px4/undated

    # The cut: disarmed, but the link nodes are still stopping.
    rig.gate_open = False
    downloader = rig.start()
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_link_nodes_stop")
    downloader.request_after_cut(f2.id)
    assert wait_until(
        lambda: rig.status()["state"] == "waiting_for_link_nodes_stop" and not rig.status()["blocking"]
    )
    assert rig.downloaded_ids() == []

    rig.gate_open = True
    assert wait_until(lambda: rig.status()["state"] == "downloading", 5, 0.001)
    status = rig.status()
    assert set(status) == STATUS_KEYS
    assert status["blocking"] is True
    assert status["file"] == "2026-12-02_11-00-01Z.ulg"
    assert status["flight_id"] == f2.id
    assert status["size_bytes"] == 400_000

    assert wait_until(lambda: rig.status()["state"] == "idle" and len(rig.vehicle.downloads) == 5, 10)
    assert rig.downloaded_ids() == [3, 2, 1, 0, 4]
    assert rig.status()["blocking"] is False
    assert rig.status()["pending_count"] == 0
    assert rig.staged("2026-12-02_11-00-01Z.ulg") == [f"2026-12-02/{f2.id}/px4/2026-12-02_11-00-01Z.ulg"]
    assert rig.staged("2026-12-02_10-10-00Z.ulg") == [f"2026-12-02/{f1.id}/px4/2026-12-02_10-10-00Z.ulg"]
    assert rig.staged("2026-12-02_10-05-00Z.ulg") == [f"2026-12-02/{f1.id}/px4/2026-12-02_10-05-00Z.ulg"]
    assert rig.staged("2026-12-02_09-00-00Z.ulg") == ["unknown/px4/2026-12-02_09-00-00Z.ulg"]
    assert rig.staged("log_id4_3000.ulg") == ["unknown/px4/undated/log_id4_3000.ulg"]
    assert (rig.root / "unknown/px4/undated/log_id4_3000.ulg").stat().st_size == 3000
    assert not list(rig.root.rglob("*.part*"))

    started = [e for e in rig.events if e[0] == "px4_log_download_started"]
    assert started[0] == (
        "px4_log_download_started", f2.id,
        {"file": "2026-12-02_11-00-01Z.ulg", "size": 400_000, "first": True},
    )
    assert all(e[2]["first"] is False for e in started[1:])
    staged = [e for e in rig.events if e[0] == "px4_log_staged"]
    assert [(e[1], e[2]["file"]) for e in staged] == [
        (f2.id, "2026-12-02_11-00-01Z.ulg"),
        (f1.id, "2026-12-02_10-10-00Z.ulg"),
        (f1.id, "2026-12-02_10-05-00Z.ulg"),
        (None, "2026-12-02_09-00-00Z.ulg"),
        (None, "undated/log_id4_3000.ulg"),
    ]
    last = rig.status()["last_staged"]
    assert last["file"] == "undated/log_id4_3000.ulg" and last["flight_id"] is None
    assert last["size_bytes"] == 3000 and last["at"].endswith("Z")
    ledger = [json.loads(line) for line in (rig.root / LEDGER_FILE).read_text().splitlines()]
    assert len(ledger) == 5


def test_skips_logs_staged_anywhere(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    v = rig.vehicle
    v.add_entry(0, "2026-12-02T09:00:00Z", 5000)
    v.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    v.add_entry(2, "2026-12-02T10:10:00Z", 7000)
    v.add_entry(3, "2026-12-02T10:20:00Z", 8000)
    # Staged elsewhere (another flight's or unknown's px4/), or deleted since (ledger).
    other = rig.root / "2026-11-30" / "2026-11-30_08-00-00Z" / "px4"
    other.mkdir(parents=True)
    (other / "2026-12-02_10-05-00Z.ulg").write_bytes(b"\0" * 6000)
    unknown = rig.root / "unknown" / "px4"
    unknown.mkdir(parents=True)
    (unknown / "2026-12-02_09-00-00Z.ulg").write_bytes(b"\0" * 5000)
    (rig.root / LEDGER_FILE).write_text(json.dumps({"file": "2026-12-02_10-10-00Z.ulg", "size": 7000}) + "\n")
    # A file of the right name but another size is not the same log; a
    # rosbag folder is not a px4/ folder.
    rosbag = f1.path / "rosbag"
    rosbag.mkdir()
    (rosbag / "2026-12-02_10-20-00Z.ulg").write_bytes(b"\0" * 8000)

    rig.start()
    assert wait_until(lambda: len(rig.vehicle.downloads) == 1 and rig.status()["state"] == "idle", 5)
    time.sleep(0.2)
    assert rig.downloaded_ids() == [3]
    assert (f1.path / "px4" / "2026-12-02_10-20-00Z.ulg").stat().st_size == 8000


def test_a_torn_staged_log_is_deleted_and_downloaded_again(rig, monkeypatch):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(3, "2026-12-02T10:20:00Z", 8000)
    # Staged, then a power loss kept the rename but not the data.
    px4 = f1.path / "px4"
    px4.mkdir()
    (px4 / "2026-12-02_10-18-00Z.ulg").write_bytes(b"")
    (rig.root / LEDGER_FILE).write_text(json.dumps(
        {"file": "2026-12-02_10-20-00Z.ulg", "size": 8000, "staged_as": "2026-12-02_10-18-00Z.ulg"}) + "\n")
    synced = []
    real_fsync = os.fsync
    monkeypatch.setattr(os, "fsync", lambda fd: synced.append(os.readlink(f"/proc/self/fd/{fd}")) or real_fsync(fd))

    rig.start()
    assert wait_until(lambda: len(rig.vehicle.downloads) == 1 and rig.status()["state"] == "idle", 5)
    assert rig.downloaded_ids() == [3]
    assert not (px4 / "2026-12-02_10-18-00Z.ulg").exists()
    assert (px4 / "2026-12-02_10-20-00Z.ulg").stat().st_size == 8000
    torn = [e for e in rig.events if e[0] == "px4_log_torn"]
    assert torn == [("px4_log_torn", f1.id, {"file": "2026-12-02_10-18-00Z.ulg", "size": 8000, "found_size": 0})]
    # The data, then the rename, are on the card before the ledger notes the log.
    part = str(px4 / "2026-12-02_10-20-00Z.ulg.part")
    ledger = str(rig.root / LEDGER_FILE)
    assert part in synced and str(px4) in synced and ledger in synced
    assert synced.index(part) < synced.index(str(px4), synced.index(part)) < synced.index(ledger, synced.index(part))


def test_gate_closed_waits_then_resumes(rig):
    rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    rig.vehicle.armed = True
    rig.gate_open = False
    rig.start()
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_disarm")
    rig.vehicle.armed = False
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_link_nodes_stop")
    time.sleep(0.1)
    assert rig.vehicle.list_calls == 0 and rig.vehicle.downloads == []
    rig.gate_open = True
    assert wait_until(lambda: rig.downloaded_ids() == [1] and rig.status()["state"] == "idle")


def test_a_gate_reason_waits_for_the_clock(rig):
    rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    rig.gate_open = "waiting for the onboard clock to synchronize"
    rig.start()
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_clock")
    assert rig.status()["detail"] == "waiting for the onboard clock to synchronize"
    assert rig.status()["blocking"] is False
    time.sleep(0.1)
    assert rig.vehicle.list_calls == 0 and rig.vehicle.downloads == []
    rig.gate_open = True
    assert wait_until(lambda: rig.downloaded_ids() == [1] and rig.status()["state"] == "idle")


def _slow_backfill(rig, size=2_000_000):
    rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", size)
    rig.vehicle.chunk_seconds = 0.003
    rig.start()
    assert wait_until(
        lambda: rig.status()["state"] == "backfilling" and (rig.status()["progress"] or 0) > 0.05, 5, 0.001
    )


def test_arming_cancels_and_drains_before_the_next_download(rig):
    _slow_backfill(rig)
    status = rig.status()
    assert status["blocking"] is False
    assert status["eta_seconds"] is not None and status["eta_seconds"] > 0

    rig.vehicle.armed = True
    rig.gate_open = False
    rig.downloader.cancel("armed")
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_disarm")
    cancelled = list(rig.root.rglob("*.ulg.part.cancelled"))
    assert len(cancelled) == 1
    assert not list(rig.root.rglob("*.ulg.part"))
    failed = [e for e in rig.events if e[0] == "px4_log_download_failed"]
    assert failed and failed[0][2]["cancelled"] is True and "armed" in failed[0][2]["error"]

    # Disarmed again while PX4 still sends the cancelled log: drain first.
    rig.vehicle.armed = False
    rig.gate_open = True
    assert wait_until(lambda: rig.status()["state"] == "draining", 5, 0.001)
    assert len(rig.vehicle.downloads) == 1
    assert wait_until(lambda: len(rig.vehicle.downloads) == 2, 15)
    assert rig.vehicle.background_done, "a second download started while the first was still sent"
    assert rig.vehicle.downloads[1][2] > rig.vehicle.background_done[0]
    assert wait_until(lambda: rig.status()["state"] == "idle" and rig.status()["last_staged"], 15)
    assert not list(rig.root.rglob("*.part*"))
    assert len(list(rig.root.rglob("*.ulg"))) == 1


def test_pause_and_resume_backfill(rig):
    _slow_backfill(rig)
    rig.downloader.pause_backfill("iii system start")
    assert wait_until(
        lambda: rig.status()["state"] in ("idle", "draining") and "paused" in rig.status()["detail"]
        or rig.status()["state"] == "draining",
        5,
    )
    assert wait_until(lambda: rig.status()["state"] == "idle" and "paused" in rig.status()["detail"], 15)
    assert len(rig.vehicle.downloads) == 1
    rig.downloader.resume_backfill()
    assert wait_until(lambda: len(rig.vehicle.downloads) == 2, 5)
    assert wait_until(lambda: rig.status()["last_staged"] is not None, 15)


def test_stale_partial_files_are_removed_at_start(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    px4 = f1.path / "px4"
    px4.mkdir()
    old = px4 / "2026-12-02_10-05-00Z.ulg.part"
    old.write_bytes(b"\0" * 100)
    os.utime(old, (time.time() - 3600, time.time() - 3600))
    recent = rig.root / "unknown" / "px4" / "2026-12-01_10-05-00Z.ulg.part"
    recent.parent.mkdir(parents=True)
    recent.write_bytes(b"\0" * 100)
    rig.gate_open = False
    rig.vehicle.armed = True
    rig.start()
    assert wait_until(lambda: not old.exists())
    # A recent one may still be written by mavsdk_server: watched, then deleted.
    assert wait_until(lambda: not recent.exists())
    assert wait_until(lambda: not list(rig.root.rglob("*.part*")), 3)


def test_a_log_still_being_written_is_not_taken_after_a_cut(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", "2026-12-02T10:30:00Z")
    entry = rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    stop = threading.Event()

    def grow():
        while not stop.is_set():
            entry.size_bytes += 1000
            time.sleep(0.005)

    grower = threading.Thread(target=grow, daemon=True)
    grower.start()
    rig.gate_open = False
    downloader = rig.start(after_cut_stable_checks=3, backfill_stable_checks=1)
    downloader.request_after_cut(f1.id)
    rig.gate_open = True
    try:
        # Four listings for the cut's log, then the back-fill's two.
        assert wait_until(
            lambda: rig.vehicle.list_calls >= 6 and rig.status()["state"] == "idle"
            and not rig.status()["blocking"],
            5,
        )
        assert rig.vehicle.downloads == []
    finally:
        stop.set()
        grower.join()


def test_a_failing_listing_never_keeps_blocking(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", "2026-12-02T10:30:00Z")
    rig.vehicle.fail_list = True
    rig.gate_open = False
    downloader = rig.start(after_cut_attempts=3, after_cut_retry_s=0.05)
    downloader.request_after_cut(f1.id)
    assert rig.status()["blocking"] is True
    rig.gate_open = True
    assert wait_until(lambda: rig.status()["last_error"] is not None and not rig.status()["blocking"], 5)
    assert "LOG_REQUEST_LIST" in rig.status()["last_error"]
    # Retried, then left to the back-fill with an error on the flight's timeline.
    assert rig.vehicle.list_calls >= 3
    errors = [e for e in rig.events if e[0] == "error"]
    assert errors and errors[0][1] == f1.id
    assert "left to the back-fill" in errors[0][2]["detail"]


def test_disabled():
    downloader = Px4LogDownloader(
        None, profile_root=lambda: "/nonexistent", flights=list, gate=lambda: True, enabled=False
    )
    downloader.start()
    downloader.request_after_cut("x")
    status = downloader.status()
    assert set(status) == STATUS_KEYS
    assert status["state"] == "disabled" and status["blocking"] is False


def _ulog(path, start_us, stamps_us, *, sync_at=None):
    import struct

    body = b"ULog\x01\x12\x35\x01" + struct.pack("<Q", start_us)
    for index, stamp in enumerate(stamps_us):
        if sync_at == index:
            body += b"\x08\x00S\x2f\x73\x13\x20\x25\x0c\xbb\x12"
        payload = struct.pack("<H", 7) + struct.pack("<Q", stamp) + b"\x00" * 4  # 'D': msg_id, timestamp, data
        body += struct.pack("<HB", len(payload), 0x44) + payload
    body += struct.pack("<HB", 9 + 5, 0x4C) + b"\x06" + struct.pack("<Q", stamps_us[-1] + 500_000) + b"hello"
    path.write_bytes(body)


def test_a_log_is_named_by_its_creation_time(tmp_path):
    from iii_drone_supervision.flight_data import px4_logs

    log = tmp_path / "a.ulg"
    _ulog(log, 1_000_000, [1_500_000, 30_000_000, 61_000_000], sync_at=1)
    assert px4_logs.ulog_span_seconds(log) == 60.5  # the logging message is the newest
    _ulog(log, 1_000_000, [2_000_000, 11_000_000])  # no sync marker: the whole file is read
    assert px4_logs.ulog_span_seconds(log) == 10.5
    (tmp_path / "b.ulg").write_bytes(b"not a ulog")
    assert px4_logs.ulog_span_seconds(tmp_path / "b.ulg") is None
    entry = px4_logs.Px4LogEntry(5, "2026-12-02T10:12:14Z", 1)
    assert px4_logs.created_name(entry, 1805.078) == "2026-12-02_09-42-08Z.ulg"
    assert px4_logs.created_name(entry, None) == "2026-12-02_10-12-14Z.ulg"  # unreadable: the listed time


def test_logs_staged_under_the_listed_name_get_their_creation_name(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    px4 = f1.path / "px4"
    px4.mkdir()
    legacy = px4 / "2026-12-02_10-20-00Z.ulg"  # PX4's listed (last-written) time
    _ulog(legacy, 1_000_000, [1_500_000, 30_000_000, 61_000_000], sync_at=1)  # runs 60.5 s
    size = legacy.stat().st_size
    # Another legacy log listed at the first one's creation name: renamed first.
    earlier = px4 / "2026-12-02_10-18-59Z.ulg"
    _ulog(earlier, 1_000_000, [1_500_000, 30_000_000, 61_000_000], sync_at=1)
    undated = rig.root / "unknown" / "px4" / "undated"
    undated.mkdir(parents=True)
    (undated / "log_id4_3000.ulg").write_bytes(b"\0" * 3000)
    (rig.root / LEDGER_FILE).write_text(
        json.dumps({"file": "2026-12-02_10-20-00Z.ulg", "size": size}) + "\n"
        + json.dumps({"file": "2026-12-02_10-18-59Z.ulg", "size": size}) + "\n"
        + json.dumps({"file": "undated/log_id4_3000.ulg", "size": 3000}) + "\n")
    rig.vehicle.add_entry(3, "2026-12-02T10:20:00Z", size)
    rig.vehicle.add_entry(2, "2026-12-02T10:18:59Z", size)

    rig.start()
    assert wait_until(lambda: rig.status()["state"] == "idle" and len(rig.events) == 2, 5)
    time.sleep(0.2)

    assert sorted(p.name for p in px4.iterdir()) == ["2026-12-02_10-17-58Z.ulg", "2026-12-02_10-18-59Z.ulg"]
    assert (undated / "log_id4_3000.ulg").exists()
    assert rig.events == [
        ("px4_log_renamed", f1.id, {"file": "2026-12-02_10-17-58Z.ulg", "size": size,
                                    "renamed_from": "2026-12-02_10-18-59Z.ulg"}),
        ("px4_log_renamed", f1.id, {"file": "2026-12-02_10-18-59Z.ulg", "size": size,
                                    "renamed_from": "2026-12-02_10-20-00Z.ulg"}),
    ]
    assert rig.downloaded_ids() == []  # still staged: the ledger knows the new name
    ledger = [json.loads(line) for line in (rig.root / LEDGER_FILE).read_text().splitlines()]
    assert ledger[-1]["staged_as"] == "2026-12-02_10-18-59Z.ulg" and ledger[-1]["flight_id"] == f1.id
    # A second start finds nothing left to rename.
    rig.downloader.stop()
    rig.events.clear()
    rig.start()
    assert wait_until(lambda: rig.status()["state"] == "idle", 5)
    time.sleep(0.2)
    assert [e for e in rig.events if e[0] == "px4_log_renamed"] == []

