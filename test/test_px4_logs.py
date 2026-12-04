from datetime import datetime, timezone
import json
import os
import threading
import time

import pytest

from iii_drone_supervision.flight_data.px4_link import Px4Link
from iii_drone_supervision.flight_data.px4_logs import (
    LEDGER_FILE,
    PX4_LOG_DOWNLOAD_BUSY,
    PX4_LOG_DOWNLOAD_REFUSED,
    Px4LogDownloader,
    Px4LogEntry,
    assign_flight,
    flight_px4_logs,
    flight_spans,
    rotation_risk,
)
from iii_drone_supervision.flight_data.record import FlightRecord
from px4_fakes import FakeSystem, Flight, wait_until

STATUS_KEYS = {
    "state", "blocking", "file", "flight_id", "size_bytes", "progress", "eta_seconds",
    "pending_count", "pending_bytes", "missing_count", "unattributed_count", "request", "sd_card",
    "at_risk", "warning", "last_listed_at", "last_pulled", "last_error", "detail", "arming_lock",
}
# As the flight data controller notes the downloader's events in flight.yaml.
STATES = {
    "px4_log_listed": "on_px4", "px4_log_missing": "missing", "px4_log_download_started": "downloading",
    "px4_log_pulled": "pulled", "px4_log_download_failed": "on_px4",
}


def utc(text: str) -> datetime:
    return datetime.fromisoformat(text.replace("Z", "+00:00")).astimezone(timezone.utc)


class FakeArmingLock:
    def __init__(self):
        self.refusal = None
        self.engaged = False
        self.calls = []

    def engage(self):
        self.calls.append("engage")
        if self.refusal:
            return self.refusal
        self.engaged = True
        return None

    def held(self):
        return None if self.engaged else "not engaged"

    def release(self, *, wait=True):
        self.calls.append("release")
        self.engaged = False

    def status(self):
        return {"engaged": self.engaged, "acknowledged": self.engaged, "detail": "fake"}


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
        self.refusal = None
        self.lock = FakeArmingLock()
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

    def on_event(self, name, flight_id, fields):
        self.events.append((name, flight_id, fields))
        flight = next((f for f in self.flights if f.id == flight_id), None)
        if flight is None:
            return
        record = FlightRecord.attach(flight.path)
        if name == "px4_log_torn":
            record.set_px4_log(fields["listed_as"], fields["size"], "on_px4", replaces=fields["file"])
        elif name in STATES:
            extra = {"listed": fields["listed"]} if fields.get("listed") else {}
            record.set_px4_log(fields["file"], fields["size"], STATES[name], replaces=fields.get("downloaded_as"),
                               **extra)

    def start(self, **kwargs) -> Px4LogDownloader:
        self.link.start()
        assert wait_until(lambda: self.link.connected and self.link.telemetry().armed is not None)
        options = dict(
            poll_s=0.01,
            stable_s=0.03,
            drain_quiet_s=0.1,
            drain_stall_s=0.5,
            sd_card=None,
            listing_retry_s=(0.05, 0.05, 0.05, 0.05),
        )
        options.update(kwargs)
        self.downloader = Px4LogDownloader(
            self.link,
            profile_root=lambda: self.root,
            flights=lambda: list(self.flights),
            on_event=self.on_event,
            gate=lambda: self.gate_open,
            vehicle_refusal=lambda: self.refusal,
            arming_lock=self.lock,
            **options,
        )
        self.downloader.start()
        return self.downloader

    def status(self) -> dict:
        assert self.downloader is not None
        return self.downloader.status()

    def listed(self) -> bool:
        return self.status()["state"] == "idle" and self.status()["last_listed_at"] is not None

    def downloaded_ids(self) -> list[int]:
        return [entry_id for entry_id, _path, _at in self.vehicle.downloads]

    def pulled(self, name: str) -> list[str]:
        return sorted(str(p.relative_to(self.root)) for p in self.root.rglob(name))

    def logs(self, flight: Flight) -> list[dict]:
        return flight_px4_logs(flight.path)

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


def _three_flights(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", "2026-12-02T10:30:00Z")
    f2 = rig.flight("2026-12-02T10:30:00Z", "2026-12-02T11:00:00Z")
    f3 = rig.flight("2026-12-02T11:00:00Z", None)
    v = rig.vehicle
    v.add_entry(0, "2026-12-02T09:00:00Z", 5000)   # before any flight: unattributed
    v.add_entry(1, "2026-12-02T10:05:00Z", 6000)   # PX4 boot log, closed in f1
    v.add_entry(2, "2026-12-02T10:10:00Z", 7000)   # f1
    v.add_entry(3, "2026-12-02T11:00:01Z", 400_000)  # closed at f2's cut: f2
    v.add_entry(4, "1970-01-01T00:00:00Z", 3000)   # undated: unattributed
    return f1, f2, f3


def test_a_cut_only_lists_the_logs_into_their_flights(rig):
    f1, f2, f3 = _three_flights(rig)
    rig.start()
    assert wait_until(rig.listed, 5)
    status = rig.status()
    assert set(status) == STATUS_KEYS
    assert rig.vehicle.downloads == []
    assert status["blocking"] is False
    assert status["pending_count"] == 3 and status["pending_bytes"] == 413_000
    assert status["unattributed_count"] == 2 and status["missing_count"] == 0
    assert [(e[1], e[2]["file"]) for e in rig.events if e[0] == "px4_log_listed"] == [
        (f1.id, "2026-12-02_10-05-00Z.ulg"), (f1.id, "2026-12-02_10-10-00Z.ulg"), (f2.id, "2026-12-02_11-00-01Z.ulg"),
    ]
    assert rig.logs(f2) == [{"file": "2026-12-02_11-00-01Z.ulg", "size": 400_000, "state": "on_px4",
                             "listed": "2026-12-02T11:00:01Z"}]
    assert rig.logs(f3) == []

    # The next cut lists again: known logs are not noted twice.
    rig.events.clear()
    calls = rig.vehicle.list_calls
    rig.downloader.request_listing("flight f3 ended")
    assert wait_until(lambda: rig.vehicle.list_calls >= calls + 2 and rig.listed(), 5)
    assert [e for e in rig.events if e[0] == "px4_log_listed"] == []
    assert rig.vehicle.downloads == []


def test_a_download_request_pulls_the_flights_logs_under_the_arming_lock(rig):
    f1, f2, _ = _three_flights(rig)
    downloader = rig.start()
    assert wait_until(rig.listed, 5)

    reply = downloader.request_download([f1.id])
    assert reply["ok"] is True and reply["request"]["flights"] == [f1.id]
    assert wait_until(lambda: rig.status()["request"]["state"] == "done", 10)
    request = rig.status()["request"]
    assert request["total"] == 2 and request["done"] == 2
    assert [item["state"] for item in request["files"]] == ["pulled", "pulled"]
    assert rig.downloaded_ids() == [1, 2]
    # Released before the request reported done: a client that sees it done may arm at once.
    assert rig.lock.calls[:2] == ["engage", "release"]
    assert wait_until(lambda: not rig.status()["blocking"])
    assert rig.pulled("2026-12-02_10-10-00Z.ulg") == [f"2026-12-02/{f1.id}/px4/2026-12-02_10-10-00Z.ulg"]
    assert [entry["state"] for entry in rig.logs(f1)] == ["pulled", "pulled"]
    assert rig.logs(f2)[0]["state"] == "on_px4"
    assert rig.status()["pending_count"] == 1
    last = rig.status()["last_pulled"]
    assert last["flight_id"] == f1.id and last["at"].endswith("Z")
    ledger = [json.loads(line) for line in (rig.root / LEDGER_FILE).read_text().splitlines()]
    assert [row["file"] for row in ledger] == ["2026-12-02_10-05-00Z.ulg", "2026-12-02_10-10-00Z.ulg"]
    assert not list(rig.root.rglob("*.part*"))

    # Nothing left on PX4 for f1.
    reply = downloader.request_download([f1.id])
    assert wait_until(lambda: rig.status()["request"]["state"] == "done" and rig.status()["request"]["id"]
                      == reply["request"]["id"], 5)
    assert rig.status()["request"]["total"] == 0 and rig.downloaded_ids() == [1, 2]


def test_a_download_is_refused_unless_disarmed_and_landed(rig):
    f1, _, _ = _three_flights(rig)
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    rig.refusal = "the aircraft is armed"
    reply = downloader.request_download([f1.id])
    assert reply == {"ok": False, "code": PX4_LOG_DOWNLOAD_REFUSED, "error": "the aircraft is armed"}
    rig.refusal = None
    rig.gate_open = "waiting for the onboard clock to synchronize"
    assert downloader.request_download([f1.id])["error"] == "waiting for the onboard clock to synchronize"
    assert rig.vehicle.downloads == [] and rig.lock.calls == []


def test_without_the_arming_check_confirming_nothing_is_downloaded(rig):
    f1, _, _ = _three_flights(rig)
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    rig.lock.refusal = "III's PX4 arming check did not confirm"
    assert downloader.request_download([f1.id])["ok"] is True
    assert wait_until(lambda: rig.status()["request"]["state"] == "failed", 5)
    assert "did not confirm" in rig.status()["request"]["error"]
    assert rig.status()["request"]["refused"] is True
    assert rig.vehicle.downloads == []
    assert rig.status()["blocking"] is False
    assert [entry["state"] for entry in rig.logs(f1)] == ["on_px4", "on_px4"]


def test_a_second_request_waits_for_the_running_one(rig):
    f1, f2, _ = _three_flights(rig)
    rig.vehicle.chunk_seconds = 0.003
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    first = downloader.request_download([f2.id])
    assert first["ok"] is True
    again = downloader.request_download([f2.id])
    assert again["ok"] is True and again["request"]["id"] == first["request"]["id"]
    other = downloader.request_download([f1.id])
    assert other["ok"] is False and other["code"] == PX4_LOG_DOWNLOAD_BUSY
    assert wait_until(lambda: rig.status()["request"]["state"] == "done", 15)


def test_a_log_that_vanished_from_px4_is_missing(rig):
    f1, _, _ = _three_flights(rig)
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    # PX4 rotated its oldest logs away at a boot.
    rig.vehicle.entries = [e for e in rig.vehicle.entries if e.id != 1]
    downloader.request_listing("the PX4 link connected")
    assert wait_until(lambda: any(e[0] == "px4_log_missing" for e in rig.events) and rig.listed(), 5)
    assert [entry["state"] for entry in rig.logs(f1)] == ["missing", "on_px4"]
    assert rig.status()["missing_count"] == 1 and rig.status()["pending_count"] == 2
    reply = downloader.request_download([f1.id])
    assert wait_until(lambda: rig.status()["request"]["state"] == "done", 5)
    assert reply["ok"] and rig.downloaded_ids() == [2]


def test_a_torn_pulled_log_is_deleted_and_pulled_again(rig, monkeypatch):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(3, "2026-12-02T10:20:00Z", 8000)
    # Pulled, then a power loss kept the rename but not the data.
    px4 = f1.path / "px4"
    px4.mkdir()
    (px4 / "2026-12-02_10-18-00Z.ulg").write_bytes(b"")
    FlightRecord.attach(f1.path).set_px4_log("2026-12-02_10-18-00Z.ulg", 8000, "pulled")
    (rig.root / LEDGER_FILE).write_text(json.dumps(
        {"file": "2026-12-02_10-20-00Z.ulg", "size": 8000, "staged_as": "2026-12-02_10-18-00Z.ulg"}) + "\n")
    synced = []
    real_fsync = os.fsync
    monkeypatch.setattr(os, "fsync", lambda fd: synced.append(os.readlink(f"/proc/self/fd/{fd}")) or real_fsync(fd))

    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    assert not (px4 / "2026-12-02_10-18-00Z.ulg").exists()
    torn = [e for e in rig.events if e[0] == "px4_log_torn"]
    assert torn == [("px4_log_torn", f1.id, {"file": "2026-12-02_10-18-00Z.ulg", "size": 8000, "found_size": 0,
                                             "listed_as": "2026-12-02_10-20-00Z.ulg",
                                             "listed": "2026-12-02T10:20:00Z"})]
    assert rig.logs(f1) == [{"file": "2026-12-02_10-20-00Z.ulg", "size": 8000, "state": "on_px4"}]
    assert rig.vehicle.downloads == []

    synced.clear()
    downloader.request_download([f1.id])
    assert wait_until(lambda: rig.status()["request"]["state"] == "done", 5)
    assert rig.downloaded_ids() == [3]
    assert (px4 / "2026-12-02_10-20-00Z.ulg").stat().st_size == 8000
    # The data, then the rename, are on the card before the ledger notes the log.
    part = str(px4 / "2026-12-02_10-20-00Z.ulg.part")
    ledger = str(rig.root / LEDGER_FILE)
    assert part in synced and str(px4) in synced and ledger in synced
    assert synced.index(part) < synced.index(str(px4), synced.index(part)) < synced.index(ledger, synced.index(part))
    # A later start does not find it torn again.
    rig.downloader.stop()
    rig.events.clear()
    rig.start()
    assert wait_until(rig.listed, 5)
    assert [e for e in rig.events if e[0] in ("px4_log_torn", "px4_log_listed")] == []


def test_listing_waits_for_disarm_and_the_clock(rig):
    rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    rig.gate_open = "waiting for the onboard clock to synchronize"
    rig.start()
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_clock")
    assert rig.status()["detail"] == "waiting for the onboard clock to synchronize"
    rig.gate_open = False
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_disarm")
    time.sleep(0.1)
    assert rig.vehicle.list_calls == 0
    rig.gate_open = True
    assert wait_until(lambda: rig.listed() and rig.status()["pending_count"] == 1, 5)
    assert rig.vehicle.downloads == []


def test_arming_cancels_the_download_and_drains_under_the_lock(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 2_000_000)
    rig.vehicle.add_entry(2, "2026-12-02T10:09:00Z", 6000)
    rig.vehicle.chunk_seconds = 0.003
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    downloader.request_download([f1.id])
    assert wait_until(lambda: rig.status()["state"] == "downloading" and (rig.status()["progress"] or 0) > 0.05,
                      5, 0.001)
    status = rig.status()
    assert status["blocking"] is True and status["file"] == "2026-12-02_10-05-00Z.ulg"
    assert status["eta_seconds"] is not None and status["eta_seconds"] > 0

    # Armed all the same (the arming check was gone): cancelled, never the link restarted.
    rig.vehicle.armed = True
    rig.gate_open = False
    downloader.cancel("armed")
    assert wait_until(lambda: rig.status()["request"]["state"] == "failed", 5)
    assert "armed" in rig.status()["request"]["error"]
    assert len(list(rig.root.rglob("*.ulg.part.cancelled"))) == 1
    failed = [e for e in rig.events if e[0] == "px4_log_download_failed"]
    assert failed and failed[0][2]["cancelled"] is True
    assert rig.logs(f1)[0]["state"] == "on_px4"
    # PX4 still sends the cancelled log: draining, still blocking, the lock held.
    rig.vehicle.armed = False
    rig.gate_open = True
    assert wait_until(lambda: rig.status()["state"] == "draining", 5, 0.001)
    assert rig.status()["blocking"] is True and rig.lock.engaged
    assert wait_until(lambda: rig.vehicle.background_done and rig.status()["state"] == "idle", 15)
    assert wait_until(lambda: not rig.status()["blocking"] and not rig.lock.engaged, 5)
    assert not list(rig.root.rglob("*.part*"))
    assert len(rig.vehicle.downloads) == 1  # nothing downloaded again by itself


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


def test_a_log_still_being_written_is_not_listed(rig):
    rig.flight("2026-12-02T10:00:00Z", "2026-12-02T10:30:00Z")
    entry = rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    stop = threading.Event()

    def grow():
        while not stop.is_set():
            entry.size_bytes += 1000
            time.sleep(0.005)

    grower = threading.Thread(target=grow, daemon=True)
    grower.start()
    try:
        rig.start(stable_checks=3)
        assert wait_until(lambda: rig.vehicle.list_calls >= 4 and rig.listed(), 5)
        assert [e for e in rig.events if e[0] == "px4_log_listed"] == []
    finally:
        stop.set()
        grower.join()


def test_a_failing_listing_never_blocks(rig):
    rig.flight("2026-12-02T10:00:00Z", "2026-12-02T10:30:00Z")
    rig.vehicle.fail_list = True
    rig.start()
    assert wait_until(lambda: rig.status()["last_error"] is not None, 5)
    assert "LOG_REQUEST_LIST" in rig.status()["last_error"]
    assert rig.status()["blocking"] is False


def _outcomes(rig, name="px4_log_listing"):
    return [fields for event, flight_id, fields in rig.events if event == name and flight_id is None]


def test_a_failed_listing_is_tried_again_until_it_succeeds(rig):
    # Right after a PX4 reboot its logger and SD card may not answer yet.
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    rig.vehicle.fail_list_times = 2
    rig.start()
    assert wait_until(lambda: _outcomes(rig), 5)
    assert _outcomes(rig) == [{"reason": "start", "result": "listed", "tries": 3, "logs": 1, "new": 1}]
    assert [(e[1], e[2]["file"]) for e in rig.events if e[0] == "px4_log_listed"] == [
        (f1.id, "2026-12-02_10-05-00Z.ulg")
    ]
    assert rig.logs(f1)[0]["state"] == "on_px4"
    assert rig.status()["last_error"] is None and rig.status()["pending_count"] == 1
    calls = rig.vehicle.list_calls
    time.sleep(0.3)
    assert rig.vehicle.list_calls == calls  # nothing more once listed


def test_a_listing_that_keeps_failing_is_one_error_without_a_busy_loop(rig):
    rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.fail_list = True
    rig.start()
    assert wait_until(lambda: _outcomes(rig), 5)
    assert rig.vehicle.list_calls == 5
    [failed] = _outcomes(rig)
    assert failed["result"] == "failed" and failed["tries"] == 5 and failed["reason"] == "start"
    assert "LOG_REQUEST_LIST timed out" in failed["error"]
    assert "after 5 tries" in rig.status()["last_error"]
    assert "failed after 5 tries" in rig.status()["detail"]
    time.sleep(0.4)
    assert rig.vehicle.list_calls == 5 and len(_outcomes(rig)) == 1
    # The next cut starts afresh.
    rig.vehicle.fail_list = False
    rig.downloader.request_listing("flight f1 ended")
    assert wait_until(lambda: len(_outcomes(rig)) == 2, 5)
    assert _outcomes(rig)[1]["result"] == "listed" and _outcomes(rig)[1]["tries"] == 1


def test_no_listing_is_tried_again_while_armed(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    rig.vehicle.fail_list_times = 1
    rig.start(listing_retry_s=(0.2, 0.2, 0.2, 0.2))
    assert wait_until(lambda: rig.vehicle.list_calls == 1, 5, 0.001)
    rig.vehicle.armed = True
    rig.gate_open = False
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_disarm")
    time.sleep(0.6)
    assert rig.vehicle.list_calls == 1 and _outcomes(rig) == []
    # Disarmed again: the tries go on where they were.
    rig.vehicle.armed = False
    rig.gate_open = True
    assert wait_until(lambda: _outcomes(rig), 5)
    assert _outcomes(rig) == [{"reason": "start", "result": "listed", "tries": 2, "logs": 1, "new": 1}]
    assert rig.logs(f1)[0]["state"] == "on_px4"


def test_the_listing_when_the_link_returns_is_tried_again(rig):
    f1 = rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    downloader = rig.start()
    assert wait_until(lambda: _outcomes(rig), 5)
    assert downloader.list_unless_listed("the flight controller rebooted") is False  # listed on this connection

    # PX4 reboots: a new boot log, and its logger answers only after a while.
    rig.vehicle.fail_list_times = 2
    rig.vehicle.connected = False
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_link")
    rig.vehicle.add_entry(2, "2026-12-02T10:20:00Z", 7000)
    rig.vehicle.connected = True
    assert wait_until(lambda: len(_outcomes(rig)) == 2, 5)
    assert _outcomes(rig)[1] == {"reason": "the PX4 link connected", "result": "listed", "tries": 3,
                                 "logs": 2, "new": 1}
    assert [entry["file"] for entry in rig.logs(f1)] == ["2026-12-02_10-05-00Z.ulg", "2026-12-02_10-20-00Z.ulg"]
    assert downloader.list_unless_listed("the flight controller rebooted") is False

    # Once more, and every try fails: after the reboot it is listed afresh.
    rig.vehicle.fail_list = True
    rig.vehicle.connected = False
    assert wait_until(lambda: rig.status()["state"] == "waiting_for_link")
    rig.vehicle.connected = True
    assert wait_until(lambda: len(_outcomes(rig)) == 3, 5)
    assert _outcomes(rig)[2]["result"] == "failed"
    rig.vehicle.fail_list = False
    assert downloader.list_unless_listed("the flight controller rebooted") is True
    assert wait_until(lambda: len(_outcomes(rig)) == 4, 5)
    assert _outcomes(rig)[3] == {"reason": "the flight controller rebooted", "result": "listed", "tries": 1,
                                 "logs": 2, "new": 0}


def test_a_failed_sd_card_read_is_tried_again_without_listing_again(rig):
    rig.flight("2026-12-02T10:00:00Z", None)
    rig.vehicle.add_entry(1, "2026-12-02T10:05:00Z", 6000)
    reads = []

    async def sd_card(system):
        reads.append(time.monotonic())
        if len(reads) <= 2:
            return {"dirs_max": None, "free_bytes": None, "total_bytes": None, "error": "PX4 reports no SD card"}
        return {"dirs_max": 0, "free_bytes": 10**9, "total_bytes": 2 * 10**9, "error": None}

    rig.start(sd_card=sd_card)
    assert wait_until(lambda: _outcomes(rig, "px4_sd_card"), 5)
    assert _outcomes(rig) == [{"reason": "start", "result": "listed", "tries": 1, "logs": 1, "new": 1,
                               "sd_card_error": "PX4 reports no SD card"}]
    assert _outcomes(rig, "px4_sd_card") == [{"reason": "start", "result": "read", "tries": 3}]
    sd = rig.status()["sd_card"]
    assert sd["error"] is None and sd["free_bytes"] == 10**9 and sd["log_count"] == 1
    calls = rig.vehicle.list_calls
    time.sleep(0.3)
    assert len(reads) == 3 and rig.vehicle.list_calls == calls


def test_disabled():
    downloader = Px4LogDownloader(
        None, profile_root=lambda: "/nonexistent", flights=list, gate=lambda: True, enabled=False
    )
    downloader.start()
    downloader.request_listing("x")
    status = downloader.status()
    assert set(status) == STATUS_KEYS
    assert status["state"] == "disabled" and status["blocking"] is False
    assert downloader.request_download(["x"])["code"] == PX4_LOG_DOWNLOAD_REFUSED


def test_rotation_risk_names_the_logs_px4_may_delete():
    listed = [Px4LogEntry(1, "2026-12-01T10:00:00Z", 100_000_000), Px4LogEntry(2, "2026-12-02T10:00:00Z", 50_000_000),
              Px4LogEntry(3, "2026-12-03T10:00:00Z", 10_000_000)]
    waiting = [("f1", {"file": "2026-12-01_10-00-00Z.ulg", "size": 100_000_000, "listed": "2026-12-01T10:00:00Z"}),
               ("f3", {"file": "2026-12-03_10-00-00Z.ulg", "size": 10_000_000})]
    # No limit and plenty of room: nothing at risk.
    assert rotation_risk(listed, waiting, dirs_max=0, free_bytes=10_000_000_000, total_bytes=32_000_000_000) == ([], None)
    # Three day folders, three kept: a new day's folder pushes the oldest out.
    at_risk, warning = rotation_risk(listed, waiting, dirs_max=3, free_bytes=None, total_bytes=None)
    assert at_risk == [{"flight_id": "f1", "file": "2026-12-01_10-00-00Z.ulg", "size": 100_000_000}]
    assert "SDLOG_DIRS_MAX is 3" in warning and "f1" in warning and "pull --all" in warning
    # Short of PX4's 300 MB free with the next flight: the oldest folders go first.
    at_risk, warning = rotation_risk(listed, waiting, dirs_max=0, free_bytes=320_000_000, total_bytes=32_000_000_000)
    assert [item["flight_id"] for item in at_risk] == ["f1"] and "320 MB free" in warning
    at_risk, _ = rotation_risk(listed, waiting, dirs_max=0, free_bytes=100_000_000, total_bytes=32_000_000_000)
    assert [item["flight_id"] for item in at_risk] == ["f1", "f3"]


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


def test_logs_pulled_under_the_listed_name_get_their_creation_name(rig):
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
    assert wait_until(lambda: rig.status()["state"] == "idle" and rig.status()["last_listed_at"], 5)

    assert sorted(p.name for p in px4.iterdir()) == ["2026-12-02_10-17-58Z.ulg", "2026-12-02_10-18-59Z.ulg"]
    assert (undated / "log_id4_3000.ulg").exists()
    assert [e for e in rig.events if e[0] != "px4_log_listing"] == [
        ("px4_log_renamed", f1.id, {"file": "2026-12-02_10-17-58Z.ulg", "size": size,
                                    "renamed_from": "2026-12-02_10-18-59Z.ulg"}),
        ("px4_log_renamed", f1.id, {"file": "2026-12-02_10-18-59Z.ulg", "size": size,
                                    "renamed_from": "2026-12-02_10-20-00Z.ulg"}),
    ]
    assert rig.downloaded_ids() == []  # still pulled: the ledger knows the new name
    ledger = [json.loads(line) for line in (rig.root / LEDGER_FILE).read_text().splitlines()]
    assert ledger[-1]["staged_as"] == "2026-12-02_10-18-59Z.ulg" and ledger[-1]["flight_id"] == f1.id
    # A second start finds nothing left to rename.
    rig.downloader.stop()
    rig.events.clear()
    rig.start()
    assert wait_until(lambda: rig.status()["state"] == "idle" and rig.status()["last_listed_at"], 5)
    assert [e for e in rig.events if e[0] == "px4_log_renamed"] == []



def test_a_request_the_vehicle_stops_before_any_log_is_a_refusal(rig):
    # Armed a moment after the request was accepted (the link's telemetry lags ROS).
    f1, _, _ = _three_flights(rig)
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    original = rig.lock.engage

    def engage_then_arm():
        result = original()
        rig.refusal = "the aircraft is armed"
        return result

    rig.lock.engage = engage_then_arm
    assert downloader.request_download([f1.id])["ok"] is True
    assert wait_until(lambda: rig.status()["request"]["state"] == "failed", 5)
    request = rig.status()["request"]
    assert request["refused"] is True and "armed" in request["error"]
    assert rig.vehicle.downloads == []
    assert [entry["state"] for entry in rig.logs(f1)] == ["on_px4", "on_px4"]


def test_a_completed_request_is_not_a_refusal(rig):
    f1, _, _ = _three_flights(rig)
    downloader = rig.start()
    assert wait_until(rig.listed, 5)
    assert downloader.request_download([f1.id])["ok"] is True
    assert wait_until(lambda: rig.status()["request"]["state"] == "done", 10)
    assert rig.status()["request"]["refused"] is False


def test_a_request_cancelled_by_arming_before_any_log_is_a_refusal(rig):
    f1, _, _ = _three_flights(rig)
    # The listing waits stable_s between its two reads: arming comes meanwhile.
    downloader = rig.start(stable_s=0.5)
    assert wait_until(rig.listed, 10)
    assert downloader.request_download([f1.id])["ok"] is True
    time.sleep(0.1)
    downloader.cancel("armed")
    assert wait_until(lambda: rig.status()["request"]["state"] == "failed", 5)
    request = rig.status()["request"]
    assert request["refused"] is True and "armed" in request["error"]
    assert rig.vehicle.downloads == []
