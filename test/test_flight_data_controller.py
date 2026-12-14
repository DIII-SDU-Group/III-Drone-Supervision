"""The system daemon's flight data module end to end, with fakes for PX4,
ROS, the recorder and the journal (docs/flight-data.md)."""

from __future__ import annotations

import asyncio
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from iii_drone_supervision.flight_data import layout, retention
from iii_drone_supervision.flight_data.controller import (
    PX4_LOG_DOWNLOAD_IN_PROGRESS,
    FlightDataController,
    px4_log_download_message,
)
from iii_drone_supervision.flight_data.px4_link import Px4Telemetry
from iii_drone_supervision.flight_data.record import FlightRecord, read_timeline
from iii_drone_supervision.flight_data.recorder import RecorderEvent, next_free_bag_dir
from iii_drone_supervision.flight_data.ros_inputs import RosInputSnapshot
from iii_drone_supervision.system_daemon import _handle_request


START = datetime(2026, 12, 2, 14, 2, 10, tzinfo=timezone.utc)


class Clock:
    def __init__(self):
        self.now = START
        self.mono = 1000.0

    def advance(self, seconds: float) -> None:
        self.now += timedelta(seconds=seconds)
        self.mono += seconds


class FakeLink:
    def __init__(self):
        self.connected = True
        self.armed = False
        self.in_air = False
        self.started = self.stopped = False

    def telemetry(self):
        return Px4Telemetry(connected=self.connected, armed=self.armed, in_air=self.in_air,
                            landed_state="IN_AIR" if self.in_air else "ON_GROUND")

    def status(self):
        return {"connected": self.connected, "armed": self.armed, "in_air": self.in_air,
                "landed_state": "ON_GROUND", "last_error": None}

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


class FakeDownloader:
    def __init__(self, link, *, profile_root, flights, on_event, gate, vehicle_refusal, arming_lock):
        self.link = link
        self.profile_root = profile_root
        self.flights = flights
        self.on_event = on_event
        self.gate = gate
        self.vehicle_refusal = vehicle_refusal
        self.arming_lock = arming_lock
        self.calls = []
        self.state = {"state": "idle", "blocking": False, "file": None, "progress": None,
                      "size_bytes": None, "eta_seconds": None, "detail": "idle"}

    def start(self):
        self.calls.append(("start",))

    def stop(self):
        self.calls.append(("stop",))

    def status(self):
        return dict(self.state)

    def request_listing(self, reason="cut"):
        self.calls.append(("request_listing", reason))

    def list_unless_listed(self, reason):
        self.calls.append(("list_unless_listed", reason))
        return True

    def request_download(self, flight_ids, px4_logs=None, *, list_logs=False):
        if px4_logs is None and not list_logs:
            self.calls.append(("request_download", list(flight_ids)))
        else:
            self.calls.append(("request_download", list(flight_ids), px4_logs, list_logs))
        return {"ok": True, "request": {"id": "1", "flights": list(flight_ids), "state": "queued"}}

    def cancel(self, reason="armed"):
        self.calls.append(("cancel", reason))


class FakeKeeper:
    def __init__(self, link, profile, *, on_event):
        self.profile = profile
        self.on_event = on_event
        self.started = self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


class FakeRecorder:
    def __init__(self, manifest):
        self.manifest = manifest
        self.calls = []
        self.active: Path | None = None
        self.pending: list[RecorderEvent] = []

    @staticmethod
    def _record_into(bag_dir):
        bag_dir.mkdir(parents=True, exist_ok=True)
        (bag_dir / f"{bag_dir.name}_0.mcap").write_bytes(b"\0" * 1234)

    def start(self, bag_dir, output_log):
        self.calls.append(("start", Path(bag_dir), Path(output_log)))
        self.active = next_free_bag_dir(Path(bag_dir))  # as BagRecorder
        self._record_into(self.active)
        return [RecorderEvent("recording_started", self.active, {"bag": self.active.name})]

    def split(self, bag_dir, output_log):
        # As BagRecorder: the closed file into the old flight's folder, the
        # recording continues into the new one (one recorder per boot).
        self.calls.append(("split", Path(bag_dir), Path(output_log)))
        old = self.active
        if not any(old.glob("*.mcap")):
            self._record_into(old)  # the closed file moved in
        self.active = next_free_bag_dir(Path(bag_dir))
        self.active.mkdir(parents=True)  # claimed; its files arrive at the next split or stop
        return [
            RecorderEvent("recording_stopped", old, {"bag": old.name, "recording": "R", "files": [f"{old.name}_0.mcap"],
                                                     "split": True}),
            RecorderEvent("recording_started", self.active, {"bag": self.active.name, "recording": "R", "split": True}),
        ]

    def retarget(self, bag_dir, output_log):
        self.calls.append(("retarget", Path(bag_dir), Path(output_log)))
        if self.active is not None:
            self.active = Path(bag_dir)

    def hold(self):
        self.calls.append(("hold",))

    def stop(self, timeout_s=None):
        self.calls.append(("stop",))
        events, self.pending = self.pending, []
        if self.active is not None:
            if not any(self.active.glob("*.mcap")):
                self._record_into(self.active)
            events.append(RecorderEvent("recording_stopped", self.active,
                                        {"bag": self.active.name, "recording": "R",
                                         "files": [f"{self.active.name}_0.mcap"]}))
            self.active = None
        return events

    def poll(self):
        events, self.pending = self.pending, []
        return events

    def status(self):
        return {"active": self.active is not None, "pid": 4242 if self.active else None,
                "bag_dir": str(self.active) if self.active else None, "size_bytes": 1234,
                "topic_count": 7, "started_at": "2026-12-02T14:02:10Z", "error": None,
                "restart_in_s": None}


class FakeInputs:
    def __init__(self):
        self.value = RosInputSnapshot()
        self.started = self.stopped = False

    def set(self, **fields):
        current = self.value.__dict__.copy()
        current.update(fields)
        self.value = RosInputSnapshot(**current)

    def snapshot(self):
        return self.value

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


class FakeJournal:
    def __init__(self):
        self.copies = []

    def copy_into(self, logs_dir, since):
        self.copies.append((Path(logs_dir), since))


class Harness:
    def __init__(self, tmp_path, *, profile="real", recorder_factory=None, clock_settled=True, boot_id="boot-1",
                 **extra):
        self.clock = Clock()
        self.clock_settled = clock_settled
        self.boot_id = boot_id
        self.link = FakeLink()
        self.inputs = FakeInputs()
        self.journal = FakeJournal()
        self.recorders = []
        self.downloaders = []
        self.reindexed = []
        self.free = 100_000_000_000
        environ = {}
        if profile:
            environ["III_SYSTEM_PROFILE"] = profile

        def make_recorder(manifest):
            recorder = FakeRecorder(manifest)
            self.recorders.append(recorder)
            return recorder

        def make_downloader(link, **kwargs):
            downloader = FakeDownloader(link, **kwargs)
            self.downloaders.append(downloader)
            return downloader

        self.root = tmp_path / "flight-data"
        self.controller = FlightDataController(
            root=self.root,
            environ=environ,
            link=self.link,
            clock_keeper_factory=FakeKeeper,
            downloader_factory=make_downloader,
            recorder_factory=recorder_factory or make_recorder,
            manifest_loader=lambda name: (SimpleNamespace(profile=name), None),
            ros_inputs=self.inputs,
            journal=self.journal,
            fallback_logs_dir=tmp_path / "runtime" / "logs",
            now=lambda: self.clock.now,
            monotonic=lambda: self.clock.mono,
            source=lambda: "v1-test",
            software=lambda: {"source": "deploy_stamp", "summary": "v1-test"},
            runtime_events=SimpleNamespace(copy_into=lambda record: 0),
            host="iii",
            reindex=lambda bag: self.reindexed.append(Path(bag)) or True,
            disk_usage=lambda _path: SimpleNamespace(free=self.free),
            threads=False,
            spawn=lambda target, *args: target(*args),
            clock_state=lambda: SimpleNamespace(
                applicable=True, settled=self.clock_settled,
                detail="synchronized to ntp" if self.clock_settled else "chrony is not synchronized (Not synchronised)",
            ),
            boot_id=lambda: self.boot_id,
            **extra,
        )

    @property
    def recorder(self) -> FakeRecorder:
        return self.recorders[-1]

    @property
    def downloader(self) -> FakeDownloader:
        return self.downloaders[-1]

    def step(self, seconds: float = 0.2, **telemetry) -> None:
        for name, value in telemetry.items():
            setattr(self.link, name, value)
        self.clock.advance(seconds)
        self.controller.tick()

    def record(self) -> FlightRecord:
        return self.controller._record

    def flights(self, profile="real"):
        return layout.list_flights(layout.profile_root(profile, self.root))


# What every flight notes at its open (tested on their own below); the cut
# tests compare the rest.
RECORD_EVENTS = frozenset({"processes_running"})


def events(path: Path, *, all_events: bool = False) -> list[str]:
    return [event["event"] for event in read_timeline(Path(path) / layout.TIMELINE_FILE)
            if all_events or event["event"] not in RECORD_EVENTS]


def flight_yaml(path: Path) -> dict:
    return yaml.safe_load((Path(path) / layout.FLIGHT_FILE).read_text())


def booted(tmp_path, **kwargs) -> Harness:
    harness = Harness(tmp_path, **kwargs)
    harness.controller.start()
    harness.controller.on_boot(kwargs.get("profile", "real"))
    return harness


# -- opening at boot ---------------------------------------------------------------


def test_boot_opens_a_recorded_flight_with_routed_node_logs(tmp_path):
    harness = Harness(tmp_path)
    harness.controller.start()
    # Nothing was booted before: no flight at daemon start.
    assert harness.controller._record is None
    assert harness.link.started and harness.inputs.started

    harness.controller.on_boot("real")
    record = harness.record()
    data = flight_yaml(record.path)
    assert data["start_reason"] == "iii_boot"
    assert data["profile"] == "real" and data["host"] == "iii" and data["source"] == "v1-test"
    assert record.path.parent.parent == harness.root / "real"
    assert events(record.path) == ["flight_opened", "recording_started"]
    assert harness.recorder.calls[0] == (
        "start", record.path / "rosbag", record.path / "logs" / "ros2_bag" / "output.log"
    )
    assert data["rosbag"] == {"directories": [], "size_bytes": 0, "topic_count": 0, "manifest": "real"}

    harness.controller.write_log("mission_executor", b"hello\n")
    harness.controller.router.sync()
    assert (record.path / "logs" / "mission_executor" / "output.log").read_text() == "hello\n"
    # Through the profile's current link, so followers move on at a cut.
    followed = Path(harness.controller.log_dir("mission_executor"))
    assert followed == harness.root / "real" / "current" / "logs" / "mission_executor"
    assert followed.resolve() == (record.path / "logs" / "mission_executor").resolve()

    # A second boot of the same profile keeps the flight.
    harness.controller.on_boot("real")
    assert harness.record() is record
    assert harness.downloader.calls[0] == ("start",)


def test_status_is_the_flight_data_object_of_the_runtime(tmp_path):
    harness = booted(tmp_path)
    harness.inputs.set(mission_active=True, mission_id="opti-track-hover")
    harness.step(armed=True)

    status = harness.controller.status()

    assert set(status) == {"root", "profile", "flight", "last_flight", "recording", "px4_link", "px4_log",
                           "storage", "px4_reboot", "parameters", "resources", "software", "recording_health",
                           "gps_time", "error"}
    assert status["px4_reboot"] == {"active": False, "state": "idle", "id": None}
    assert status["root"] == str(harness.root) and status["profile"] == "real"
    assert set(status["flight"]) == {
        "id", "dir", "started_at", "start_reason", "armed", "in_air", "takeoffs", "airborne_seconds",
        "missions", "mission_active", "mission_id", "custom_operation_active", "gripper_closed",
        "cut_hold", "flown", "clock_synchronized",
    }
    assert status["flight"]["armed"] is True
    assert status["flight"]["mission_active"] is True and status["flight"]["mission_id"] == "opti-track-hover"
    assert status["flight"]["missions"] == ["opti-track-hover"]
    assert set(status["recording"]) == {"active", "pid", "bag_dir", "size_bytes", "topic_count", "started_at", "error",
                                        "blocked", "recorder"}
    assert status["recording"]["active"] is True
    assert set(status["px4_link"]) == {"connected", "armed", "in_air", "landed_state", "error"}
    assert status["px4_log"]["state"] == "idle"
    assert set(status["storage"]) == {"used_bytes", "budget_bytes", "min_free_bytes", "free_bytes", "hard_floor_bytes",
                                      "keeps_unpulled", "unpulled_kept_count", "unpulled_kept_bytes",
                                      "recording_blocked", "warning_kind", "warning"}
    assert status["storage"]["free_bytes"] == 100_000_000_000
    assert status["storage"]["keeps_unpulled"] is True and status["storage"]["warning"] is None

    # The Runtime API's contract reads it as is.
    contracts = pytest.importorskip("iii_drone_contracts")
    parsed = contracts.FlightDataStatus.model_validate(status)
    assert parsed.flight.id == harness.record().id


# -- cuts ---------------------------------------------------------------------------


def test_a_flight_cut_hands_everything_over_to_the_next_flight(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step()  # disarmed on the ground: nothing happens
    harness.step(armed=True)
    assert ("cancel", "armed") in harness.downloader.calls
    harness.step(in_air=True)
    harness.step(30.0, in_air=False)
    harness.step(armed=False)

    second = harness.record()
    assert second is not first
    old, new = flight_yaml(first.path), flight_yaml(second.path)
    assert old["end_reason"] == "cut" and old["next"] == second.id and old["flown"] is True
    assert old["takeoffs"] == 1 and old["airborne_seconds"] == pytest.approx(30.0)
    assert new["start_reason"] == "cut" and new["previous"] == first.id
    assert old["rosbag"] == {"directories": ["rosbag"], "size_bytes": 1234, "topic_count": 7, "manifest": "real",
                             "segments": [{"bag": "rosbag", "recording": "R", "files": ["rosbag_0.mcap"],
                                           "split": True}]}
    assert events(first.path)[:8] == [
        "flight_opened", "recording_started", "armed", "takeoff", "landed", "disarmed", "flight_closed",
        "recording_stopped",
    ]
    # One recorder per boot: the cut splits its recording (no second recorder, no overlap).
    assert harness.recorder.calls[-1] == (
        "split", second.path / "rosbag", second.path / "logs" / "ros2_bag" / "output.log"
    )
    assert [c[0] for c in harness.recorder.calls].count("start") == 1
    assert events(second.path) == ["flight_opened", "recording_started"]

    # Node logs follow the open flight.
    harness.controller.write_log("pl_mapper", "after the cut\n")
    harness.controller.router.sync()
    assert (second.path / "logs" / "pl_mapper" / "output.log").read_text() == "after the cut\n"

    # PX4's logs are only listed (no download) and III keeps running.
    assert ("request_listing", f"flight {first.id} ended") in harness.downloader.calls
    assert not [call for call in harness.downloader.calls if call[0] == "request_download"]
    assert "auto_stop" not in events(first.path)

    # The journal is copied into the closed flight, then (every 30 s) into the new one.
    harness.controller.housekeeping()
    assert harness.journal.copies[-1][0] == first.path / "logs"
    harness.clock.advance(31.0)
    harness.controller.housekeeping()
    assert harness.journal.copies[-1][0] == second.path / "logs"


def test_two_flights_in_a_row_without_restarting_iii(tmp_path):
    harness = booted(tmp_path, profile="sim")
    first = harness.record()
    for _ in range(2):
        harness.step(armed=True)
        harness.step(in_air=True)
        harness.step(10.0, in_air=False)
        harness.step(armed=False)
    flights = harness.flights("sim")
    assert len(flights) == 3 and flights[0].id == first.id
    assert [flight_yaml(f.path)["end_reason"] for f in flights[:2]] == ["cut", "cut"]
    assert [call for call in harness.downloader.calls if call[0] == "request_listing"] == [
        ("request_listing", f"flight {flights[0].id} ended"), ("request_listing", f"flight {flights[1].id} ended"),
    ]


def test_a_disarm_during_a_mission_is_held_until_the_mission_ends(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.inputs.set(mission_active=True, mission_id="inspection")
    harness.step(armed=True)
    harness.step(armed=False)

    assert harness.record() is first
    assert events(first.path)[-1] == "cut_held"
    assert read_timeline(first.path / layout.TIMELINE_FILE)[-1]["reason"] == "mission"
    assert harness.controller.status()["flight"]["cut_hold"] == "mission"
    assert not [call for call in harness.downloader.calls if call[0] == "request_listing"]

    harness.inputs.set(mission_active=False, mission_id="")
    harness.step()
    assert harness.record() is not first
    assert flight_yaml(first.path)["end_reason"] == "cut"
    assert "mission_ended" in events(first.path)
    assert len([call for call in harness.downloader.calls if call[0] == "request_listing"]) == 1


def test_perched_on_the_cable_holds_the_flight_until_the_gripper_opens(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.inputs.set(custom_operation_active=True, custom_operation_id="charge", gripper_closed=True)
    harness.step(armed=True)
    harness.step(armed=False)

    assert harness.record() is first
    assert harness.controller.status()["flight"]["cut_hold"] == "gripper_on_cable"

    harness.inputs.set(gripper_closed=False)
    harness.step()
    assert harness.record() is not first
    assert "gripper_opened" in events(first.path)


def test_a_custom_operation_without_a_gripper_cuts_at_the_disarm(tmp_path):
    # opti_track runs no gripper: its status stays unknown.
    harness = booted(tmp_path, profile="opti_track")
    first = harness.record()
    harness.inputs.set(custom_operation_active=True, custom_operation_id="hover")
    harness.step(armed=True)
    harness.step(armed=False)

    assert harness.record() is not first
    assert flight_yaml(first.path)["end_reason"] == "cut"


# -- PX4 logs ----------------------------------------------------------------------


def test_the_gate_is_disarmed_and_a_download_needs_disarmed_and_landed(tmp_path):
    harness = booted(tmp_path)
    gate, refusal = harness.downloader.gate, harness.downloader.vehicle_refusal
    harness.step()
    assert gate() is True and refusal() is None
    harness.step(armed=True)
    assert gate() is False and refusal() == "the aircraft is armed"
    harness.step(in_air=True)
    harness.link.armed = False
    assert refusal().startswith("the aircraft is not landed")
    harness.link.in_air = False
    harness.link.connected = False
    assert gate() is False and refusal() == "the PX4 link is not connected"


def test_a_download_request_names_the_closed_flights_with_logs_on_px4(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(armed=False)
    second = harness.record()
    # Cut a moment ago, its PX4 log not listed yet: still requested (the download lists PX4 first).
    assert harness.controller.request_px4_download([first.id])["ok"] is True
    assert harness.downloader.calls[-1] == ("request_download", [first.id])
    first_record = FlightRecord.attach(first.path)
    first_record.set_px4_log("2026-12-02_14-02-12Z.ulg", 100, "on_px4", listed="2026-12-02T14:02:12Z")

    assert harness.controller.request_px4_download([first.id])["ok"] is True
    assert harness.downloader.calls[-1] == ("request_download", [first.id])
    # --all: every flight with a log still on PX4, never the open one.
    FlightRecord.attach(second.path).set_px4_log("2026-12-02_14-03-00Z.ulg", 5, "on_px4")
    assert harness.controller.request_px4_download(all_flights=True)["ok"] is True
    assert harness.downloader.calls[-1] == ("request_download", [first.id])
    # Nothing on PX4: nothing to do.
    first_record.set_px4_log("2026-12-02_14-02-12Z.ulg", 100, "pulled")
    reply = harness.controller.request_px4_download([first.id])
    assert reply["ok"] is True and reply["request"] is None
    # A flight this host does not have is skipped with its reason, not refused.
    skipped = harness.controller.request_px4_download(["2020-01-01_00-00-00Z"])
    assert skipped["ok"] is True and skipped["request"] is None
    assert skipped["skipped"] == [{"flight_id": "2020-01-01_00-00-00Z", "reason": "unknown",
                                   "detail": "no flight 2020-01-01_00-00-00Z on this host"}]

    # The daemon command answers at once.
    from iii_drone_supervision.system_daemon import _px4_download
    first_record.set_px4_log("2026-12-02_14-02-12Z.ulg", 100, "on_px4")
    response = _px4_download(harness.controller, {"command": "flight_data_px4_download", "flights": [first.id]})
    assert response["ok"] is True and response["result"]["request"]["flights"] == [first.id]


def _flight_of_another_profile(harness, profile, flight_id):
    path = harness.root / profile / flight_id[:10] / flight_id
    path.mkdir(parents=True)
    (path / layout.FLIGHT_FILE).write_text(yaml.safe_dump({
        "id": flight_id, "profile": profile, "started_at": f"{flight_id[:10]}T15:27:25Z",
        "ended_at": f"{flight_id[:10]}T15:28:30Z", "end_reason": "cut",
        "px4_logs": [{"file": "2026-12-07_15-27-46Z.ulg", "size": 100, "state": "on_px4"}]}))
    return path


def test_a_download_request_skips_flights_of_other_profiles_and_unknown_ids_and_downloads_the_rest(tmp_path):
    # The Pi provisioned for real still holds the OptiTrack lab's flights (opti_track/):
    # the real daemon serves only real flights; one other flight never refuses the rest.
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(armed=False)
    FlightRecord.attach(first.path).set_px4_log("2026-12-02_14-02-12Z.ulg", 100, "on_px4")
    other = _flight_of_another_profile(harness, "opti_track", "2026-12-07_15-27-25Z")

    reply = harness.controller.request_px4_download([other.name, first.id, "2026-12-07_16-07-55Z"])

    assert reply["ok"] is True and reply["request"]["flights"] == [first.id]
    assert harness.downloader.calls[-1] == ("request_download", [first.id])
    assert reply["skipped"] == [
        {"flight_id": other.name, "reason": "other_profile", "profile": "opti_track",
         "detail": "a flight of the opti_track profile; this host runs real and downloads only real flights' "
                   "PX4 logs"},
        {"flight_id": "2026-12-07_16-07-55Z", "reason": "unknown",
         "detail": "no flight 2026-12-07_16-07-55Z on this host"},
    ]
    # The open flight is skipped with its reason too.
    reply = harness.controller.request_px4_download([harness.record().id, first.id])
    assert reply["request"]["flights"] == [first.id]
    assert [(item["flight_id"], item["reason"]) for item in reply["skipped"]] == [(harness.record().id, "open")]
    # Only flights it cannot serve: nothing to download, said with the reasons.
    reply = harness.controller.request_px4_download([other.name])
    assert reply["ok"] is True and reply["request"] is None and reply["skipped"][0]["reason"] == "other_profile"

    # The daemon command passes the reasons on.
    from iii_drone_supervision.system_daemon import _px4_download
    response = _px4_download(harness.controller, {"command": "flight_data_px4_download",
                                                  "flights": [other.name, first.id]})
    assert response["ok"] is True and response["result"]["request"]["flights"] == [first.id]
    assert response["result"]["skipped"][0]["profile"] == "opti_track"


def test_a_request_level_refusal_still_refuses_everything_with_its_own_reason(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(armed=False)
    FlightRecord.attach(first.path).set_px4_log("2026-12-02_14-02-12Z.ulg", 100, "on_px4")
    other = _flight_of_another_profile(harness, "opti_track", "2026-12-07_15-27-25Z")
    downloader = harness.downloader

    def refuse(flight_ids, px4_logs=None, *, list_logs=False):
        downloader.calls.append(("request_download", list(flight_ids)))
        return {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "the aircraft is not landed (in air)"}

    downloader.request_download = refuse
    reply = harness.controller.request_px4_download([other.name, first.id])

    assert reply["ok"] is False and reply["code"] == "PX4_LOG_DOWNLOAD_REFUSED"
    assert reply["error"] == "the aircraft is not landed (in air)"
    assert [item["reason"] for item in reply["skipped"]] == ["other_profile"]
    from iii_drone_supervision.system_daemon import _px4_download
    response = _px4_download(harness.controller, {"command": "flight_data_px4_download", "flights": [first.id]})
    assert response == {"ok": False, "code": "PX4_LOG_DOWNLOAD_REFUSED", "error": "the aircraft is not landed (in air)"}


def test_a_flight_cut_before_the_last_listing_has_no_log_to_wait_for(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(armed=False)
    # Listed after the cut and no PX4 log noted: none to wait for (a cut long ago).
    harness.downloader.state["last_listed_at"] = "2099-01-01T00:00:00Z"
    reply = harness.controller.request_px4_download([first.id])
    assert reply["ok"] is True and reply["request"] is None
    # Last listed before the cut: the log the disarm closed is not noted yet.
    harness.downloader.state["last_listed_at"] = "2000-01-01T00:00:00Z"
    assert harness.controller.request_px4_download([first.id])["request"]["flights"] == [first.id]


def test_a_download_request_may_name_px4_logs_of_no_flight_or_only_list(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(armed=False)
    FlightRecord.attach(first.path).set_px4_log("2026-12-02_14-02-12Z.ulg", 100, "pulled")
    # Only logs by name: passed on as checked selectors, with no flight.
    reply = harness.controller.request_px4_download([], px4_logs=["latest-flown", "2026-12-04_14-06-04Z.ulg"])
    assert reply["ok"] is True
    assert harness.downloader.calls[-1] == ("request_download", [], [
        {"kind": "latest_flown"}, {"kind": "time", "time": "2026-12-04T14:06:04Z", "tolerance_seconds": 60.0}],
        False)
    refused = harness.controller.request_px4_download([], px4_logs=["someday"])
    assert refused["ok"] is False and refused["code"] == "PX4_LOG_SELECTION_FAILED"
    # Only a listing.
    assert harness.controller.request_px4_download(list_logs=True)["ok"] is True
    assert harness.downloader.calls[-1] == ("request_download", [], None, True)

    from iii_drone_supervision.system_daemon import _px4_download
    response = _px4_download(harness.controller, {"command": "flight_data_px4_download", "flights": [],
                                                  "px4_logs": [{"kind": "id", "id": 12}]})
    assert response["ok"] is True
    assert harness.downloader.calls[-1] == ("request_download", [], [{"kind": "id", "id": 12}], False)
    response = _px4_download(harness.controller, {"command": "flight_data_px4_download", "list": True})
    assert response["ok"] is True and harness.downloader.calls[-1] == ("request_download", [], None, True)
    assert _px4_download(harness.controller, {"command": "flight_data_px4_download", "px4_logs": "latest"})[
        "error"] == "px4_logs must be a list of PX4 log selectors"


def test_commands_are_refused_while_a_px4_log_downloads(tmp_path):
    harness = booted(tmp_path)
    harness.downloader.state.update(
        state="downloading", blocking=True, file="2026-12-02_14-03-01Z.ulg",
        progress=0.4, size_bytes=16_000_000, eta_seconds=42.0,
    )

    refusal = harness.controller.command_gate("shutdown")
    assert refusal["ok"] is False and refusal["code"] == PX4_LOG_DOWNLOAD_IN_PROGRESS
    assert "2026-12-02_14-03-01Z.ulg, 40 % of 16.0 MB, about 42 s left" in refusal["error"]
    assert refusal["px4_log"]["blocking"] is True
    # The arming authority and the DDS agent are boot-level: a start or a stop
    # of the stack touches neither, so neither waits for the download.
    for command in ("stop", "start", "boot"):
        assert harness.controller.command_gate(command) is None, command

    class Manager:
        calls = []

        def boot(self, profile, reason=None):
            self.calls.append(profile)
            return {"booted": True}

    manager = Manager()
    for command in ("restart", "shutdown", "kill_session", "service_stop", "service_restart"):
        response = asyncio.run(_handle_request(manager, {"command": command, "profile": "real"}, harness.controller))
        assert response["code"] == PX4_LOG_DOWNLOAD_IN_PROGRESS, command
    assert manager.calls == []
    response = asyncio.run(_handle_request(manager, {"command": "boot", "profile": "real"}, harness.controller))
    assert response == {"ok": True, "result": {"booted": True}}


def test_nothing_is_refused_while_perched_on_the_cable(tmp_path):
    # A perched aircraft hangs disarmed with the gripper CLOSED while its
    # mission (Cable Charging) runs. Restarting onboard software is allowed:
    # the charger/gripper node adopts the board's state on start-up and never
    # sends OPEN by itself, and a gripper node that cannot be restarted would
    # leave the aircraft on the cable without gripper control.
    harness = booted(tmp_path)
    harness.inputs.set(mission_active=True, mission_id="reach-charge-leave-experimental", gripper_closed=True)
    harness.step(armed=False, in_air=False)
    for command in ("stop", "restart", "shutdown", "service_start", "service_stop", "service_restart",
                    "boot", "start", "kill_session"):
        assert harness.controller.command_gate(command) is None, command

    class Manager:
        def __init__(self):
            self.calls = []

        def restart(self, *, cold, select_nodes, include_dependencies):
            self.calls.append(("restart", cold, tuple(select_nodes)))
            return {"restarted": True}

        def stop(self, *, cleanup, select_nodes, include_dependencies, reason=None):
            self.calls.append(("stop", cleanup))
            return {"stopped": True}

        def service_restart(self, service_id):
            self.calls.append(("service_restart", service_id))
            return {"restarted": service_id}

    manager = Manager()
    every = {"select_nodes": [], "include_dependencies": False}
    for request in ({"command": "restart", "cold": False, **every},
                    {"command": "restart", "cold": True, **every},
                    {"command": "restart", "cold": False, "select_nodes": ["charger_gripper"],
                     "include_dependencies": False},
                    {"command": "stop", "cleanup": False, **every},
                    {"command": "service_restart", "service_id": "iii-runtime-api"}):
        response = asyncio.run(_handle_request(manager, request, harness.controller))
        assert response["ok"] is True, (request, response)
    assert [call[0] for call in manager.calls] == ["restart", "restart", "restart", "stop", "service_restart"]


def test_px4_log_events_land_in_their_flight(tmp_path):
    harness = booted(tmp_path)
    flight = harness.record()
    on_event = harness.downloader.on_event
    early = "2026-12-02_13-55-00Z.ulg"  # PX4 booted before III

    listed = "2026-12-02_14-02-40Z.ulg"  # PX4's listed (last-written) name

    on_event("px4_log_listed", flight.id, {"file": listed, "size": 100, "listed": "2026-12-02T14:02:40Z"})
    assert flight_yaml(flight.path)["px4_logs"] == [
        {"file": listed, "size": 100, "state": "on_px4", "listed": "2026-12-02T14:02:40Z"}
    ]
    on_event("px4_log_download_started", flight.id, {"file": listed, "size": 100})
    assert flight_yaml(flight.path)["px4_logs"][0]["state"] == "downloading"
    on_event("px4_log_pulled", flight.id, {"file": early, "size": 100, "seconds": 1.0, "downloaded_as": listed})
    assert flight_yaml(flight.path)["px4_logs"] == [
        {"file": early, "size": 100, "state": "pulled", "listed": "2026-12-02T14:02:40Z"}
    ]
    timeline = read_timeline(flight.path / layout.TIMELINE_FILE)
    assert [e["event"] for e in timeline][-4:] == [
        "px4_log_listed", "px4_log_download_started", "px4_log_pulled", "px4_log_started_before_flight",
    ]
    assert timeline[-1]["log_start"] == "2026-12-02T13:55:00Z"

    on_event("px4_log_listed", flight.id, {"file": "x.ulg", "size": 5})
    on_event("px4_log_download_failed", flight.id, {"file": "x.ulg", "size": 5, "error": "cancelled: armed", "cancelled": True})
    assert {"file": "x.ulg", "size": 5, "state": "on_px4"} in flight_yaml(flight.path)["px4_logs"]
    on_event("px4_log_missing", flight.id, {"file": "x.ulg", "size": 5})
    assert {"file": "x.ulg", "size": 5, "state": "missing"} in flight_yaml(flight.path)["px4_logs"]
    # A pulled log torn by a power loss is on PX4 again under its listed name.
    on_event("px4_log_torn", flight.id, {"file": early, "size": 100, "found_size": 0, "listed_as": listed,
                                         "listed": "2026-12-02T14:02:40Z"})
    assert {"file": listed, "size": 100, "state": "on_px4", "listed": "2026-12-02T14:02:40Z"} in \
        flight_yaml(flight.path)["px4_logs"]
    # A log no flight claims has no record to write.
    on_event("px4_log_pulled", None, {"file": "y.ulg", "size": 1})
    # A listing's outcome is noted in the open flight.
    on_event("px4_log_listing", None, {"reason": "the PX4 link connected", "result": "listed", "tries": 3,
                                       "logs": 2, "new": 1})
    on_event("px4_sd_card", None, {"reason": "start", "result": "failed", "tries": 5, "error": "no SD card"})
    timeline = read_timeline(flight.path / layout.TIMELINE_FILE)
    assert [e["event"] for e in timeline][-2:] == ["px4_log_listing", "px4_sd_card"]
    assert timeline[-2]["tries"] == 3 and timeline[-2]["result"] == "listed"


def test_px4_clock_events_go_into_the_open_flight(tmp_path):
    harness = booted(tmp_path)
    keeper = harness.controller._keeper
    assert keeper.profile == "real" and keeper.started

    keeper.on_event("px4_clock_set", {"at": "2026-12-02T14:02:11Z", "offset_seconds": -3600.0, "detail": "set"})

    event = read_timeline(harness.record().path / layout.TIMELINE_FILE)[-1]
    assert event["event"] == "px4_clock_set" and event["set_at"] == "2026-12-02T14:02:11Z"
    assert event["offset_seconds"] == -3600.0


# -- daemon start, shutdown and stop ------------------------------------------------------


def test_a_daemon_start_closes_the_flight_a_crash_left_open_and_reopens(tmp_path):
    profile_root = tmp_path / "flight-data" / "real"
    crashed = FlightRecord.open(profile_root, profile="real", reason="iii_boot", now=START - timedelta(hours=1))
    crashed.event("armed", at=START - timedelta(minutes=50))
    (crashed.rosbag_dir).mkdir()
    (crashed.rosbag_dir / "rosbag_0.mcap").write_bytes(b"mcap")
    # Another profile's crash is cleaned up too.
    other = FlightRecord.open(tmp_path / "flight-data" / "sim", profile="sim", reason="iii_boot", now=START - timedelta(days=1))

    harness = Harness(tmp_path)
    harness.controller.start()

    old = flight_yaml(crashed.path)
    assert old["cut_off"] is True and "ended_at" not in old
    # Armed when it ended: a cut-off (an error), closed at its last recorded event (never the new clock).
    assert old["cut_off_kind"] == "cut_off" and old["last_event_at"] == "2026-12-02T13:12:10Z"
    closed = [e for e in read_timeline(crashed.timeline_path) if e["event"] == "flight_closed"][0]
    assert closed["t"].startswith("2026-12-02T13:12:10") and closed["kind"] == "cut_off"
    assert "while armed" in [e for e in read_timeline(crashed.timeline_path) if e["event"] == "error"][0]["detail"]
    assert flight_yaml(other.path)["cut_off"] is True
    assert harness.reindexed == [crashed.rosbag_dir]
    reopened = harness.record()
    assert flight_yaml(reopened.path)["start_reason"] == "daemon_start"
    assert flight_yaml(reopened.path)["previous"] == crashed.id
    assert old["next"] == reopened.id

    # The downloader sees the cut-off flight end at its last event.
    spans = {span.id: span for span in harness.downloader.flights()}
    assert spans[crashed.id].ended_at == START - timedelta(minutes=50)
    assert spans[reopened.id].ended_at is None

    # A boot of the same profile continues that flight.
    harness.controller.on_boot("real")
    assert harness.record() is reopened


def test_a_daemon_start_reindexes_a_closed_flights_bag_a_power_loss_left_without_metadata(tmp_path):
    profile_root = tmp_path / "flight-data" / "real"
    landed = FlightRecord.open(profile_root, profile="real", reason="iii_boot", now=START - timedelta(hours=1))
    landed.rosbag_dir.mkdir()
    (landed.rosbag_dir / "rosbag_0.mcap").write_bytes(b"mcap")
    # ros2 bag wrote it at the cut; the power loss kept the file, not its data.
    (landed.rosbag_dir / "metadata.yaml").write_bytes(b"")
    landed.close("cut", now=START - timedelta(minutes=50))
    # A bag the power loss left with nothing recorded is not reindexed.
    empty = FlightRecord.open(profile_root, profile="real", reason="cut", now=START - timedelta(minutes=50))
    empty.rosbag_dir.mkdir()
    (empty.rosbag_dir / "rosbag_0.mcap").write_bytes(b"")

    harness = Harness(tmp_path)
    harness.controller.start()

    assert harness.reindexed == [landed.rosbag_dir]


def test_a_daemon_start_rewrites_old_bag_summaries_from_the_bags_on_disk(tmp_path):
    profile_root = tmp_path / "flight-data" / "real"
    old = FlightRecord.open(profile_root, profile="real", reason="iii_boot", now=START - timedelta(hours=1))
    for name, size in (("rosbag", 23_250), ("rosbag_2", 1_486_188)):
        (old.path / name).mkdir()
        (old.path / name / f"{name}_0.mcap").write_bytes(b"\0" * size)
        (old.path / name / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    # An older daemon's summary: one folder, measured before the last flush.
    old.set_rosbag(directory="rosbag", size_bytes=1_318_912, topic_count=29, manifest="real")
    old.close("cut", now=START - timedelta(minutes=50))

    Harness(tmp_path).controller.start()

    rosbag = flight_yaml(old.path)["rosbag"]
    metadata = 2 * len("rosbag2_bagfile_information: {}\n")
    assert rosbag == {"directories": ["rosbag", "rosbag_2"], "size_bytes": 23_250 + 1_486_188 + metadata,
                      "topic_count": 29, "manifest": "real"}


def test_the_summary_takes_the_bag_size_at_the_split(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(in_air=True)
    harness.step(30.0, in_air=False)
    harness.step(armed=False)
    assert harness.record() is not first
    # The split closed the file before it moved in: its size is final at the cut.
    assert flight_yaml(first.path)["rosbag"]["size_bytes"] == 1234
    assert flight_yaml(harness.record().path)["rosbag"]["size_bytes"] == 0


def test_a_clean_daemon_stop_closes_the_flight_and_the_next_start_reopens(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.controller.close("daemon_stop")

    data = flight_yaml(first.path)
    assert data["end_reason"] == "daemon_stop" and data["flown"] is False
    assert events(first.path)[-2:] == ["recording_stopped", "flight_closed"]
    assert harness.link.stopped and harness.inputs.stopped
    assert ("stop",) in harness.downloader.calls

    restarted = Harness(tmp_path)
    restarted.controller.start()
    assert flight_yaml(restarted.record().path)["start_reason"] == "daemon_start"
    assert flight_yaml(first.path)["next"] == restarted.record().id


def test_shutdown_closes_the_flight_and_the_next_daemon_start_waits_for_boot(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.controller.on_shutdown()

    assert flight_yaml(first.path)["end_reason"] == "shutdown"
    assert harness.controller.status()["flight"] is None
    assert harness.controller.status()["recording"]["active"] is False
    # Output with no flight open goes to the runtime directory.
    harness.controller.write_log("tf", "late\n")
    harness.controller.router.sync()
    assert (tmp_path / "runtime" / "logs" / "tf" / "output.log").read_text() == "late\n"
    # The next boot links to it.
    harness.controller.on_boot("real")
    assert flight_yaml(harness.record().path)["previous"] == first.id
    assert flight_yaml(first.path)["next"] == harness.record().id

    harness.controller.on_shutdown()
    restarted = Harness(tmp_path)
    restarted.controller.start()
    assert restarted.record() is None


def test_flight_data_failures_never_break_boot(tmp_path):
    def broken_recorder(_manifest):
        raise OSError("no space left on device")

    harness = Harness(tmp_path, recorder_factory=broken_recorder)
    harness.controller.start()
    harness.controller.on_boot("real")

    record = harness.record()
    assert record is not None
    assert "no space left on device" in harness.controller.status()["error"]
    error = [e for e in read_timeline(record.path / layout.TIMELINE_FILE) if e["event"] == "error"]
    assert "no space left on device" in error[0]["detail"]
    harness.step(armed=True)
    harness.step(armed=False)
    assert harness.record() is not record


def test_without_a_profile_no_flight_opens_until_boot(tmp_path):
    harness = Harness(tmp_path, profile=None)
    harness.controller.start()

    status = harness.controller.status()
    assert status["flight"] is None and status["profile"] is None
    assert status["px4_log"]["state"] == "disabled"
    assert harness.downloaders == []

    harness.controller.on_boot("sim")
    assert harness.controller.profile == "sim"
    assert harness.downloaders and harness.record() is not None


def _mark_pulled(folder):
    files = sorted(retention.flight_files(folder).items())
    (folder / ".pulled.json").write_text(json.dumps({"pulled_at": "2026-12-04T20:00:00Z", "files": files}))


def test_retention_runs_at_each_open_and_never_takes_the_open_flight(tmp_path, monkeypatch):
    monkeypatch.setenv("III_FLIGHT_DATA_MAX_BYTES", "1")
    harness = booted(tmp_path)
    harness.step(armed=True)
    harness.step(armed=False)
    first, second = harness.flights()
    harness.controller.housekeeping()  # the flights' software notes
    (first.path / "big.bin").write_bytes(b"x" * 1000)
    _mark_pulled(first.path)
    harness.controller._next_retention = 0.0

    harness.controller.housekeeping()

    remaining = [span.id for span in harness.flights()]
    assert remaining == [second.id]
    assert harness.controller.status()["storage"]["used_bytes"] is not None


def test_unpulled_flights_are_kept_with_a_warning_in_status_and_timeline(tmp_path, monkeypatch):
    monkeypatch.setenv("III_FLIGHT_DATA_MIN_FREE_BYTES", "15e9")
    harness = booted(tmp_path, profile="hil")
    harness.step(armed=True)
    harness.step(armed=False)
    first, second = harness.flights(profile="hil")
    harness.free = 10_000_000_000  # another process filled the disk

    harness.controller.housekeeping()

    assert [span.id for span in harness.flights(profile="hil")] == [first.id, second.id]
    storage = harness.controller.status()["storage"]
    assert storage["warning_kind"] == "unpulled" and storage["unpulled_kept_count"] == 1
    assert "10.0 GB free, below the 15.0 GB kept free" in storage["warning"]
    assert "not pulled, so nothing is deleted" in storage["warning"] and "iii flight-data pull --all" in storage["warning"]
    assert harness.controller.status()["recording"]["active"] is True  # above the hard floor: still recording
    warnings = [e for e in harness.record().timeline() if e.get("event") == "storage_warning"]
    assert len(warnings) == 1 and warnings[0]["kind"] == "unpulled"

    # Pulled: the next pass deletes it and the warning ends.
    _mark_pulled(first.path)
    harness.clock.advance(61)
    harness.controller.housekeeping()
    assert [span.id for span in harness.flights(profile="hil")] == [second.id]
    harness.free = 20_000_000_000
    harness.clock.advance(61)
    harness.controller.housekeeping()
    assert harness.controller.status()["storage"]["warning"] is None
    assert [e["event"] for e in harness.record().timeline() if e.get("event", "").startswith("storage_")] == [
        "storage_warning", "storage_recovered"]


def test_sim_never_deletes_for_free_space(tmp_path, monkeypatch):
    monkeypatch.setenv("III_FLIGHT_DATA_MIN_FREE_BYTES", "15e9")
    harness = booted(tmp_path, profile="sim")
    harness.step(armed=True)
    harness.step(armed=False)
    harness.free = 5_000_000_000

    harness.controller.housekeeping()

    assert len(harness.flights(profile="sim")) == 2
    storage = harness.controller.status()["storage"]
    assert storage["keeps_unpulled"] is False and storage["min_free_bytes"] is None
    assert storage["warning_kind"] == "low_space" and "not deleted for free space" in storage["warning"]


def test_below_the_hard_floor_recording_stops_and_resumes_in_the_open_flight(tmp_path):
    harness = booted(tmp_path)
    record = harness.record()
    assert harness.recorder.active is not None
    harness.free = 1_500_000_000

    harness.clock.advance(6)
    harness.controller.housekeeping()

    assert harness.recorder.active is None and harness.recorder.calls[-1] == ("stop",)
    status = harness.controller.status()
    assert status["recording"]["blocked"] is True and "below the hard floor of 2.0 GB" in status["recording"]["error"]
    assert status["storage"]["recording_blocked"] is True and status["storage"]["warning_kind"] == "floor"
    assert status["storage"]["warning"].startswith("Recording stopped: 1.50 GB free")
    assert any(e.get("event") == "error" and "hard floor" in e.get("detail", "") for e in record.timeline())
    assert [span.id for span in harness.flights()] == [record.id]  # nothing deleted

    # A cut meanwhile opens the next flight without a bag.
    harness.step(armed=True)
    harness.step(armed=False)
    assert harness.record().id != record.id and harness.recorder.active is None

    # Within the resume margin: still stopped; above it: a bag in the open flight.
    harness.free = 2_300_000_000
    harness.clock.advance(6)
    harness.controller.housekeeping()
    assert harness.recorder.active is None
    harness.free = 3_000_000_000
    harness.clock.advance(6)
    harness.controller.housekeeping()
    assert harness.recorder.active is not None and harness.recorder.active.parent == harness.record().path
    assert harness.controller.status()["recording"]["blocked"] is False


def test_px4_log_download_message_names_file_progress_and_time_left():
    assert px4_log_download_message(
        {"file": "a.ulg", "progress": 0.5, "size_bytes": 2_000_000, "eta_seconds": 9.6}
    ) == "PX4 log still downloading: a.ulg, 50 % of 2.0 MB, about 10 s left; try again once it is done ('iii flight-data status')"


def test_current_points_at_the_open_flight_across_cuts(tmp_path):
    import os
    from iii_drone_supervision.flight_data import controller as module

    controller = object.__new__(module.FlightDataController)
    controller.profile_root = lambda: tmp_path
    first = tmp_path / "2026-12-02" / "2026-12-02_10-00-00Z"
    second = tmp_path / "2026-12-02" / "2026-12-02_10-20-00Z"
    for path in (first, second):
        path.mkdir(parents=True)
    controller._point_current(type("R", (), {"path": first})())
    assert (tmp_path / "current").resolve() == first.resolve()
    assert not os.path.isabs(os.readlink(tmp_path / "current"))
    controller._point_current(type("R", (), {"path": second})())
    assert (tmp_path / "current").resolve() == second.resolve()
    controller._point_current(None)
    assert not (tmp_path / "current").exists()


# -- the onboard clock ---------------------------------------------------------------


def test_flights_opened_before_the_clock_synchronized_are_re_dated(tmp_path):
    harness = Harness(tmp_path, clock_settled=False)
    # The Pi has no RTC: after a power cycle its clock is two months behind.
    harness.clock.now = datetime(2026, 10, 12, 7, 37, 28, tzinfo=timezone.utc)
    harness.controller.start()
    harness.controller.on_boot("real")
    first = harness.record()
    assert first.id == "2026-10-12_07-37-28Z"
    assert flight_yaml(first.path)["clock_synchronized"] is False
    assert harness.controller._gate() == (
        "waiting for the onboard clock to synchronize (chrony is not synchronized (Not synchronised))"
    )

    # A short flight before the clock synchronizes: cut into a second flight.
    harness.step(armed=True)
    harness.step(5, in_air=True)
    harness.step(20, in_air=False)
    harness.step(1, armed=False)
    second = harness.record()
    assert second is not first and second.id == "2026-10-12_07-37-54Z"
    harness.controller.write_log("mission_executor", b"before\n")
    harness.step(10)

    # chrony steps the clock to the truth and then reports it synchronized.
    harness.clock.now = datetime(2026, 12, 2, 11, 13, 0, tzinfo=timezone.utc)
    harness.clock_settled = True
    harness.step(0.2)

    profile = harness.root / "real"
    assert not (profile / "2026-10-12").exists()
    ids = [span.id for span in harness.flights()]
    # True starts: the synchronized time minus the monotonic time since each open.
    assert ids == ["2026-12-02_11-12-23Z", "2026-12-02_11-12-49Z"]
    first_data = flight_yaml(profile / "2026-12-02" / ids[0])
    second_data = flight_yaml(profile / "2026-12-02" / ids[1])
    assert first_data["id"] == ids[0] and first_data["started_at"] == "2026-12-02T11:12:23Z"
    assert first_data["ended_at"] == "2026-12-02T11:12:49Z" and first_data["next"] == ids[1]
    assert second_data["previous"] == ids[0]
    assert first_data["clock_synchronized"] is True and second_data["clock_synchronized"] is True
    assert first_data["takeoffs"] == 1 and first_data["airborne_seconds"] == 20.0
    timeline = read_timeline(profile / "2026-12-02" / ids[0] / layout.TIMELINE_FILE)
    assert timeline[0]["event"] == "flight_opened" and timeline[0]["t"].startswith("2026-12-02T11:12:23")
    assert all(event["t"].startswith("2026-12-02") for event in timeline)
    assert [e["event"] for e in timeline][-2:] == ["flight_renamed", "clock_synchronized"]

    # The open flight moved with its node logs, current link and recording.
    record = harness.record()
    assert record is second and record.id == ids[1]
    assert (record.path / "logs" / "mission_executor" / "output.log").read_text() == "before\n"
    harness.controller.write_log("mission_executor", b"after\n")
    harness.controller.router.sync()
    assert (record.path / "logs" / "mission_executor" / "output.log").read_text() == "before\nafter\n"
    assert (profile / "current").resolve() == record.path.resolve()
    # The boot's recording keeps running: retargeted to the renamed folder,
    # split at the step (its earlier file has stale stamps).
    log = record.path / "logs" / "ros2_bag" / "output.log"
    assert harness.recorder.calls[-3:] == [
        ("retarget", record.path / "rosbag", log), ("split", record.path / "rosbag", log),
        ("retarget", record.path / "rosbag", log),
    ]
    assert [c[0] for c in harness.recorder.calls].count("start") == 1
    assert harness.controller._gate() is True
    assert harness.controller.status()["flight"]["clock_synchronized"] is True
    # Nothing ran in the open flight before the step: its stale-stamped bag
    # is dropped and the recording continues in ``rosbag``.
    dropped = [e for e in read_timeline(record.timeline_path) if e["event"] == "recording_dropped"]
    assert [e["bag"] for e in dropped] == ["rosbag"]
    assert sorted(p.name for p in record.path.iterdir() if p.name.startswith("rosbag")) == ["rosbag"]
    assert "clock_offsets" not in flight_yaml(record.path)["rosbag"]
    # The flown first flight keeps its bag, recorded on the stale clock: its offset is noted.
    assert (profile / "2026-12-02" / ids[0] / "rosbag").is_dir()
    assert first_data["rosbag"]["directories"] == ["rosbag"]
    assert first_data["rosbag"]["clock_offsets"] == {"rosbag": first_data["clock_corrected_seconds"]}
    # Nothing queued earlier may recreate the old folder.
    harness.controller.housekeeping()
    harness.controller.write_log("new_node", b"x\n")
    assert not (profile / "2026-10-12").exists()


def test_a_bag_from_before_the_clock_step_is_kept_once_something_ran(tmp_path):
    harness = Harness(tmp_path, clock_settled=False)
    harness.clock.now = datetime(2026, 10, 12, 7, 37, 28, tzinfo=timezone.utc)
    harness.controller.start()
    harness.controller.on_boot("real")
    harness.controller.event("node_started", node="tf", reason="system start")
    harness.step(5)
    harness.clock.now = datetime(2026, 12, 2, 11, 13, 0, tzinfo=timezone.utc)
    harness.clock_settled = True
    harness.step(0.2)

    record = harness.record()
    assert record.id.startswith("2026-12-02")
    assert "recording_dropped" not in [e["event"] for e in read_timeline(record.timeline_path)]
    assert (record.path / "rosbag" / "rosbag_0.mcap").stat().st_size == 1234
    # The bag before the step keeps the stale clock: its offset is noted for verify and analysis.
    assert flight_yaml(record.path)["rosbag"]["clock_offsets"] == {
        "rosbag": flight_yaml(record.path)["clock_corrected_seconds"]}
    # The flight's summary covers both bags.
    harness.controller.close("daemon_stop")
    rosbag = flight_yaml(record.path)["rosbag"]
    assert rosbag["directories"] == ["rosbag", "rosbag_2"] and rosbag["size_bytes"] == 2 * 1234


def test_a_synchronized_clock_leaves_flights_alone(tmp_path):
    harness = booted(tmp_path)
    record = harness.record()
    assert "clock_synchronized" not in flight_yaml(record.path)
    harness.clock.now += timedelta(seconds=30)  # a step after synchronization
    harness.step()
    assert harness.record().path == record.path and harness.controller._gate() is True


def test_status_shows_the_last_flight_after_a_cut(tmp_path):
    harness = booted(tmp_path)
    assert harness.controller.status()["last_flight"] is None
    flown = harness.record()
    harness.step(armed=True)
    harness.step(1, in_air=True)
    harness.step(25, armed=False)  # disarmed while PX4 still reports in air
    last = harness.controller.status()["last_flight"]
    assert last["id"] == flown.id and last["flown"] is True and last["takeoffs"] == 1
    assert last["airborne_seconds"] == 25.0 and last["end_reason"] == "cut"
    closing = [name for name in events(flown.path) if name in ("landed", "disarmed", "flight_closed")]
    assert closing == ["landed", "disarmed", "flight_closed"]
    harness.step(1)  # the lagging in-air report is no takeoff of the next flight
    assert harness.controller.status()["flight"]["takeoffs"] == 0

    # A daemon restart reads the last closed flight from disk.
    again = Harness(tmp_path)
    again.controller._profile = "real"
    assert again.controller.status()["last_flight"]["id"] == flown.id


def _stale_boot(tmp_path, **kwargs) -> Harness:
    harness = Harness(tmp_path, clock_settled=False, **kwargs)
    harness.clock.now = datetime(2026, 10, 12, 7, 37, 38, tzinfo=timezone.utc)
    harness.controller.start()
    harness.controller.on_boot("real")
    return harness


def _restart(tmp_path, before: Harness, *, boot_id="boot-1") -> Harness:
    """A new daemon in the same boot: same clocks, same tree."""
    after = Harness(tmp_path, clock_settled=False, boot_id=boot_id)
    after.clock = before.clock
    after.clock.advance(3)
    after.controller.start()
    return after


def test_a_daemon_restarted_before_the_clock_synchronized_re_dates_its_predecessors_flights(tmp_path):
    first = _stale_boot(tmp_path)
    left = first.record()
    assert left.id == "2026-10-12_07-37-38Z"
    # The daemon restarts (crash, deploy) before chrony synchronized: the
    # flight is cut off and a daemon_start flight opens, both stale.
    second = _restart(tmp_path, first)
    opened = second.record()
    assert opened.id == "2026-10-12_07-37-41Z" and flight_yaml(opened.path)["start_reason"] == "daemon_start"
    assert flight_yaml(left.path)["cut_off"] is True
    assert isinstance(second.controller._gate(), str)

    second.clock.now = datetime(2026, 12, 3, 14, 12, 30, tzinfo=timezone.utc)
    second.clock_settled = True
    second.step(0.2)

    profile = second.root / "real"
    assert not (profile / "2026-10-12").exists()
    # True starts: 14:12:30.2 minus the monotonic time since each open.
    assert [span.id for span in second.flights()] == ["2026-12-03_14-12-27Z", "2026-12-03_14-12-30Z"]
    cut_off = flight_yaml(profile / "2026-12-03" / "2026-12-03_14-12-27Z")
    assert cut_off["clock_synchronized"] is True and cut_off["next"] == "2026-12-03_14-12-30Z"
    assert all(event["t"].startswith("2026-12-03")
               for event in read_timeline(profile / "2026-12-03" / "2026-12-03_14-12-27Z" / layout.TIMELINE_FILE))
    assert flight_yaml(profile / "2026-12-03" / "2026-12-03_14-12-30Z")["previous"] == "2026-12-03_14-12-27Z"
    assert second.record().id == "2026-12-03_14-12-30Z" and second.controller._gate() is True


def test_flights_of_an_earlier_boot_cannot_be_re_dated(tmp_path):
    first = _stale_boot(tmp_path)
    second = _restart(tmp_path, first, boot_id="boot-2")  # a power cycle
    second.clock.now = datetime(2026, 12, 3, 14, 12, 30, tzinfo=timezone.utc)
    second.clock_settled = True
    second.step(0.2)
    ids = [span.id for span in second.flights()]
    assert ids[0] == "2026-10-12_07-37-38Z"  # its monotonic reference is gone
    assert flight_yaml(second.flights()[0].path)["clock_synchronized"] is False
    assert second.record().id == "2026-12-03_14-12-30Z"


# -- what every flight records (docs/flight-data.md "What a flight records") -------


class FakeHolds:
    def __init__(self):
        self.held = {}

    def hold(self, name, reason, ttl_s=10.0):
        self.held[name] = reason

    def release(self, name):
        return self.held.pop(name, None) is not None


def test_every_running_process_has_its_log_and_is_named_in_each_flight(tmp_path):
    processes = {"mmwave": 11, "configuration_server": 12}
    harness = booted(tmp_path, processes=lambda: dict(processes))
    harness.step(armed=True)
    harness.step(armed=False)  # the cut: the new flight opens with both running
    record = harness.record()
    running = [e for e in record.timeline() if e["event"] == "processes_running"]
    assert running[0]["reason"] == "cut"
    assert running[0]["processes"] == [{"name": "configuration_server", "pid": 12}, {"name": "mmwave", "pid": 11}]
    harness.controller.router.sync()
    for name in processes:
        text = (record.logs_dir / name / "output.log").read_text()
        assert f"flight {record.id} opened (cut)" in text and "earlier output is in flight" in text


def test_software_is_noted_in_each_flight(tmp_path):
    harness = booted(tmp_path)
    harness.controller.housekeeping()
    data = flight_yaml(harness.record().path)
    assert data["software"] == {"source": "deploy_stamp", "summary": "v1-test"}
    assert data["source"] == "v1-test"
    assert harness.controller.status()["software"]["summary"] == "v1-test"


def test_mission_started_names_its_content_and_the_content_is_copied(tmp_path):
    import hashlib

    catalog = tmp_path / "catalog"
    (catalog / "assets" / "sha256").mkdir(parents=True)
    assets = []
    for kind, name, data in (("mission_specification", "mission_specification/m.yaml", b"spec\n"),
                             ("behavior_tree", "behavior_trees/m.xml", b"<root/>\n")):
        digest = hashlib.sha256(data).hexdigest()
        (catalog / "assets" / "sha256" / digest).write_bytes(data)
        assets.append({"asset_id": f"sha256:{digest}", "kind": kind, "logical_name": name})
    entry_hash = "sha256:" + "e" * 64
    (catalog / "catalog.json").write_text(json.dumps({
        "catalog_hash": "sha256:" + "c" * 64, "assets": assets,
        "entries": [{"id": "opti-track-hover", "entry_hash": entry_hash, "assets": assets}]}))
    harness = booted(tmp_path, mission_catalogs=lambda: [catalog])
    harness.step(armed=True)
    harness.inputs.set(mission_active=True, mission_id="opti-track-hover",
                       mission_content=(("catalog_hash", "sha256:" + "c" * 64), ("entry_hash", entry_hash)))
    harness.step()
    harness.controller.housekeeping()
    record = harness.record()
    started = [e for e in record.timeline() if e["event"] == "mission_started"][0]
    assert started["entry_hash"] == entry_hash and started["catalog_hash"] == "sha256:" + "c" * 64
    mission = yaml.safe_load((record.path / "missions" / "opti-track-hover" / "mission.yaml").read_text())
    assert mission["entry_hash"] == entry_hash
    assert (record.path / "missions" / "opti-track-hover" / "behavior_trees" / "m.xml").read_bytes() == b"<root/>\n"
    assert [e for e in record.timeline() if e["event"] == "mission_content_recorded"]


def test_the_feed_s_parameters_land_in_the_open_flight_and_follow_the_cut(tmp_path):
    harness = booted(tmp_path)
    document = {"values": {"/a": 1}, "parameter_set": "tracked/default.yaml", "revision": 1,
                "source_file_sha256": "f" * 64, "pending_boot_values": {}}
    harness.controller.parameters.on_active_set(document)
    first = harness.record()
    assert (first.path / "parameters" / "active.yaml").is_file()
    harness.step(armed=True)
    harness.step(armed=False)
    second = harness.record()
    assert second is not first and (second.path / "parameters" / "active.yaml").is_file()


def test_an_unhealthy_recording_holds_arming_until_it_is_healthy(tmp_path):
    holds = FakeHolds()
    harness = booted(tmp_path, arming_holds=holds)
    harness.controller.housekeeping()
    assert holds.held == {}  # recording, enough disk, nothing required
    harness.free = 3_000_000_000  # below the 5 GB the gate wants
    harness.clock.advance(1.1)
    harness.controller.housekeeping()
    assert "below 5.0 GB" in holds.held["recording"]
    status = harness.controller.status()["recording_health"]
    assert status["healthy"] is False and status["arming_held"] is True
    assert [e for e in harness.record().timeline() if e["event"] == "recording_unhealthy"]
    # A mission running (perched on the cable): never held, so it can arm to leave.
    harness.inputs.set(mission_active=True, mission_id="m")
    harness.clock.advance(1.1)
    harness.controller.housekeeping()
    assert holds.held == {}
    harness.inputs.set(mission_active=False, mission_id="")
    harness.free = 100_000_000_000
    harness.clock.advance(1.1)
    harness.controller.housekeeping()
    assert holds.held == {}
    assert harness.controller.status()["recording_health"]["healthy"] is True


def test_the_gate_only_reports_on_sim_and_hil(tmp_path):
    holds = FakeHolds()
    harness = booted(tmp_path, profile="sim", arming_holds=holds)
    harness.free = 1_000
    harness.controller.housekeeping()
    assert holds.held == {}
    assert harness.controller.status()["recording_health"]["healthy"] is False


def test_a_stopped_bag_gets_its_message_definitions(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(armed=False)
    harness.step(1.1)  # polls the background stop
    harness.controller.housekeeping()
    assert (first.path / "rosbag_definitions.json").is_file()


def test_an_idle_flight_is_split_and_quiet_idle_flights_go_when_storage_is_short(tmp_path, monkeypatch):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(60.0)
    assert harness.record() is first  # far from the split time
    harness.step(1800.0)
    second = harness.record()
    assert second is not first
    assert flight_yaml(first.path)["end_reason"] == "idle_split"
    assert flight_yaml(second.path)["start_reason"] == "idle_split"
    # Armed, held by a mission or in the air: never split, however long.
    harness.step(armed=True)
    harness.step(4000.0)
    assert harness.record() is second
    harness.step(armed=False)  # a normal cut
    third = harness.record()
    harness.inputs.set(mission_active=True, mission_id="m")
    harness.step(4000.0)
    assert harness.record() is third
    harness.inputs.set(mission_active=False, mission_id="")
    harness.step(60.0)
    assert harness.record() is third  # quiet for the quiet time first
    harness.step(200.0)
    assert harness.record() is not third
    # Storage short on an aircraft profile: the quiet idle flight goes unpulled,
    # the flight that was armed stays until it is pulled.
    monkeypatch.setenv("III_FLIGHT_DATA_MAX_BYTES", "1")
    harness.controller._next_retention = 0.0
    harness.controller.housekeeping()
    remaining = [span.id for span in harness.flights()]
    assert first.id not in remaining
    assert second.id in remaining and third.id in remaining


# -- the daemon's stop (SIGTERM) -------------------------------------------------------


def test_a_daemon_stop_holds_the_recording_and_closes_the_flight_with_one_finalized_bag(tmp_path):
    harness = booted(tmp_path)
    record = harness.record()
    harness.controller.begin_daemon_stop("SIGTERM", {"operation": "daemon_restart", "requested_by": "cli"})
    assert ("hold",) in harness.recorder.calls
    # Nothing cuts any more, even a disarm.
    harness.step(armed=True)
    harness.step(armed=False)
    assert harness.record() is record
    harness.controller.close("daemon_stop")

    timeline = read_timeline(record.timeline_path)
    names = [event["event"] for event in timeline]
    assert names.count("recording_started") == 1 and names.count("recording_stopped") == 1
    stopping = [event for event in timeline if event["event"] == "daemon_stopping"][0]
    assert stopping["signal"] == "SIGTERM" and stopping["operation"] == "daemon_restart"
    assert flight_yaml(record.path)["end_reason"] == "daemon_stop"
    assert [c[0] for c in harness.recorder.calls].count("start") == 1


# -- the operator's cut, power-off and repairs ---------------------------------------------


def test_an_operator_cut_closes_the_flight_cleanly_and_is_refused_while_armed(tmp_path):
    harness = booted(tmp_path)
    harness.step(armed=True)
    refused = harness.controller.request_cut(note="battery swap")
    assert refused == {"ok": False, "code": "FLIGHT_CUT_REFUSED", "error": "the aircraft is armed: disarm first"}
    harness.step(armed=False)  # the disarm cuts on its own
    first = harness.record()
    harness.inputs.set(mission_active=True, mission_id="reach-charge-leave")
    assert "mission reach-charge-leave is active" in harness.controller.request_cut()["error"]
    harness.inputs.set(mission_active=False)

    reply = harness.controller.request_cut(note="battery swap", requested_by={"kind": "cli"})

    second = harness.record()
    assert reply["ok"] is True and reply["closed"] == first.id and reply["opened"] == second.id
    old, new = flight_yaml(first.path), flight_yaml(second.path)
    assert old["end_reason"] == "operator_cut" and new["start_reason"] == "operator_cut"
    closed = [e for e in read_timeline(first.timeline_path) if e["event"] == "flight_closed"][0]
    assert closed["note"] == "battery swap" and closed["requested_by"] == {"kind": "cli"}
    # A cut is a split of the boot's recording; the closed flight's bag is reindexed before the reply.
    assert harness.recorder.calls[-1][0] == "split"
    assert first.rosbag_dir in harness.reindexed


def test_an_operator_cut_without_a_flight_is_refused(tmp_path):
    harness = Harness(tmp_path)
    harness.controller.start()
    assert harness.controller.request_cut()["code"] == "FLIGHT_CUT_NO_FLIGHT"


def test_a_not_flown_disarmed_flight_ended_by_power_off_is_no_error(tmp_path):
    profile_root = tmp_path / "flight-data" / "real"
    ground = FlightRecord.open(profile_root, profile="real", reason="iii_boot", now=START - timedelta(hours=1))
    ground.event("armed", at=START - timedelta(minutes=55))
    ground.event("disarmed", at=START - timedelta(minutes=54))
    ground.event("node_started", at=START - timedelta(minutes=53), node="tf")

    harness = Harness(tmp_path)
    harness.controller.start()

    data = flight_yaml(ground.path)
    assert data["cut_off"] is True and data["cut_off_kind"] == "ended_by_power_off" and data["flown"] is False
    timeline = read_timeline(ground.timeline_path)
    names = [e["event"] for e in timeline]
    assert "error" not in names and "flight_ended_by_power_off" in names
    assert timeline[-1]["event"] == "flight_closed" and timeline[-1]["t"].startswith("2026-12-02T13:09:10")


def test_a_daemon_start_moves_the_live_recording_into_its_flight_and_repairs_it(tmp_path):
    import json
    import struct

    from iii_drone_supervision.flight_data import recorder as recorder_module

    profile_root = tmp_path / "flight-data" / "real"
    cut_off = FlightRecord.open(profile_root, profile="real", reason="iii_boot", now=START - timedelta(hours=1))
    cut_off.event("node_started", at=START - timedelta(minutes=40), node="tf")
    cut_off.rosbag_dir.mkdir()
    live = profile_root / ".recording" / "2026-12-02_13-02-10Z"
    (live / live.name).mkdir(parents=True)
    header = bytes([1]) + struct.pack("<Q", 8) + struct.pack("<I", 0) + struct.pack("<I", 0)
    payload = b"\x05" * 64
    chunk = bytes([6]) + struct.pack("<Q", 8 * 3 + 4 + 4 + 4 + 8 + len(payload)) + struct.pack("<QQQI", 1, 2, 64, 0) \
        + struct.pack("<I", 4) + b"zstd" + struct.pack("<Q", len(payload)) + payload
    (live / live.name / f"{live.name}_0.mcap").write_bytes(recorder_module.MCAP_MAGIC + header + chunk + chunk[:30])
    (live / "owner.json").write_text(json.dumps({"target": f"{cut_off.path.relative_to(profile_root)}/rosbag"}))

    harness = Harness(tmp_path)
    harness.controller.start()

    moved = cut_off.rosbag_dir / f"{live.name}_0.mcap"
    assert recorder_module.mcap_complete(moved) and not live.exists()
    data = flight_yaml(cut_off.path)
    assert data["cut_off_repaired"] is True
    names = [e["event"] for e in read_timeline(cut_off.timeline_path)]
    assert "recording_recovered" in names and "rosbag_repaired" in names
    assert harness.reindexed == [cut_off.rosbag_dir]
