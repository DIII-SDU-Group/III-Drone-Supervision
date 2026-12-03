"""The system daemon's flight data module end to end, with fakes for PX4,
ROS, the recorder and the journal (docs/flight-data.md)."""

from __future__ import annotations

import asyncio
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from iii_drone_supervision.flight_data import layout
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
KEEP = {
    "real": ["configuration_server", "tf", "charger_gripper", "pl_mapper"],
    "opti_track": ["configuration_server", "tf"],
    "sim": ["configuration_server", "tf"],
}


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
    def __init__(self, link, *, profile_root, flights, on_event, gate):
        self.link = link
        self.profile_root = profile_root
        self.flights = flights
        self.on_event = on_event
        self.gate = gate
        self.calls = []
        self.state = {"state": "idle", "blocking": False, "file": None, "progress": None,
                      "size_bytes": None, "eta_seconds": None, "detail": "idle"}

    def start(self):
        self.calls.append(("start",))

    def stop(self):
        self.calls.append(("stop",))

    def status(self):
        return dict(self.state)

    def request_after_cut(self, flight_id):
        self.calls.append(("request_after_cut", flight_id))

    def cancel(self, reason="armed"):
        self.calls.append(("cancel", reason))

    def pause_backfill(self, reason):
        self.calls.append(("pause_backfill", reason))

    def resume_backfill(self):
        self.calls.append(("resume_backfill",))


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

    def handover(self, bag_dir, output_log, *, wait=True):
        self.calls.append(("handover", Path(bag_dir), Path(output_log), wait))
        old, self.active = self.active, Path(bag_dir)
        self._record_into(self.active)
        events = [RecorderEvent("recording_started", Path(bag_dir), {"bag": Path(bag_dir).name})]
        stopped = RecorderEvent("recording_stopped", old, {"bag": old.name})
        if wait:
            events.append(stopped)
        else:
            self.pending.append(stopped)
        return events

    def stop(self, timeout_s=None):
        self.calls.append(("stop",))
        events, self.pending = self.pending, []
        if self.active is not None:
            events.append(RecorderEvent("recording_stopped", self.active, {"bag": self.active.name}))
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
    def __init__(self, tmp_path, *, profile="real", auto_stop="1", download_when=None, recorder_factory=None,
                 clock_settled=True, boot_id="boot-1"):
        self.clock = Clock()
        self.clock_settled = clock_settled
        self.boot_id = boot_id
        self.link = FakeLink()
        self.inputs = FakeInputs()
        self.journal = FakeJournal()
        self.submitted = []
        self.running = set()
        self.recorders = []
        self.downloaders = []
        self.reindexed = []
        environ = {"III_AUTO_STOP_AFTER_FLIGHT": auto_stop}
        if profile:
            environ["III_SYSTEM_PROFILE"] = profile
        if download_when:
            environ["III_PX4_LOG_DOWNLOAD_WHEN"] = download_when

        def make_recorder(manifest):
            recorder = FakeRecorder(manifest)
            self.recorders.append(recorder)
            return recorder

        def make_downloader(link, **kwargs):
            downloader = FakeDownloader(link, **kwargs)
            self.downloaders.append(downloader)
            return downloader

        def submit(request):
            self.submitted.append(request)
            stopped = sorted(entity for entity in self.running if entity not in request["keep_running"])
            kept = sorted(entity for entity in self.running if entity in request["keep_running"])
            self.running -= set(stopped)
            return {"ok": True, "result": {"success": True, "stopped": stopped, "kept": kept}}

        self.root = tmp_path / "flight-data"
        self.controller = FlightDataController(
            root=self.root,
            environ=environ,
            running_entities=lambda: set(self.running),
            keep_running=lambda name: KEEP[name],
            submit=submit,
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
            host="iii",
            reindex=lambda bag: self.reindexed.append(Path(bag)) or True,
            disk_usage=lambda _path: SimpleNamespace(free=100_000_000_000),
            threads=False,
            spawn=lambda target, *args: target(*args),
            clock_state=lambda: SimpleNamespace(
                applicable=True, settled=self.clock_settled,
                detail="synchronized to ntp" if self.clock_settled else "chrony is not synchronized (Not synchronised)",
            ),
            boot_id=lambda: self.boot_id,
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


def events(path: Path) -> list[str]:
    return [event["event"] for event in read_timeline(Path(path) / layout.TIMELINE_FILE)]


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

    assert set(status) == {"root", "profile", "flight", "last_flight", "recording", "px4_link", "px4_log", "auto_stop",
                           "storage", "error"}
    assert status["root"] == str(harness.root) and status["profile"] == "real"
    assert set(status["flight"]) == {
        "id", "dir", "started_at", "start_reason", "armed", "in_air", "takeoffs", "airborne_seconds",
        "missions", "mission_active", "mission_id", "custom_operation_active", "gripper_closed",
        "cut_hold", "flown", "clock_synchronized",
    }
    assert status["flight"]["armed"] is True
    assert status["flight"]["mission_active"] is True and status["flight"]["mission_id"] == "opti-track-hover"
    assert status["flight"]["missions"] == ["opti-track-hover"]
    assert set(status["recording"]) == {"active", "pid", "bag_dir", "size_bytes", "topic_count", "started_at", "error"}
    assert status["recording"]["active"] is True
    assert set(status["px4_link"]) == {"connected", "armed", "in_air", "landed_state", "error"}
    assert status["px4_log"]["state"] == "idle"
    assert status["auto_stop"] == {"enabled": True, "keep_running": KEEP["real"], "last": None}
    assert set(status["storage"]) == {"used_bytes", "budget_bytes", "min_free_bytes", "free_bytes"}
    assert status["storage"]["free_bytes"] == 100_000_000_000

    # The Runtime API's contract reads it as is.
    contracts = pytest.importorskip("iii_drone_contracts")
    parsed = contracts.FlightDataStatus.model_validate(status)
    assert parsed.flight.id == harness.record().id


# -- cuts ---------------------------------------------------------------------------


def test_a_flight_cut_hands_everything_over_to_the_next_flight(tmp_path):
    harness = booted(tmp_path)
    harness.running = {"mission_executor", "maneuver_controller", "micro_ros_agent", "pl_mapper", "tf"}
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
    assert old["rosbag"] == {"directories": ["rosbag"], "size_bytes": 1234, "topic_count": 7, "manifest": "real"}
    assert events(first.path)[:7] == [
        "flight_opened", "recording_started", "armed", "takeoff", "landed", "disarmed", "flight_closed",
    ]
    # The new bag started before the old one stops (in the background).
    assert harness.recorder.calls[-1] == (
        "handover", second.path / "rosbag", second.path / "logs" / "ros2_bag" / "output.log", False
    )
    assert "recording_stopped" not in events(first.path)
    harness.step(1.0)
    assert events(first.path)[-1] == "recording_stopped"
    assert events(second.path) == ["flight_opened", "recording_started"]

    # Node logs follow the open flight.
    harness.controller.write_log("pl_mapper", "after the cut\n")
    harness.controller.router.sync()
    assert (second.path / "logs" / "pl_mapper" / "output.log").read_text() == "after the cut\n"

    # The newest PX4 log first, then the auto stop of everything but the keep list.
    assert ("request_after_cut", first.id) in harness.downloader.calls
    assert harness.submitted == [
        {"command": "auto_stop", "keep_running": KEEP["real"], "reason": "auto stop after flight"}
    ]
    auto_stop = [e for e in read_timeline(first.path / layout.TIMELINE_FILE) if e["event"] == "auto_stop"]
    assert auto_stop[0]["stopped"] == ["maneuver_controller", "micro_ros_agent", "mission_executor"]
    assert auto_stop[0]["kept"] == ["pl_mapper", "tf"]
    last = harness.controller.status()["auto_stop"]["last"]
    assert last["result"] == "ok" and last["stopped"] == auto_stop[0]["stopped"]

    # The journal is copied into the closed flight, then (every 30 s) into the new one.
    harness.controller.housekeeping()
    assert harness.journal.copies[-1][0] == first.path / "logs"
    harness.clock.advance(31.0)
    harness.controller.housekeeping()
    assert harness.journal.copies[-1][0] == second.path / "logs"


def test_auto_stop_is_off_unless_configured(tmp_path):
    harness = booted(tmp_path, profile="sim", auto_stop="0")
    harness.step(armed=True)
    harness.step(armed=False)

    assert harness.submitted == []
    assert harness.controller.status()["auto_stop"]["enabled"] is False
    assert "auto_stop" not in events(harness.flights("sim")[0].path)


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
    assert harness.submitted == []

    harness.inputs.set(mission_active=False, mission_id="")
    harness.step()
    assert harness.record() is not first
    assert flight_yaml(first.path)["end_reason"] == "cut"
    assert "mission_ended" in events(first.path)
    assert len(harness.submitted) == 1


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


def test_the_download_gate_waits_for_the_link_nodes_on_real(tmp_path):
    harness = booted(tmp_path)
    gate = harness.downloader.gate
    harness.running = {"mission_executor", "tf"}
    harness.step()
    assert gate() is False  # disarmed, but the mission graph runs

    harness.running = {"tf", "configuration_server"}
    harness.step()
    assert gate() is True
    harness.step(armed=True)
    assert gate() is False
    harness.link.connected = False
    harness.link.armed = False
    assert gate() is False


def test_the_download_gate_is_only_disarmed_on_sim(tmp_path):
    harness = booted(tmp_path, profile="sim", auto_stop="0")
    harness.running = {"mission_executor"}
    harness.step()

    assert harness.controller.download_when() == "disarmed"
    assert harness.downloader.gate() is True


def test_commands_are_refused_while_the_newest_px4_log_downloads(tmp_path):
    harness = booted(tmp_path)
    harness.downloader.state.update(
        state="downloading", blocking=True, file="2026-12-02_14-03-01Z.ulg",
        progress=0.4, size_bytes=16_000_000, eta_seconds=42.0,
    )

    refusal = harness.controller.command_gate("boot")
    assert refusal["ok"] is False and refusal["code"] == PX4_LOG_DOWNLOAD_IN_PROGRESS
    assert "2026-12-02_14-03-01Z.ulg, 40 % of 16.0 MB, about 42 s left" in refusal["error"]
    assert refusal["px4_log"]["blocking"] is True
    assert harness.controller.command_gate("stop") is None

    class Manager:
        calls = []

        def boot(self, profile, reason=None):
            self.calls.append(profile)
            return {"booted": True}

    manager = Manager()
    for command in ("boot", "start", "restart", "shutdown", "kill_session"):
        response = asyncio.run(_handle_request(manager, {"command": command, "profile": "real"}, harness.controller))
        assert response["code"] == PX4_LOG_DOWNLOAD_IN_PROGRESS, command
    assert manager.calls == []

    harness.downloader.state.update(blocking=False, state="idle")
    response = asyncio.run(_handle_request(manager, {"command": "boot", "profile": "real"}, harness.controller))
    assert response == {"ok": True, "result": {"booted": True}}


def test_a_command_pauses_the_backfill_and_it_resumes_once_stopped_again(tmp_path):
    harness = booted(tmp_path)
    harness.downloader.state.update(state="backfilling", blocking=False, file="old.ulg")

    assert harness.controller.command_gate("start") is None
    assert ("pause_backfill", "'start' requested") in harness.downloader.calls

    harness.running = {"mission_executor"}
    harness.step(60.0)
    assert ("resume_backfill",) not in harness.downloader.calls
    harness.running = {"tf"}
    harness.step(1.0)
    assert ("resume_backfill",) in harness.downloader.calls


def test_px4_log_events_land_in_their_flight(tmp_path):
    harness = booted(tmp_path)
    flight = harness.record()
    on_event = harness.downloader.on_event
    early = "2026-12-02_13-55-00Z.ulg"  # PX4 booted before III

    on_event("px4_log_download_started", flight.id, {"file": early, "size": 100, "first": True})
    assert flight_yaml(flight.path)["px4_logs"] == [{"file": early, "size": 100, "state": "downloading"}]
    on_event("px4_log_staged", flight.id, {"file": early, "size": 100, "seconds": 1.0})
    assert flight_yaml(flight.path)["px4_logs"] == [{"file": early, "size": 100, "state": "staged"}]
    timeline = read_timeline(flight.path / layout.TIMELINE_FILE)
    assert [e["event"] for e in timeline][-3:] == [
        "px4_log_download_started", "px4_log_staged", "px4_log_started_before_flight",
    ]
    assert timeline[-1]["log_start"] == "2026-12-02T13:55:00Z"

    on_event("px4_log_download_failed", flight.id, {"file": "x.ulg", "size": 5, "error": "cancelled: armed", "cancelled": True})
    assert {"file": "x.ulg", "size": 5, "state": "pending"} in flight_yaml(flight.path)["px4_logs"]
    # A log no flight claims has no record to write.
    on_event("px4_log_staged", None, {"file": "y.ulg", "size": 1})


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


def test_the_summary_takes_the_bag_size_once_its_background_stop_finalized_it(tmp_path):
    harness = booted(tmp_path)
    first = harness.record()
    harness.step(armed=True)
    harness.step(in_air=True)
    harness.step(30.0, in_air=False)
    harness.step(armed=False)
    assert harness.record() is not first
    # Noted at the cut while ros2 bag was still writing; it then flushes the rest.
    assert flight_yaml(first.path)["rosbag"]["size_bytes"] == 1234
    with (first.path / "rosbag" / "rosbag_0.mcap").open("ab") as bag:
        bag.write(b"\0" * 766)
    harness.step(1.0)  # the next recorder poll reports the background stop

    assert flight_yaml(first.path)["rosbag"]["size_bytes"] == 2000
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


def test_retention_runs_at_each_open_and_never_takes_the_open_flight(tmp_path, monkeypatch):
    monkeypatch.setenv("III_FLIGHT_DATA_MAX_BYTES", "1")
    harness = booted(tmp_path)
    harness.step(armed=True)
    harness.step(armed=False)
    first, second = harness.flights()
    (first.path / "big.bin").write_bytes(b"x" * 1000)

    harness.controller.housekeeping()

    remaining = [span.id for span in harness.flights()]
    assert remaining == [second.id]
    assert harness.controller.status()["storage"]["used_bytes"] is not None


def test_px4_log_download_message_names_file_progress_and_time_left():
    assert px4_log_download_message(
        {"file": "a.ulg", "progress": 0.5, "size_bytes": 2_000_000, "eta_seconds": 9.6}
    ) == "PX4 log still downloading: a.ulg, 50 % of 2.0 MB, about 10 s left; try again once it is staged"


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
    assert harness.recorder.calls[-2] == ("stop",)
    assert harness.recorder.calls[-1] == (
        "start", record.path / "rosbag", record.path / "logs" / "ros2_bag" / "output.log"
    )
    assert harness.controller._gate() is True
    assert harness.controller.status()["flight"]["clock_synchronized"] is True
    # Nothing ran in the open flight before the step: its stale-stamped bag
    # is dropped and the restarted recording takes ``rosbag``.
    dropped = [e for e in read_timeline(record.timeline_path) if e["event"] == "recording_dropped"]
    assert [e["bag"] for e in dropped] == ["rosbag"]
    assert sorted(p.name for p in record.path.iterdir() if p.name.startswith("rosbag")) == ["rosbag"]
    # The flown first flight keeps its bag.
    assert (profile / "2026-12-02" / ids[0] / "rosbag").is_dir()
    assert first_data["rosbag"]["directories"] == ["rosbag"]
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
