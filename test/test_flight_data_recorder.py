import json
from pathlib import Path
import os
import signal
import struct
import subprocess
from types import SimpleNamespace

import re

import pytest
import yaml

from iii_drone_supervision.flight_data import recorder
from iii_drone_supervision.flight_data.recorder import (
    BagRecorder,
    ManifestError,
    RecordingManifest,
    build_record_command,
    load_manifest,
    parse_manifest,
    qos_overrides_yaml,
    restart_backoff_s,
)


MANIFEST_DIR = Path(__file__).resolve().parents[1] / "config" / "recording"


class FakeProcess:
    def __init__(self, pid, command, stdout, ignore=()):
        self.pid = pid
        self.command = command
        self.returncode = None
        self.ignore = set(ignore)
        self.signals = []
        if "--output" in command:
            output = Path(command[command.index("--output") + 1])
        else:  # flight_recorder: the bag folder is in its parameter file
            parameters = yaml.safe_load(Path(command[command.index("--params-file") + 1]).read_text())
            output = Path(parameters["/rosbag2_recorder"]["ros__parameters"]["storage"]["uri"])
        output.mkdir()
        self.output = output
        self.index = 0
        self._open_file()
        stdout.write(b"[INFO] [rosbag2_recorder]: Subscribed to topic '/tf'\n")
        stdout.write(b"[INFO] [rosbag2_recorder]: Subscribed to topic '/rosout'\n")
        stdout.flush()

    def _file(self):
        return self.output / f"{self.output.name}_{self.index}.mcap"

    def _open_file(self):
        self._file().write_bytes(_mcap(2, closed=False))

    def _close_file(self):
        self._file().write_bytes(_mcap(2, closed=True))

    def split(self):
        self._close_file()
        self.index += 1
        self._open_file()

    def crash(self, returncode):
        """Died without closing its file (no footer, a torn last record)."""
        self._file().write_bytes(_mcap(2, closed=False) + b"\x06" + b"\x01" * 20)
        self.returncode = returncode

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.returncode is None:
            raise subprocess.TimeoutExpired(self.command, timeout)
        return self.returncode

    def receive(self, signum):
        self.signals.append(signum)
        if signum == signal.SIGKILL:
            self.returncode = -signum
            return
        if signum not in self.ignore:
            self.returncode = -signum
            if signum == signal.SIGINT:
                self._close_file()
                (self.output / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")


class Harness:
    def __init__(self, ignore=()):
        self.time = 1000.0
        self.processes = []
        self.ignore = ignore
        self.spawned = []
        self.runs = []
        self.splits = 0

    def split_call(self, timeout):
        self.splits += 1
        live = [process for process in self.processes if process.returncode is None]
        if not live:
            return False, "no recorder"
        live[-1].split()
        return True, ""

    def popen(self, command, **kwargs):
        assert kwargs["start_new_session"] is True
        assert kwargs["stderr"] == subprocess.STDOUT
        process = FakeProcess(4000 + len(self.processes), command, kwargs["stdout"], self.ignore)
        self.processes.append(process)
        return process

    def killpg(self, pid, signum):
        for process in self.processes:
            if process.pid == pid:
                process.receive(signum)

    def run(self, command, **kwargs):
        self.runs.append(command)
        (Path(command[3]) / "metadata.yaml").write_text("reindexed\n")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    def recorder(self, manifest=None, **kwargs):
        # ros2 bag record unless a test names flight_recorder.
        kwargs.setdefault("recorder_executable", lambda: None)
        kwargs.setdefault("split_call", self.split_call)
        kwargs.setdefault("sleep", lambda seconds: None)
        return BagRecorder(
            manifest or recorder.fallback_manifest("sim"),
            clock=lambda: self.time,
            popen=self.popen,
            killpg=self.killpg,
            run=self.run,
            spawn=lambda function, *args: self.spawned.append((function, args)) or function(*args),
            **kwargs,
        )


def test_installed_manifests_parse():
    for profile in ("sim", "hil", "real", "opti_track"):
        manifest = parse_manifest(yaml.safe_load((MANIFEST_DIR / f"{profile}.yaml").read_text()), profile)
        assert manifest.profile == profile
    opti_track = load_manifest("opti_track")
    assert not opti_track.all_topics
    assert re.search(opti_track.regex, "/mission/modes/opti_track_hover/status")
    assert "/mission/status" in opti_track.topics
    sim = load_manifest("sim")
    assert sim.all_topics and sim.include_hidden_topics and sim.exclude_regex
    # Every all-topics profile leaves out the transports and the SIM's diagnostic depth camera,
    # and keeps the radar, the perception outputs and PX4.
    for profile in ("sim", "hil", "real"):
        source = parse_manifest(yaml.safe_load((MANIFEST_DIR / f"{profile}.yaml").read_text()), profile)
        exclude = re.compile(source.exclude_regex)
        for topic in ("/depth_camera/points", "/sensor/cable_camera/image_raw/compressed"):
            assert exclude.search(topic), (profile, topic)
        for topic in ("/sensor/mmwave/points", "/sensor/mmwave/points_full", "/perception/pl_mapper/points_est",
                      "/perception/pl_mapper/transformed_points", "/fmu/out/vehicle_odometry", "/tf"):
            assert not exclude.search(topic), (profile, topic)
    # HIL: the Pi records the coarse simulation clock, not Gazebo's 250 Hz /clock (its only /clock
    # subscriber); SIM bags keep /clock (bag tools read it).
    def source_exclude(profile):
        return re.compile(parse_manifest(yaml.safe_load((MANIFEST_DIR / f"{profile}.yaml").read_text()),
                                         profile).exclude_regex)
    assert source_exclude("hil").search("/clock") and not source_exclude("hil").search("/simulation/clock_coarse")
    assert not source_exclude("sim").search("/clock")
    # The pre-arm recording gate's topics, and the configuration feed recorded.
    for profile in ("sim", "hil", "real", "opti_track"):
        required = dict(parse_manifest(yaml.safe_load((MANIFEST_DIR / f"{profile}.yaml").read_text()), profile).required_topics)
        assert required["/fmu/out/vehicle_local_position"] == "px4_msgs/msg/VehicleLocalPosition"
    source = parse_manifest(yaml.safe_load((MANIFEST_DIR / "opti_track.yaml").read_text()), "opti_track")
    assert "/configuration/configuration_server/parameter_updates" in source.topics
    # The transit following error and the controller's failure reason are in every aircraft bag
    # (real and hil record all topics).
    for topic in ("/control/maneuver_controller/reference_stream", "/control/maneuver_controller/goal_rejections",
                  "/fmu/out/vehicle_odometry", "/rosout"):
        assert topic in source.topics, topic


def test_every_aircraft_manifest_records_what_a_flight_investigation_needs():
    """docs/flight-record-diagnosability-audit-2026-12-12.md: the record alone must explain the flight."""
    from iii_drone_supervision.flight_data.recorder import DIAGNOSTIC_TOPICS, records_topic

    for profile in ("real", "opti_track", "hil", "sim"):
        manifest = parse_manifest(yaml.safe_load((MANIFEST_DIR / f"{profile}.yaml").read_text()), profile)
        missing = [topic for topic in DIAGNOSTIC_TOPICS if not records_topic(manifest, topic)]
        assert not missing, (profile, missing)
    opti_track = parse_manifest(yaml.safe_load((MANIFEST_DIR / "opti_track.yaml").read_text()), "opti_track")
    # Every action's goal status and feedback (hidden topics), every lifecycle transition.
    for topic in ("/mission/custom_operation/run_operation/_action/status",
                  "/control/maneuver_controller/hover/_action/feedback",
                  "/control/maneuver_controller/maneuver_controller/transition_event"):
        assert records_topic(opti_track, topic), topic
    # Not the 100 Hz PX4 internals (in the ULog), nor images anywhere.
    for topic in ("/fmu/out/sensor_combined", "/fmu/out/vehicle_imu", "/_hidden/other"):
        assert not records_topic(opti_track, topic), topic
    real = parse_manifest(yaml.safe_load((MANIFEST_DIR / "real.yaml").read_text()), "real")
    assert not records_topic(real, "/sensor/cable_camera/image_raw", "sensor_msgs/msg/Image")
    assert not records_topic(real, "/depth_camera/points")


def test_required_topics_must_name_their_types():
    with pytest.raises(ManifestError):
        parse_manifest({"all_topics": True, "required_topics": ["/a"]})
    with pytest.raises(ManifestError):
        parse_manifest({"all_topics": True, "required_topics": {"/a": "NoType"}})


def test_load_manifest_of_an_unknown_profile_falls_back():
    with pytest.raises(ManifestError):
        load_manifest("nonexistent")
    with pytest.raises(ManifestError):
        load_manifest("")
    manifest, error = recorder.load_manifest_or_fallback("nonexistent")
    assert manifest.all_topics and "nonexistent" in error


@pytest.mark.parametrize(
    "document, message",
    [
        ([], "mapping"),
        ({"topics": "x"}, "list"),
        ({"topics": ["relative"]}, "absolute"),
        ({"all_topics": False}, "records nothing"),
        ({"topics": ["/a"], "exclude_regex": "x"}, "needs all_topics or regex"),
        ({"regex": "("}, "invalid"),
    ],
)
def test_parse_manifest_rejects(document, message):
    with pytest.raises(ManifestError, match=message):
        parse_manifest(document)


def test_all_topics_command_excludes_images():
    command = build_record_command(recorder.fallback_manifest("sim"), Path("/f/rosbag"), Path("/f/q.yaml"))
    assert command == [
        "ros2", "bag", "record",
        "--storage", "mcap",
        "--storage-preset-profile", "zstd_fast",
        "--max-bag-duration", "3600",
        "--polling-interval", "100",
        "--all-topics",
        "--exclude-topic-types", "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage",
        "--exclude-regex", "(/compressed|/compressedDepth|/theora|/zstd)$",
        "--include-hidden-topics",
        "--qos-profile-overrides-path", "/f/q.yaml",
        "--output", "/f/rosbag",
    ]


def test_topic_list_and_regex_become_one_regex():
    manifest = RecordingManifest(topics=("/a/b", "/fmu/in/vehicle_command"), regex="^/mission/modes/[^/]+/status$")
    command = build_record_command(manifest, Path("/f/rosbag"))
    selection = command[command.index("--regex") + 1]
    assert selection == "^(/a/b|/fmu/in/vehicle_command)$|^/mission/modes/[^/]+/status$"
    assert "--topics" not in command and "--qos-profile-overrides-path" not in command
    import re

    pattern = re.compile(selection)
    assert pattern.search("/a/b") and pattern.search("/mission/modes/ot_hover/status")
    assert not pattern.search("/a/b/c") and not pattern.search("/mission/modes/x/y/status")


def test_topic_list_only_uses_topics():
    manifest = RecordingManifest(topics=("/a", "/b"))
    assert recorder.topic_selection_arguments(manifest) == ["--topics", "/a", "/b"]


def test_qos_overrides_cover_px4_inputs():
    listed = qos_overrides_yaml(RecordingManifest(topics=("/fmu/in/trajectory_setpoint", "/fmu/out/x")))
    assert yaml.safe_load(listed) == {
        "/fmu/in/trajectory_setpoint": {
            "history": "keep_last", "depth": 100, "reliability": "best_effort", "durability": "volatile",
            "deadline": {"sec": 0, "nsec": 0}, "lifespan": {"sec": 0, "nsec": 0}, "liveliness": "automatic",
            "liveliness_lease_duration": {"sec": 0, "nsec": 0}, "avoid_ros_namespace_conventions": False,
        }
    }
    assert qos_overrides_yaml(RecordingManifest(topics=("/a",))) == ""
    everything = yaml.safe_load(qos_overrides_yaml(recorder.fallback_manifest()))
    assert set(everything) == set(recorder.PX4_INPUT_TOPICS)


def test_restart_backoff():
    assert [restart_backoff_s(n) for n in range(0, 8)] == [1, 1, 2, 4, 8, 10, 10, 10]


def _flight(tmp_path, name="F1"):
    """A flight folder as the daemon lays it out: <profile>/<date>/<flight>."""
    return tmp_path / "real" / "2026-12-14" / name


def _log(flight):
    return flight / "logs" / "ros2_bag" / "output.log"


def _live(tmp_path):
    return tmp_path / "real" / ".recording"


def test_start_status_and_stop(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    flight = _flight(tmp_path)
    log = _log(flight)

    events = bag.start(flight / "rosbag", log)

    recording = bag.status()["recording"]
    assert [(e.name, e.bag_dir, e.fields) for e in events] == [
        ("recording_started", flight / "rosbag", {"bag": "rosbag", "recording": recording, "nice": 10}),
    ]
    process = harness.processes[0]
    # One recording per boot: into its live folder, at reduced priority.
    live = _live(tmp_path) / recording
    assert process.command[:3] == ["nice", "-n", "10"]
    assert process.command[-2:] == ["--output", str(live / recording)]
    qos = live / "qos_overrides.yaml"
    assert qos.exists() and process.command[process.command.index("--qos-profile-overrides-path") + 1] == str(qos)
    assert (log.parent / "qos_overrides.yaml").exists()  # a copy for the record
    owner = json.loads((live / "owner.json").read_text())
    assert owner["target"] == "2026-12-14/F1/rosbag" and owner["log"] == "2026-12-14/F1/logs/ros2_bag/output.log"
    status = bag.status()
    assert status["active"] and status["pid"] == 4000 and status["topic_count"] == 2
    assert status["bag_dir"] == str(flight / "rosbag") and status["nice"] == 10
    assert status["size_bytes"] > 0 and status["error"] is None and status["manifest"] == "sim"
    with pytest.raises(RuntimeError):
        bag.start(flight / "rosbag", log)

    stopped = bag.stop()
    assert [(e.name, e.bag_dir, e.fields) for e in stopped] == [
        ("recording_stopped", flight / "rosbag", {"bag": "rosbag", "recording": recording,
                                                   "files": [f"{recording}_0.mcap"]}),
    ]
    assert process.signals == [signal.SIGINT]
    assert not bag.status()["active"]
    # The files moved into the flight, the live folder is gone, the flight's bag has its own metadata.
    assert sorted(p.name for p in (flight / "rosbag").iterdir()) == sorted(["metadata.yaml", f"{recording}_0.mcap"])
    assert not _live(tmp_path).exists()
    assert harness.runs == [["ros2", "bag", "reindex", str(flight / "rosbag"), "-s", "mcap"]]
    assert "Subscribed to topic '/tf'" in log.read_text()


def test_stop_escalates_to_sigterm_then_sigkill(tmp_path):
    harness = Harness(ignore=(signal.SIGINT, signal.SIGTERM))
    bag = harness.recorder(stop_timeout_s=0.01, term_timeout_s=0.01)
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))

    stopped = bag.stop()

    assert harness.processes[0].signals == [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]
    assert "killed" in stopped[0].fields["error"]
    # The killed recorder left its file without a footer: repaired, then reindexed.
    assert [entry["file"] for entry in stopped[0].fields["repaired"]] == stopped[0].fields["files"]
    assert recorder.mcap_complete(flight / "rosbag" / stopped[0].fields["files"][0])
    assert harness.runs == [["ros2", "bag", "reindex", str(flight / "rosbag"), "-s", "mcap"]]


def test_a_cut_splits_the_boots_recording_into_the_flights(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    first, second = _flight(tmp_path, "A"), _flight(tmp_path, "B")
    bag.start(first / "rosbag", _log(first))
    recording = bag.status()["recording"]

    events = bag.split(second / "rosbag", _log(second))

    # The same recorder keeps running: no second process, no gap.
    assert len(harness.processes) == 1 and harness.processes[0].signals == []
    assert harness.splits == 1
    assert [(e.name, e.bag_dir, e.fields) for e in events] == [
        ("recording_stopped", first / "rosbag",
         {"bag": "rosbag", "recording": recording, "files": [f"{recording}_0.mcap"], "split": True}),
        ("recording_started", second / "rosbag",
         {"bag": "rosbag", "recording": recording, "split": True, "pid": 4000}),
    ]
    assert sorted(p.name for p in (first / "rosbag").iterdir()) == sorted(["metadata.yaml", f"{recording}_0.mcap"])
    assert harness.runs == [["ros2", "bag", "reindex", str(first / "rosbag"), "-s", "mcap"]]
    assert bag.status()["bag_dir"] == str(second / "rosbag") and bag.status()["splits"] == 1
    # Each flight has the recorder's output of its own time.
    assert "Subscribed to topic" in _log(first).read_text()
    assert f"recording {recording} continues (pid 4000" in _log(second).read_text()
    assert (_log(second).parent / "qos_overrides.yaml").exists()

    stopped = bag.stop()
    assert [(e.bag_dir, e.fields["files"]) for e in stopped] == [(second / "rosbag", [f"{recording}_1.mcap"])]
    assert sorted(p.name for p in (second / "rosbag").iterdir()) == sorted(["metadata.yaml", f"{recording}_1.mcap"])


def test_a_failed_split_restarts_the_recorder_into_the_new_flight(tmp_path):
    harness = Harness()
    bag = harness.recorder(split_call=lambda timeout: (False, "service not available"))
    first, second = _flight(tmp_path, "A"), _flight(tmp_path, "B")
    bag.start(first / "rosbag", _log(first))

    events = bag.split(second / "rosbag", _log(second))

    assert [(e.name, e.bag_dir) for e in events] == [
        ("recording_stopped", first / "rosbag"), ("recording_started", second / "rosbag"),
    ]
    assert "split failed (service not available); restarted it" in events[0].fields["error"]
    assert harness.processes[0].signals == [signal.SIGINT] and len(harness.processes) == 2


def test_split_without_a_running_recording_starts_one(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    flight = _flight(tmp_path)
    events = bag.split(flight / "rosbag", _log(flight))
    assert [(e.name, e.bag_dir) for e in events] == [("recording_started", flight / "rosbag")]


def test_unexpected_exit_restarts_into_a_sibling_bag_with_backoff(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))
    assert bag.poll() == []

    harness.processes[0].crash(1)
    died = bag.poll()
    assert [e.name for e in died] == ["recording_stopped"]
    assert "exited with status 1" in died[0].fields["error"]
    assert died[0].fields["repaired"][0]["dropped_bytes"] > 0  # its footerless file closed
    assert harness.runs == [["ros2", "bag", "reindex", str(flight / "rosbag"), "-s", "mcap"]]
    status = bag.status()
    assert not status["active"] and status["restart_in_s"] == 1.0 and "status 1" in status["error"]

    harness.time += 0.5
    assert bag.poll() == []
    harness.time += 0.5
    restarted = bag.poll()
    assert [(e.name, e.fields["bag"], e.fields["restart"]) for e in restarted] == [("recording_started", "rosbag_2", True)]

    # A quick second death doubles the back-off; the third bag is rosbag_3.
    harness.processes[1].crash(1)
    bag.poll()
    assert bag.status()["restart_in_s"] == 2.0
    harness.time += 2
    assert bag.poll()[0].fields["bag"] == "rosbag_3"

    # A healthy run resets the back-off.
    harness.time += 120
    harness.processes[2].crash(-9)
    assert "killed by signal 9" in bag.poll()[0].fields["error"]
    assert bag.status()["restart_in_s"] == 1.0


def test_stop_cancels_a_pending_restart(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))
    harness.processes[0].crash(1)
    bag.poll()
    assert bag.stop() == []
    harness.time += 100
    assert bag.poll() == [] and len(harness.processes) == 1


def test_a_held_recorder_never_restarts(tmp_path):
    """The daemon stops (SIGTERM): an exit from now on starts no new bag."""
    harness = Harness()
    bag = harness.recorder()
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))
    bag.hold()
    harness.processes[0].crash(-15)
    assert [e.name for e in bag.poll()] == ["recording_stopped"]
    harness.time += 100
    assert bag.poll() == [] and len(harness.processes) == 1
    assert bag.split(_flight(tmp_path, "B") / "rosbag", _log(_flight(tmp_path, "B"))) == []
    assert bag.status()["restart_in_s"] is None and "restarting" not in bag.status()["error"]


def test_start_failure_schedules_a_restart(tmp_path):
    harness = Harness()

    def failing_popen(command, **kwargs):
        raise FileNotFoundError("ros2")

    bag = BagRecorder(
        recorder.fallback_manifest(), clock=lambda: harness.time, popen=failing_popen,
        killpg=harness.killpg, run=harness.run, recorder_executable=lambda: None,
    )
    flight = _flight(tmp_path)
    events = bag.start(flight / "rosbag", _log(flight))
    assert events[0].name == "recording_stopped" and "cannot start" in events[0].fields["error"]
    bag._popen = harness.popen
    harness.time += 1
    # The empty folder the failed start claimed is taken: the next sibling.
    assert [e.fields["bag"] for e in bag.poll()] == ["rosbag_2"]


def test_start_into_an_existing_bag_picks_the_next_sibling(tmp_path):
    flight = _flight(tmp_path)
    (flight / "rosbag").mkdir(parents=True)
    harness = Harness()
    events = harness.recorder().start(flight / "rosbag", _log(flight))
    assert events[0].bag_dir == flight / "rosbag_2" and (flight / "rosbag_2").is_dir()


def test_retarget_follows_a_renamed_flight(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    old, new = _flight(tmp_path, "OLD"), _flight(tmp_path, "NEW")
    bag.start(old / "rosbag", _log(old))
    old.rename(new)
    bag.retarget(new / "rosbag", _log(new))
    stopped = bag.stop()
    assert stopped[0].bag_dir == new / "rosbag" and (new / "rosbag" / stopped[0].fields["files"][0]).exists()


def test_reindex_and_bags_needing_it(tmp_path):
    harness = Harness()
    flight = tmp_path / "flight"
    for name in ("rosbag", "rosbag_2", "rosbag_10"):
        (flight / name).mkdir(parents=True)
    (flight / "rosbag" / "bag_0.mcap").write_bytes(b"x")
    (flight / "rosbag" / "metadata.yaml").write_text("ok")
    (flight / "rosbag_2" / "bag_0.mcap").write_bytes(b"x")
    assert [p.name for p in recorder.bag_directories(flight)] == ["rosbag", "rosbag_2", "rosbag_10"]
    assert recorder.bags_needing_reindex(flight) == [flight / "rosbag_2"]
    bag = harness.recorder()
    assert bag.reindex(flight / "rosbag") is False
    assert bag.reindex(flight / "rosbag_10") is False  # no MCAP files
    assert bag.reindex(flight / "rosbag_2") is True
    assert recorder.bags_needing_reindex(flight) == []


def test_power_loss_leftovers_are_reindexed(tmp_path):
    harness = Harness()
    flight = tmp_path / "flight"
    for name in ("rosbag", "rosbag_2", "rosbag_3"):
        (flight / name).mkdir(parents=True)
    # metadata.yaml written but not synced: empty after the power loss.
    (flight / "rosbag" / "rosbag_0.mcap").write_bytes(b"x")
    (flight / "rosbag" / "rosbag_1.mcap").write_bytes(b"")
    (flight / "rosbag" / "metadata.yaml").write_bytes(b"")
    # Nothing recorded reached the card: nothing to reindex.
    (flight / "rosbag_2" / "rosbag_2_0.mcap").write_bytes(b"")
    (flight / "rosbag_3" / "rosbag_3_0.mcap").write_bytes(b"x")
    (flight / "rosbag_3" / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
    assert recorder.bags_needing_reindex(flight) == [flight / "rosbag"]

    assert harness.recorder().reindex(flight / "rosbag") is True
    assert harness.runs == [["ros2", "bag", "reindex", str(flight / "rosbag"), "-s", "mcap"]]
    assert sorted(p.name for p in (flight / "rosbag").iterdir()) == ["metadata.yaml", "rosbag_0.mcap"]
    assert recorder.bags_needing_reindex(flight) == []


def test_the_active_file_is_synced_periodically_and_the_bag_at_stop(tmp_path):
    harness = Harness()
    synced = []
    bag = harness.recorder(sync=synced.append, sync_period_s=5.0)
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))
    live = Path(bag.status()["live_dir"])
    harness.time += 4.0
    bag.poll()
    assert synced == []
    harness.time += 1.0
    bag.poll()
    assert synced == [live / live.name]
    harness.time += 1.0
    bag.poll()
    assert len(synced) == 1
    bag.stop()
    assert synced == [live / live.name, flight / "rosbag"]


def test_an_unexpected_exit_syncs_the_bag(tmp_path):
    harness = Harness()
    synced = []
    bag = harness.recorder(sync=synced.append)
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))
    harness.processes[0].crash(1)
    bag.poll()
    assert synced == [flight / "rosbag"]


def test_sync_bag_fsyncs_every_file_and_the_folder(tmp_path, monkeypatch):
    bag_dir = tmp_path / "rosbag"
    bag_dir.mkdir()
    (bag_dir / "rosbag_0.mcap").write_bytes(b"x")
    (bag_dir / "metadata.yaml").write_text("m")
    synced = []
    real_fsync = os.fsync
    monkeypatch.setattr(recorder.os, "fsync", lambda fd: synced.append(os.readlink(f"/proc/self/fd/{fd}")) or real_fsync(fd))
    recorder.sync_bag(bag_dir)
    assert sorted(synced) == sorted([str(bag_dir), str(bag_dir / "rosbag_0.mcap"), str(bag_dir / "metadata.yaml")])


# -- footerless MCAP files and live recordings left by a power loss -----------------------


def _record(opcode, body):
    return bytes([opcode]) + struct.pack("<Q", len(body)) + body


def _chunk(payload=b"\x07" * 100):
    body = struct.pack("<QQQI", 1, 2, len(payload), 0) + struct.pack("<I", 4) + b"zstd"
    return _record(0x06, body + struct.pack("<Q", len(payload)) + payload)


def _mcap(chunks=3, *, closed=True):
    data = recorder.MCAP_MAGIC + _record(0x01, struct.pack("<I", 4) + b"ros2" + struct.pack("<I", 0))
    data += b"".join(_chunk() for _ in range(chunks))
    if closed:
        data += _record(0x0F, struct.pack("<I", 0)) + _record(0x02, struct.pack("<QQI", 0, 0, 0)) + recorder.MCAP_MAGIC
    return data


def test_repair_mcap_keeps_complete_records_and_closes_the_file(tmp_path):
    whole = _mcap(3, closed=False)
    path = tmp_path / "x_0.mcap"
    path.write_bytes(whole[:-40])  # the last chunk cut short
    result = recorder.repair_mcap(path)
    data = path.read_bytes()
    assert result == {"kept_bytes": len(_mcap(2, closed=False)), "dropped_bytes": len(whole) - 40 - len(_mcap(2, closed=False))}
    assert data == _mcap(2, closed=True)
    assert recorder.mcap_complete(path)
    # A complete file needs nothing; a non-MCAP is left alone.
    assert recorder.repair_mcap(path) is None
    other = tmp_path / "y.mcap"
    other.write_bytes(b"not an mcap")
    assert recorder.repair_mcap(other) is None and other.read_bytes() == b"not an mcap"


def test_repair_mcap_drops_a_zero_filled_tail(tmp_path):
    """A power loss after the size was extended but before the data reached the card."""
    path = tmp_path / "x_0.mcap"
    zeroed = _mcap(2, closed=False) + _chunk(b"\x00" * 200)
    path.write_bytes(zeroed + b"\x00" * 300)
    recorder.repair_mcap(path)
    assert path.read_bytes() == _mcap(2, closed=True)
    # A retry may drop the last complete record too (the reindex still failed).
    recorder.repair_mcap(path, drop_records=1)
    assert path.read_bytes() == _mcap(1, closed=True)


def test_recover_live_recordings_moves_and_repairs_into_the_owner_flight(tmp_path):
    flight = _flight(tmp_path, "CUT")
    (flight / "logs" / "ros2_bag").mkdir(parents=True)
    (flight / "rosbag").mkdir()  # claimed by the recording
    live = _live(tmp_path) / "2026-12-14_10-00-00Z"
    (live / live.name).mkdir(parents=True)
    (live / live.name / f"{live.name}_3.mcap").write_bytes(_mcap(2))
    (live / live.name / f"{live.name}_4.mcap").write_bytes(_mcap(3, closed=False)[:-10])
    (live / "output.log").write_bytes(b"old line\nnew line\n")
    (live / "owner.json").write_text(json.dumps({"target": "2026-12-14/CUT/rosbag",
                                                 "log": "2026-12-14/CUT/logs/ros2_bag/output.log",
                                                 "copied_offset": len(b"old line\n")}))

    recovered = recorder.recover_live_recordings(tmp_path / "real")

    assert [(item["bag_dir"], item["files"], [r["file"] for r in item["repaired"]]) for item in recovered] == [
        (flight / "rosbag", [f"{live.name}_3.mcap", f"{live.name}_4.mcap"], [f"{live.name}_4.mcap"]),
    ]
    assert recorder.mcap_complete(flight / "rosbag" / f"{live.name}_4.mcap")
    assert (flight / "logs" / "ros2_bag" / "output.log").read_text().endswith("new line\n")
    assert "old line" not in (flight / "logs" / "ros2_bag" / "output.log").read_text()
    assert not _live(tmp_path).exists()
    assert recorder.bags_needing_reindex(flight) == [flight / "rosbag"]


def test_recover_live_recordings_falls_back_to_the_newest_flight(tmp_path):
    flight = _flight(tmp_path, "NEWEST")
    flight.mkdir(parents=True)
    live = _live(tmp_path) / "2026-12-14_10-00-00Z"
    (live / live.name).mkdir(parents=True)
    (live / live.name / f"{live.name}_0.mcap").write_bytes(_mcap(1))
    recovered = recorder.recover_live_recordings(tmp_path / "real", fallback=lambda: flight)
    assert recovered[0]["bag_dir"] == flight / "rosbag" and recovered[0]["repaired"] == []


def test_the_manifest_sets_the_recorders_niceness(monkeypatch):
    assert parse_manifest({"all_topics": True}).nice == 10
    assert parse_manifest({"all_topics": True, "nice": 0}).nice == 0
    with pytest.raises(ManifestError, match="nice"):
        parse_manifest({"all_topics": True, "nice": 25})
    for profile in ("real", "sim", "hil", "opti_track"):
        assert load_manifest(profile).nice == 10
    manifest = parse_manifest({"all_topics": True, "nice": 5})
    assert recorder.recorder_nice(manifest, {}) == 5
    assert recorder.recorder_nice(manifest, {"III_FLIGHT_RECORDER_NICE": "0"}) == 0
    assert recorder.recorder_nice(manifest, {"III_FLIGHT_RECORDER_NICE": "junk"}) == 10


def _parameters(text):
    document = yaml.safe_load(text)
    assert list(document) == ["/rosbag2_recorder"]
    return document["/rosbag2_recorder"]["ros__parameters"]


def test_flight_recorder_parameters_match_the_ros2_bag_command():
    parameters = _parameters(
        recorder.recorder_parameters_yaml(recorder.fallback_manifest("real"), Path("/f/rosbag"), Path("/f/q.yaml"))
    )
    assert parameters == {
        "record": {
            "include_hidden_topics": True,
            "disable_keyboard_controls": True,
            "topic_polling_interval": {"sec": 0, "nsec": 100_000_000},
            "all_topics": True,
            "exclude_topic_types": ["sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"],
            "exclude_regex": "(/compressed|/compressedDepth|/theora|/zstd)$",
            "qos_profile_overrides_path": "/f/q.yaml",
        },
        "storage": {
            "uri": "/f/rosbag", "storage_id": "mcap", "storage_preset_profile": "zstd_fast",
            "max_bagfile_duration": 3600,
        },
    }
    regex = RecordingManifest(topics=("/a/b",), regex="^/mission/modes/[^/]+/status$")
    record = _parameters(recorder.recorder_parameters_yaml(regex, Path("/f/rosbag")))["record"]
    assert record["regex"] == "^(/a/b)$|^/mission/modes/[^/]+/status$"
    assert "all_topics" not in record and "topics" not in record and "qos_profile_overrides_path" not in record
    listed = _parameters(recorder.recorder_parameters_yaml(RecordingManifest(topics=("/a", "/b")), Path("/f/r")))
    assert listed["record"]["topics"] == ["/a", "/b"] and "regex" not in listed["record"]


def test_installed_opti_track_manifest_gives_the_same_regex_to_both_recorders():
    manifest = load_manifest("opti_track")
    record = _parameters(recorder.recorder_parameters_yaml(manifest, Path("/f/rosbag")))["record"]
    command = build_record_command(manifest, Path("/f/rosbag"))
    assert record["regex"] == command[command.index("--regex") + 1]


def test_start_runs_flight_recorder_where_installed(tmp_path):
    harness = Harness()
    bag = harness.recorder(recorder_executable=lambda: "/opt/core/lib/iii_drone_core/flight_recorder")
    flight = _flight(tmp_path)
    log = _log(flight)

    events = bag.start(flight / "rosbag", log)

    assert [(e.name, e.fields["bag"]) for e in events] == [("recording_started", "rosbag")]
    live = Path(bag.status()["live_dir"])
    parameters_path = live / "recorder_parameters.yaml"
    assert harness.processes[0].command == [
        "nice", "-n", "10",
        "/opt/core/lib/iii_drone_core/flight_recorder", "--ros-args", "--params-file", str(parameters_path),
        "--disable-rosout-logs",
    ]
    record = _parameters(parameters_path.read_text())
    assert record["storage"]["uri"] == str(live / live.name)
    assert record["record"]["qos_profile_overrides_path"] == str(live / "qos_overrides.yaml")
    assert (log.parent / "recorder_parameters.yaml").exists()  # a copy for the record
    status = bag.status()
    assert status["recorder"] == "flight_recorder" and status["topic_count"] == 2
    assert bag.stop()[0].name == "recording_stopped"
    assert (flight / "rosbag" / "metadata.yaml").exists()


def test_status_names_ros2_bag_record_without_flight_recorder(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    assert bag.status()["recorder"] is None
    flight = _flight(tmp_path)
    bag.start(flight / "rosbag", _log(flight))
    assert bag.status()["recorder"] == "ros2 bag record"
    assert not (_log(flight).parent / "recorder_parameters.yaml").exists()


def test_flight_recorder_executable(tmp_path, monkeypatch):
    assert recorder.flight_recorder_executable({"III_FLIGHT_RECORDER": "ros2"}) is None
    prefix = tmp_path / "core"
    executable = prefix / "lib" / "iii_drone_core" / "flight_recorder"
    executable.parent.mkdir(parents=True)
    import ament_index_python.packages as packages

    monkeypatch.setattr(packages, "get_package_prefix", lambda name: str(prefix))
    assert recorder.flight_recorder_executable({}) is None  # not installed
    executable.write_text("#!/bin/sh\n")
    executable.chmod(0o755)
    assert recorder.flight_recorder_executable({}) == str(executable)
    assert recorder.flight_recorder_executable({"III_FLIGHT_RECORDER": "ROS2"}) is None

    def missing(name):
        raise LookupError(name)

    monkeypatch.setattr(packages, "get_package_prefix", missing)
    assert recorder.flight_recorder_executable({}) is None


def test_the_charger_gripper_board_topics_are_recorded_where_the_driver_runs():
    # Protocol v2: every status frame (sensed current, P&O phase, "defaults in
    # effect"), the link's counters and the board parameters' state.
    import re

    from iii_drone_supervision.flight_data.recorder import load_manifest

    for profile in ("real", "sim"):
        manifest = load_manifest(profile)
        for topic in ("/payload/charger_gripper/board_status", "/payload/charger_gripper/link_status",
                      "/payload/charger_gripper/gripper_status", "/diagnostics"):
            recorded = topic in manifest.topics or manifest.all_topics or (
                manifest.regex and re.search(manifest.regex, topic))
            excluded = manifest.exclude_regex and re.search(manifest.exclude_regex, topic)
            assert recorded and not excluded, (profile, topic)
