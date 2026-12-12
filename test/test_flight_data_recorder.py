from pathlib import Path
import os
import signal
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
        (output / "bag_0.mcap").write_bytes(b"\x89MCAP")
        stdout.write(b"[INFO] [rosbag2_recorder]: Subscribed to topic '/tf'\n")
        stdout.write(b"[INFO] [rosbag2_recorder]: Subscribed to topic '/rosout'\n")
        stdout.flush()
        self.output = output

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.returncode is None:
            raise subprocess.TimeoutExpired(self.command, timeout)
        return self.returncode

    def receive(self, signum):
        self.signals.append(signum)
        if signum not in self.ignore:
            self.returncode = -signum
            if signum == signal.SIGINT:
                (self.output / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")


class Harness:
    def __init__(self, ignore=()):
        self.time = 1000.0
        self.processes = []
        self.ignore = ignore
        self.spawned = []
        self.runs = []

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


def test_start_status_and_stop(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    flight = tmp_path / "flight"
    log = flight / "logs" / "ros2_bag" / "output.log"

    events = bag.start(flight / "rosbag", log)

    assert [(e.name, e.bag_dir, e.fields) for e in events] == [
        ("recording_started", flight / "rosbag", {"bag": "rosbag"}),
    ]
    process = harness.processes[0]
    assert process.command[-2:] == ["--output", str(flight / "rosbag")]
    qos = log.parent / "qos_overrides.yaml"
    assert qos.exists() and process.command[process.command.index("--qos-profile-overrides-path") + 1] == str(qos)
    status = bag.status()
    assert status["active"] and status["pid"] == 4000 and status["topic_count"] == 2
    assert status["size_bytes"] > 0 and status["error"] is None and status["manifest"] == "sim"
    with pytest.raises(RuntimeError):
        bag.start(flight / "rosbag", log)

    stopped = bag.stop()
    assert [(e.name, e.fields) for e in stopped] == [("recording_stopped", {"bag": "rosbag"})]
    assert process.signals == [signal.SIGINT]
    assert not bag.status()["active"]
    assert harness.runs == []  # metadata.yaml written: no reindex


def test_stop_escalates_to_sigterm_then_sigkill(tmp_path):
    harness = Harness(ignore=(signal.SIGINT, signal.SIGTERM))
    bag = harness.recorder(stop_timeout_s=0.01, term_timeout_s=0.01)
    bag.start(tmp_path / "rosbag", tmp_path / "output.log")

    stopped = bag.stop()

    assert harness.processes[0].signals == [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]
    assert "killed" in stopped[0].fields["error"]
    # No metadata.yaml after a kill: the bag is reindexed.
    assert harness.runs == [["ros2", "bag", "reindex", str(tmp_path / "rosbag"), "-s", "mcap"]]


def test_handover_starts_the_new_bag_before_stopping_the_old(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    old_flight, new_flight = tmp_path / "a", tmp_path / "b"
    bag.start(old_flight / "rosbag", old_flight / "logs" / "ros2_bag" / "output.log")

    order = []
    original_killpg = harness.killpg

    def killpg(pid, signum):
        order.append(("signal", pid, len(harness.processes)))
        original_killpg(pid, signum)

    bag._killpg = killpg
    events = bag.handover(new_flight / "rosbag", new_flight / "logs" / "ros2_bag" / "output.log")

    assert order == [("signal", 4000, 2)]  # the second process existed when the first was signalled
    assert [(e.name, e.bag_dir) for e in events] == [
        ("recording_started", new_flight / "rosbag"),
        ("recording_stopped", old_flight / "rosbag"),
    ]
    assert bag.status()["bag_dir"] == str(new_flight / "rosbag")


def test_handover_without_waiting_reports_the_stop_on_poll(tmp_path):
    harness = Harness()
    bag = harness.recorder(handover_overlap_s=0.0)
    bag.start(tmp_path / "a" / "rosbag", tmp_path / "a" / "out.log")
    events = bag.handover(tmp_path / "b" / "rosbag", tmp_path / "b" / "out.log", wait=False)
    assert [e.name for e in events] == ["recording_started"]
    for thread in bag._closing:
        thread.join(2)
    assert [(e.name, e.bag_dir) for e in bag.poll()] == [("recording_stopped", tmp_path / "a" / "rosbag")]


def test_unexpected_exit_restarts_into_a_sibling_bag_with_backoff(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    flight = tmp_path / "flight"
    bag.start(flight / "rosbag", flight / "output.log")
    assert bag.poll() == []

    harness.processes[0].returncode = 1
    died = bag.poll()
    assert [e.name for e in died] == ["recording_stopped"]
    assert "exited with status 1" in died[0].fields["error"]
    assert harness.runs == [["ros2", "bag", "reindex", str(flight / "rosbag"), "-s", "mcap"]]
    status = bag.status()
    assert not status["active"] and status["restart_in_s"] == 1.0 and "status 1" in status["error"]

    harness.time += 0.5
    assert bag.poll() == []
    harness.time += 0.5
    restarted = bag.poll()
    assert [(e.name, e.fields) for e in restarted] == [("recording_started", {"bag": "rosbag_2", "restart": True})]

    # A quick second death doubles the back-off; the third bag is rosbag_3.
    harness.processes[1].returncode = 1
    bag.poll()
    assert bag.status()["restart_in_s"] == 2.0
    harness.time += 2
    assert bag.poll()[0].fields["bag"] == "rosbag_3"

    # A healthy run resets the back-off.
    harness.time += 120
    harness.processes[2].returncode = -9
    assert "killed by signal 9" in bag.poll()[0].fields["error"]
    assert bag.status()["restart_in_s"] == 1.0


def test_stop_cancels_a_pending_restart(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    bag.start(tmp_path / "rosbag", tmp_path / "output.log")
    harness.processes[0].returncode = 1
    bag.poll()
    assert bag.stop() == []
    harness.time += 100
    assert bag.poll() == [] and len(harness.processes) == 1


def test_start_failure_schedules_a_restart(tmp_path):
    harness = Harness()

    def failing_popen(command, **kwargs):
        raise FileNotFoundError("ros2")

    bag = BagRecorder(
        recorder.fallback_manifest(), clock=lambda: harness.time, popen=failing_popen,
        killpg=harness.killpg, run=harness.run, recorder_executable=lambda: None,
    )
    events = bag.start(tmp_path / "rosbag", tmp_path / "output.log")
    assert events[0].name == "recording_stopped" and "cannot start" in events[0].fields["error"]
    bag._popen = harness.popen
    harness.time += 1
    assert [e.fields["bag"] for e in bag.poll()] == ["rosbag"]


def test_start_into_an_existing_bag_picks_the_next_sibling(tmp_path):
    (tmp_path / "rosbag").mkdir()
    harness = Harness()
    events = harness.recorder().start(tmp_path / "rosbag", tmp_path / "output.log")
    assert events[0].bag_dir == tmp_path / "rosbag_2"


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


def test_the_active_bag_is_synced_periodically_and_at_stop(tmp_path):
    harness = Harness()
    synced = []
    bag = harness.recorder(sync=synced.append, sync_period_s=5.0)
    bag.start(tmp_path / "flight" / "rosbag", tmp_path / "logs" / "output.log")
    harness.time += 4.0
    bag.poll()
    assert synced == []
    harness.time += 1.0
    bag.poll()
    assert synced == [tmp_path / "flight" / "rosbag"]
    harness.time += 1.0
    bag.poll()
    assert len(synced) == 1
    bag.stop()
    assert synced == [tmp_path / "flight" / "rosbag"] * 2


def test_an_unexpected_exit_syncs_the_bag(tmp_path):
    harness = Harness()
    synced = []
    bag = harness.recorder(sync=synced.append)
    bag.start(tmp_path / "flight" / "rosbag", tmp_path / "logs" / "output.log")
    harness.processes[0].returncode = 1
    bag.poll()
    assert synced == [tmp_path / "flight" / "rosbag"]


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


def test_handover_keeps_the_old_bag_recording_for_the_overlap(tmp_path):
    import time

    harness = Harness()
    bag = harness.recorder(handover_overlap_s=0.6)
    bag.start(tmp_path / "a" / "rosbag", tmp_path / "a" / "out.log")
    bag.handover(tmp_path / "b" / "rosbag", tmp_path / "b" / "out.log", wait=False)
    time.sleep(0.2)
    assert bag.poll() == []  # the old bag still records: no gap after the cut
    for thread in bag._closing:
        thread.join(3)
    assert [(e.name, e.bag_dir) for e in bag.poll()] == [("recording_stopped", tmp_path / "a" / "rosbag")]


def test_the_overlap_counts_from_the_new_recorders_first_subscription(tmp_path):
    """A new recorder slow to start (load) must not leave a gap: the old bag records until it subscribes."""
    import io
    import time

    class SlowStart(Harness):
        def popen(self, command, **kwargs):
            if not self.processes:
                return super().popen(command, **kwargs)
            # The new recorder starts but has subscribed to nothing yet.
            process = FakeProcess(4000 + len(self.processes), command, io.BytesIO(), self.ignore)
            self.processes.append(process)
            return process

    harness = SlowStart()
    bag = harness.recorder(handover_overlap_s=0.2)
    bag.start(tmp_path / "a" / "rosbag", tmp_path / "a" / "out.log")
    bag.handover(tmp_path / "b" / "rosbag", tmp_path / "b" / "out.log", wait=False)
    time.sleep(0.8)
    assert bag.poll() == []  # longer than the overlap, but the new bag records nothing yet
    with (tmp_path / "b" / "out.log").open("ab") as stream:
        stream.write(b"[INFO] [rosbag2_recorder]: Subscribed to topic '/tf'\n")
    for thread in bag._closing:
        thread.join(3)
    assert [(e.name, e.bag_dir) for e in bag.poll()] == [("recording_stopped", tmp_path / "a" / "rosbag")]


def test_a_stop_ends_the_overlap_at_once(tmp_path):
    import time

    harness = Harness()
    bag = harness.recorder(handover_overlap_s=30.0)
    bag.start(tmp_path / "a" / "rosbag", tmp_path / "a" / "out.log")
    bag.handover(tmp_path / "b" / "rosbag", tmp_path / "b" / "out.log", wait=False)
    started = time.monotonic()
    events = bag.stop()
    assert time.monotonic() - started < 5.0
    assert sorted(e.bag_dir.parent.name for e in events if e.name == "recording_stopped") == ["a", "b"]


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
    flight = tmp_path / "flight"
    log = flight / "logs" / "ros2_bag" / "output.log"

    events = bag.start(flight / "rosbag", log)

    assert [(e.name, e.fields) for e in events] == [("recording_started", {"bag": "rosbag"})]
    parameters_path = log.parent / "recorder_parameters.yaml"
    assert harness.processes[0].command == [
        "/opt/core/lib/iii_drone_core/flight_recorder", "--ros-args", "--params-file", str(parameters_path),
        "--disable-rosout-logs",
    ]
    record = _parameters(parameters_path.read_text())
    assert record["storage"]["uri"] == str(flight / "rosbag")
    assert record["record"]["qos_profile_overrides_path"] == str(log.parent / "qos_overrides.yaml")
    status = bag.status()
    assert status["recorder"] == "flight_recorder" and status["topic_count"] == 2
    assert bag.stop()[0].name == "recording_stopped"
    assert (flight / "rosbag" / "metadata.yaml").exists()


def test_status_names_ros2_bag_record_without_flight_recorder(tmp_path):
    harness = Harness()
    bag = harness.recorder()
    assert bag.status()["recorder"] is None
    bag.start(tmp_path / "rosbag", tmp_path / "logs" / "output.log")
    assert bag.status()["recorder"] == "ros2 bag record"
    assert not (tmp_path / "logs" / "recorder_parameters.yaml").exists()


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
