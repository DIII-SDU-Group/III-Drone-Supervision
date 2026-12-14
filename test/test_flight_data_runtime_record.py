"""How each flight's processes ran (docs/flight-data.md "Runtime"): the daemon's
environment and setup drift in flight.yaml, each process's command line and
environment in processes.jsonl, PX4 mode changes and the Mission Exit cause
in the timeline, and the journal a cut-off flight's last copy did not reach."""

from __future__ import annotations

from datetime import timedelta
import json
from pathlib import Path
import subprocess

from iii_drone_supervision.flight_data import layout
from iii_drone_supervision.flight_data.journal import JournalCopier, cursor_boot_id
from iii_drone_supervision.flight_data.record import FlightRecord, read_timeline
from iii_drone_supervision.flight_data import retention
from iii_drone_supervision.flight_data.ros_inputs import (
    InputState,
    mission_exit_of,
    mode_names_of,
    start_cancelled_of,
    nav_state_name,
)
from iii_drone_supervision.flight_data import runtime_record
from types import SimpleNamespace

from test_flight_data_controller import START, Harness, flight_yaml


def fake_process(proc: Path, pid: int, ppid: int, argv: list[str], environ: dict[str, str]) -> None:
    folder = proc / str(pid)
    folder.mkdir(parents=True)
    (folder / "cmdline").write_bytes(b"\0".join(arg.encode() for arg in argv) + b"\0")
    (folder / "environ").write_bytes(b"\0".join(f"{k}={v}".encode() for k, v in environ.items()) + b"\0")
    (folder / "stat").write_text(f"{pid} ({Path(argv[0]).name}) S {ppid} 1 1 0 -1 0\n")


DAEMON_ENV = {
    "III_SYSTEM_PROFILE": "real",
    "ROS_DOMAIN_ID": "0",
    "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
    "MANEUVER_CONTROLLER_LOG_LEVEL": "debug",
    "CHARGER_GRIPPER_DEBUG_PORT": "5679",
    "HOME": "/home/iii",
    "III_API_TOKEN": "s3cret",
    "SSH_AUTH_SOCK": "/tmp/agent",
}


# -- the pure parts ---------------------------------------------------------------------


def test_only_allow_listed_variables_are_kept_and_secrets_never():
    kept = runtime_record.filter_environment(DAEMON_ENV)
    assert kept == {
        "III_SYSTEM_PROFILE": "real",
        "ROS_DOMAIN_ID": "0",
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
        "MANEUVER_CONTROLLER_LOG_LEVEL": "debug",
        "CHARGER_GRIPPER_DEBUG_PORT": "5679",
    }
    assert runtime_record.log_levels(kept) == {"maneuver_controller": "debug"}
    assert runtime_record.mask_argv(["node", "--api-token", "abc", "--password=x", "--ros-args"]) == [
        "node", "--api-token", "<masked>", "--password=<masked>", "--ros-args"]


def test_the_daemon_runtime_names_its_drift_log_levels_and_debugger_ports():
    runtime = runtime_record.daemon_runtime(
        DAEMON_ENV, pid=42,
        setup_drift={"state": "changed", "started_at": "2026-12-11T21:05:00Z", "changed": ["setup/paths.bash"],
                     "detail": "changed since this process started at 2026-12-11T21:05:00Z: setup/paths.bash",
                     "environment": {"debug_ports": ["CHARGER_GRIPPER_DEBUG_PORT"]}},
    )
    assert runtime["daemon"] == {"pid": 42, "started_at": "2026-12-11T21:05:00Z"}
    assert runtime["setup_drift"]["state"] == "changed"
    assert runtime["setup_drift"]["changed"] == ["setup/paths.bash"]
    assert runtime["log_levels"] == {"maneuver_controller": "debug"}
    assert runtime["log_level_default"] == "info"
    assert runtime["debug_ports"] == ["CHARGER_GRIPPER_DEBUG_PORT"]
    assert "III_API_TOKEN" not in runtime["environment"]


def test_a_process_snapshot_has_the_tree_with_command_lines_and_changed_environments(tmp_path):
    proc = tmp_path / "proc"
    env = {"ROS_DOMAIN_ID": "0", "CHARGER_GRIPPER_DEBUG_PORT": "5679"}
    fake_process(proc, 100, 1, ["/bin/bash", "-lc", "ros2 launch x"], env)
    fake_process(proc, 101, 100, ["/usr/bin/python3", "ros2", "launch", "x"], env)
    # The node: under debugpy, without the coarse clock remap (the int2 fault).
    fake_process(proc, 102, 101, ["/usr/bin/python3", "-m", "debugpy", "--listen", "5679", "node.py", "--ros-args"],
                 {**env, "PYTHONUNBUFFERED": "1"})
    fake_process(proc, 200, 1, ["/usr/bin/other"], {})

    snapshot = runtime_record.process_snapshot("charger_gripper", 100, reason="flight opened (cut)",
                                               proc_root=proc, now=START)
    assert snapshot["name"] == "charger_gripper" and snapshot["pid"] == 100
    assert snapshot["t"] == "2026-12-02T14:02:10.000Z"
    assert snapshot["argv"] == ["/bin/bash", "-lc", "ros2 launch x"]
    assert snapshot["env"] == env
    assert [entry["pid"] for entry in snapshot["descendants"]] == [101, 102]
    node = snapshot["descendants"][1]
    assert "debugpy" in node["argv"] and "env" not in node
    assert node["env_changed"] == {"PYTHONUNBUFFERED": "1"}
    assert "env_changed" not in snapshot["descendants"][0]
    json.dumps(snapshot)

    gone = runtime_record.process_snapshot("gone", 999, reason="x", proc_root=proc, now=START)
    assert gone["unreadable"] is True and "descendants" not in gone


# -- the controller -----------------------------------------------------------------------


def runtime_harness(tmp_path, roots):
    proc = tmp_path / "proc"
    harness = Harness(tmp_path, processes=lambda: dict(roots), proc_root=proc,
                      setup_state=lambda: {"state": "current", "started_at": "2026-12-02T13:00:00Z",
                                           "detail": "as at this process's start", "changed": []})
    harness.controller._environ = {**harness.controller._environ, **DAEMON_ENV}
    return harness, proc


def snapshots(path: Path) -> list[dict]:
    file = Path(path) / runtime_record.PROCESSES_FILE
    return [json.loads(line) for line in file.read_text().splitlines()] if file.exists() else []


def test_each_flight_records_the_runtime_and_every_process_command_line(tmp_path):
    roots = {"maneuver_controller": 300}
    harness, proc = runtime_harness(tmp_path, roots)
    fake_process(proc, 300, 1, ["/bin/bash", "-lc", "ros2 run iii_drone_core maneuver_controller"],
                 {"ROS_DOMAIN_ID": "0", "MANEUVER_CONTROLLER_LOG_LEVEL": "debug"})
    harness.controller.start()
    harness.controller.on_boot("real")
    record = harness.record()
    harness.controller.housekeeping()

    data = flight_yaml(record.path)
    assert data["boot_id"] == "boot-1"
    assert data["runtime"]["setup_drift"]["state"] == "current"
    assert data["runtime"]["daemon"]["started_at"] == "2026-12-02T13:00:00Z"
    assert data["runtime"]["log_levels"] == {"maneuver_controller": "debug"}
    assert data["runtime"]["debug_ports"] == ["CHARGER_GRIPPER_DEBUG_PORT"]
    lines = snapshots(record.path)
    assert [(line["name"], line["pid"], line["reason"]) for line in lines] == [
        ("maneuver_controller", 300, "flight opened (iii_boot)")]
    assert lines[0]["argv"][-1] == "ros2 run iii_drone_core maneuver_controller"

    # A respawned process: its snapshot once its launch had time to start it.
    fake_process(proc, 301, 1, ["/bin/bash", "-lc", "ros2 run iii_drone_core maneuver_controller"], {})
    harness.controller.event("node_started", node="maneuver_controller", reason="process respawned", pid=301)
    harness.step(1.0)
    harness.controller.housekeeping()
    assert len(snapshots(record.path)) == 1
    harness.step(5.0)
    harness.controller.housekeeping()
    assert [(line["pid"], line["reason"]) for line in snapshots(record.path)][1:] == [(301, "process respawned")]

    # A service start names no pid: the snapshot finds it among III's processes.
    roots["micro_ros_agent"] = 400
    fake_process(proc, 400, 1, ["/bin/bash", "-lc", "stdbuf -oL micro_ros_agent udp4 -p 8888 -v 4"], {})
    harness.controller.event("node_started", node="micro_ros_agent", reason="system start")
    harness.controller.event("node_started", node="not_a_process", reason="system start")
    harness.step(6.0)
    harness.controller.housekeeping()
    assert [(line["name"], line["pid"], line["reason"]) for line in snapshots(record.path)][2:] == [
        ("micro_ros_agent", 400, "system start")]


def test_px4_mode_changes_and_failsafes_are_timeline_events(tmp_path):
    harness, _ = runtime_harness(tmp_path, {})
    harness.controller.start()
    harness.controller.on_boot("real")
    record = harness.record()
    harness.step()
    harness.inputs.set(px4_nav_state=4, px4_failsafe=False, mode_names=((23, "Inspection Demo"),))
    harness.step()
    harness.step()
    harness.inputs.set(px4_nav_state=23)
    harness.step()
    harness.inputs.set(px4_failsafe=True, px4_nav_state=4)
    harness.step()

    modes = [event for event in read_timeline(record.path / layout.TIMELINE_FILE) if event["event"] == "px4_mode"]
    assert [(event["mode"], event["failsafe"]) for event in modes] == [
        ("Hold", False), ("Inspection Demo", False), ("Hold", True)]
    assert modes[0]["initial"] is True and modes[0]["nav_state"] == 4
    assert modes[1]["previous"] == "Hold" and "failsafe_changed" not in modes[1]
    assert modes[2]["failsafe_changed"] is True

    # A new flight notes PX4's mode afresh.
    harness.step(armed=True)
    harness.step(armed=False)
    new = harness.record()
    assert new.path != record.path
    first = [event for event in read_timeline(new.path / layout.TIMELINE_FILE) if event["event"] == "px4_mode"]
    assert first[0]["initial"] is True and first[0]["mode"] == "Hold"


def test_a_mission_ended_by_a_mission_exit_names_its_cause(tmp_path):
    harness, _ = runtime_harness(tmp_path, {})
    harness.controller.start()
    harness.controller.on_boot("real")
    record = harness.record()
    harness.inputs.set(mission_active=True, mission_id="inspection-production",
                       mission_exit=("operator mode change", 4, (START - timedelta(hours=1)).timestamp()))
    harness.step()
    harness.inputs.set(mission_active=False, mission_id="",
                       mission_exit=("PX4 failsafe", 5, harness.clock.now.timestamp()))
    harness.step()
    harness.inputs.set(mission_active=True, mission_id="inspection-production")
    harness.step()
    harness.step(30.0)
    # Ended by itself: the last exit is 30 s old.
    harness.inputs.set(mission_active=False, mission_id="")
    harness.step()

    ended = [event for event in read_timeline(record.path / layout.TIMELINE_FILE) if event["event"] == "mission_ended"]
    assert ended[0]["exit_reason"] == "PX4 failsafe"
    assert ended[0]["px4_nav_state"] == 5 and ended[0]["px4_mode"] == "Return"
    assert "exit_reason" not in ended[1]


def test_a_cancelled_mission_start_is_on_the_timeline_once(tmp_path):
    """Field 2026-12-14 10:23: the switch went to Mission and back within the 1 s hold."""
    harness, _ = runtime_harness(tmp_path, {})
    harness.controller.start()
    harness.controller.on_boot("real")
    record = harness.record()
    # An earlier run's cancellation (an hour old) is not this flight's.
    harness.inputs.set(start_cancelled=("reach-charge-leave-experimental", 0.4, 2,
                                        (START - timedelta(hours=1)).timestamp()))
    harness.step()
    harness.inputs.set(start_cancelled=("reach-charge-leave-experimental", 0.6, 2, harness.clock.now.timestamp()))
    harness.step()
    harness.step()  # the same report again: noted once

    cancelled = [event for event in read_timeline(record.path / layout.TIMELINE_FILE)
                 if event["event"] == "mission_start_cancelled"]
    assert len(cancelled) == 1
    assert cancelled[0]["mission_id"] == "reach-charge-leave-experimental"
    assert cancelled[0]["elapsed_s"] == 0.6
    assert cancelled[0]["px4_nav_state"] == 2 and cancelled[0]["px4_mode"] == "Position"
    # No mission started.
    assert not [event for event in read_timeline(record.path / layout.TIMELINE_FILE)
                if event["event"] == "mission_started"]


def test_the_ros_inputs_keep_a_cancelled_start():
    msg = SimpleNamespace(start_cancelled_mission_id="m", start_cancelled_elapsed_s=0.6000001,
                          start_cancelled_px4_nav_state=2,
                          start_cancelled_stamp=SimpleNamespace(sec=1797064937, nanosec=250_000_000))
    assert start_cancelled_of(msg) == ("m", 0.6, 2, 1797064937.25)
    assert start_cancelled_of(SimpleNamespace(start_cancelled_stamp=SimpleNamespace(sec=0, nanosec=0))) == ()
    clock = SimpleNamespace(now=10.0)
    state = InputState(3.0, lambda: clock.now)
    state.mission(False, "", None, (), (), start_cancelled_of(msg))
    state.mission(False, "", None, (), ())
    assert state.snapshot().start_cancelled == ("m", 0.6, 2, 1797064937.25)


def test_the_ros_inputs_keep_the_exit_the_mode_names_and_px4_status():
    msg = SimpleNamespace(
        exit_reason="operator stick override", exit_px4_nav_state=2,
        exit_stamp=SimpleNamespace(sec=1797064937, nanosec=500_000_000),
        modes=[SimpleNamespace(mode_id=23, mode_id_valid=True, display_name="Inspection Demo"),
               SimpleNamespace(mode_id=0, mode_id_valid=False, display_name="Reach Cable")],
    )
    assert mission_exit_of(msg) == ("operator stick override", 2, 1797064937.5)
    assert mission_exit_of(SimpleNamespace(exit_reason="", exit_stamp=None)) == ()
    assert mode_names_of(msg) == ((23, "Inspection Demo"),)
    assert nav_state_name(4) == "Hold" and nav_state_name(23, {23: "Inspection Demo"}) == "Inspection Demo"
    assert nav_state_name(7) == "nav_state 7"

    clock = SimpleNamespace(now=10.0)
    state = InputState(3.0, lambda: clock.now)
    state.px4_status(14, True)
    state.mission(False, "", None, mission_exit_of(msg), mode_names_of(msg))
    snapshot = state.snapshot()
    assert (snapshot.px4_nav_state, snapshot.px4_failsafe) == (14, True)
    assert snapshot.mission_exit[0] == "operator stick override"
    assert snapshot.mode_names == ((23, "Inspection Demo"),)
    clock.now += 4.0
    assert state.snapshot().px4_nav_state is None


def test_px4_modes_alone_keep_an_idle_flight_quiet(tmp_path):
    profile_root = tmp_path / "real"
    record = FlightRecord.open(profile_root, profile="real", reason=retention.IDLE_SPLIT, now=START)
    record.event("px4_mode", at=START, nav_state=4, mode="Hold", failsafe=False, initial=True)
    record.close("idle_split", START + timedelta(minutes=30))
    assert retention.is_quiet_idle(record.path)


# -- the journal of a cut-off flight ------------------------------------------------------


class Journalctl:
    def __init__(self, output: str):
        self.calls = []
        self.output = output

    def __call__(self, command, **kwargs):
        self.calls.append(command)
        return subprocess.CompletedProcess(command, 0, stdout=self.output, stderr="")


def test_a_cut_off_flights_journal_tail_comes_from_its_own_boot(tmp_path):
    assert cursor_boot_id("s=1;i=2;b=0f3c;m=4;t=5;x=6") == "0f3c" and cursor_boot_id("") is None
    logs = tmp_path / "flight" / "logs"
    (logs / "journal").mkdir(parents=True)
    (logs / "journal" / ".kernel.cursor").write_text("s=1;i=2;b=oldboot;m=4\n")
    journalctl = Journalctl("2026-12-02T14:12:39 under-voltage detected!\n-- cursor: s=1;i=3;b=oldboot\n")
    copier = JournalCopier({"kernel": "kernel", "system_daemon": "iii-system-daemon.service"}, run=journalctl,
                           journalctl="journalctl")

    assert copier.copy_tail(logs, START, "flightboot") == 2
    kernel, daemon = journalctl.calls
    assert kernel[kernel.index("--boot") + 1] == "oldboot" and "--after-cursor" in kernel
    # No copy reached the daemon's journal yet: the flight's own boot, from its start.
    assert daemon[daemon.index("--boot") + 1] == "flightboot" and "--since" in daemon
    text = (logs / "journal" / "kernel.log").read_text().splitlines()
    assert text[0].startswith("[flight_data] the rest of boot oldboot's journal")
    assert text[1] == "2026-12-02T14:12:39 under-voltage detected!"


def test_a_daemon_start_copies_the_journal_tail_of_the_flight_it_found_cut_off(tmp_path):
    profile_root = tmp_path / "flight-data" / "real"
    crashed = FlightRecord.open(profile_root, profile="real", reason="iii_boot", now=START - timedelta(hours=1))
    crashed.update(boot_id="oldboot")
    tails = []

    class TailJournal:
        def copy_into(self, logs_dir, since):
            pass

        def copy_tail(self, logs_dir, since, boot_id):
            tails.append((Path(logs_dir), since, boot_id))
            return 1

    harness = Harness(tmp_path)
    harness.controller._journal = TailJournal()
    harness.controller.start()
    harness.controller.housekeeping()
    assert tails == [(crashed.path / "logs", START - timedelta(hours=1), "oldboot")]
