"""Each part a flight record holds beside the bag (docs/flight-data.md "What a flight records")."""

from __future__ import annotations

import hashlib
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import yaml

from iii_drone_supervision.flight_data import definitions, layout, missions, software
from iii_drone_supervision.flight_data.journal import JournalCopier
from iii_drone_supervision.flight_data.parameters import ParameterRecorder
from iii_drone_supervision.flight_data.record import FlightRecord, read_timeline
from iii_drone_supervision.flight_data.resources import ResourceMonitor
from iii_drone_supervision.flight_data.runtime_events import RuntimeEventCopier

START = datetime(2026, 12, 9, 12, 0, 0, tzinfo=timezone.utc)


def _iso(moment: datetime) -> str:
    return moment.strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def _record(tmp_path: Path) -> FlightRecord:
    return FlightRecord.open(tmp_path / "real", profile="real", reason="iii_boot", host="iii", now=START)


def _events(record: FlightRecord, name: str) -> list[dict]:
    return [event for event in read_timeline(record.timeline_path) if event["event"] == name]


def _active_set(**overrides) -> dict:
    document = {
        "schema": "iii.configuration-active-set/v1",
        "profile": "real",
        "published_at": _iso(START),
        "server_started_at": _iso(START + timedelta(seconds=3)),
        "parameter_set": "tracked/default.yaml",
        "default_parameter_set": "tracked/default.yaml",
        "source_file": "/cfg/default.yaml",
        "source_file_sha256": "a" * 64,
        "revision": 4,
        "session_id": "s1",
        "wal_sequence": 8,
        "divergent": False,
        "parameter_count": 2,
        "values": {"/control/gain": 1.5, "/control/mode": "auto"},
        "pending_boot_values": {},
    }
    document.update(overrides)
    return document


def _update(sequence: int, at: datetime, **overrides) -> dict:
    document = {
        "schema": "iii.configuration-parameter-update/v1",
        "t": _iso(at),
        "kind": "committed",
        "session_id": "s1",
        "wal_sequence": sequence,
        "revision": 5,
        "operator_id": "iii-gc-v2-browser",
        "source": "gui",
        "changes": [{"name": "/control/gain", "old": 1.5, "new": 2.0, "result": "applied_live"}],
    }
    document.update(overrides)
    return document


# -- parameters --------------------------------------------------------------------


def test_parameters_active_set_at_open_and_every_update_once(tmp_path):
    recorder = ParameterRecorder(lambda: START + timedelta(seconds=10))
    recorder.on_active_set(_active_set())  # before any flight: kept
    record = _record(tmp_path)
    recorder.attach(record)

    active = yaml.safe_load((record.path / "parameters" / "active.yaml").read_text())
    assert active["values"] == {"/control/gain": 1.5, "/control/mode": "auto"}
    assert active["parameter_set"] == "tracked/default.yaml" and active["revision"] == 4
    assert record.data["parameters"]["count"] == 2
    assert _events(record, "parameters_recorded")[0]["values"] == 2

    recorder.on_update(_update(9, START + timedelta(seconds=5)))
    recorder.on_update(_update(9, START + timedelta(seconds=5)))  # the same WAL record again
    recorder.on_update(_update(2, START - timedelta(hours=1)))  # transient-local history
    lines = [json.loads(line) for line in (record.path / "parameters" / "updates.jsonl").read_text().splitlines()]
    assert [line["wal_sequence"] for line in lines] == [9]
    updated = _events(record, "parameter_updated")
    assert len(updated) == 1 and updated[0]["source"] == "gui"
    assert updated[0]["changes"] == [{"name": "/control/gain", "old": 1.5, "new": 2.0, "result": "applied_live"}]

    # Another set selected (no WAL record): noted too.
    recorder.on_active_set(_active_set(parameter_set="snapshots/runtime_x.yaml"))
    lines = [json.loads(line) for line in (record.path / "parameters" / "updates.jsonl").read_text().splitlines()]
    assert lines[-1]["kind"] == "active_set" and lines[-1]["parameter_set"] == "snapshots/runtime_x.yaml"
    assert _events(record, "parameter_set_changed")[0]["previous"] == "tracked/default.yaml"


def test_parameters_pending_at_boot_and_a_late_server(tmp_path):
    recorder = ParameterRecorder(lambda: START + timedelta(seconds=10))
    record = _record(tmp_path)
    recorder.attach(record)  # the server is not up yet: nothing to write
    assert not (record.path / "parameters" / "active.yaml").exists()
    recorder.on_active_set(_active_set(pending_boot_values={"/control/mode": "manual"}))
    assert (record.path / "parameters" / "active.yaml").is_file()
    pending = _events(record, "parameters_pending_at_boot")
    assert pending and pending[0]["names"] == ["/control/mode"]
    assert record.data["parameters"]["pending_boot"] == ["/control/mode"]


# -- missions ----------------------------------------------------------------------


def _catalog(tmp_path: Path) -> tuple[Path, dict]:
    directory = tmp_path / "share" / "mission_catalog"
    spec = b"mission: hover\n"
    tree = b"<root BTCPP_format=\"4\"/>\n"
    assets = []
    for kind, name, data in (("mission_specification", "mission_specification/hover.yaml", spec),
                             ("behavior_tree", "behavior_trees/hover.xml", tree)):
        digest = hashlib.sha256(data).hexdigest()
        (directory / "assets" / "sha256").mkdir(parents=True, exist_ok=True)
        (directory / "assets" / "sha256" / digest).write_bytes(data)
        assets.append({"asset_id": f"sha256:{digest}", "content_hash": f"sha256:{digest}", "kind": kind,
                       "logical_name": name})
    entry = {"id": "hover", "entry_hash": "sha256:" + "e" * 64, "classification": "test", "assets": assets}
    catalog = {"catalog_hash": "sha256:" + "c" * 64, "entries": [entry], "assets": assets}
    (directory / "catalog.json").write_text(json.dumps(catalog))
    return directory, entry


def test_mission_content_is_copied_once_and_verified(tmp_path):
    directory, entry = _catalog(tmp_path)
    flight = tmp_path / "flight"
    flight.mkdir()
    run = missions.MissionRun("hover", entry_hash=entry["entry_hash"], catalog_hash="sha256:" + "c" * 64)
    folder, files = missions.copy_mission(flight, run, [directory], copied_at="now")
    assert folder == flight / "missions" / "hover"
    assert sorted(files) == ["behavior_trees/hover.xml", "mission_specification/hover.yaml"]
    document = yaml.safe_load((folder / "mission.yaml").read_text())
    assert document["entry_hash"] == entry["entry_hash"] and len(document["assets"]) == 2
    assert missions.copy_mission(flight, run, [directory]) == (folder, [])  # once per flight
    # Other content under the same id later in the flight: a second folder.
    other = missions.MissionRun("hover", entry_hash="sha256:" + "f" * 64,
                                specification_asset_id=entry["assets"][0]["asset_id"],
                                behavior_tree_asset_ids=(entry["assets"][1]["asset_id"],))
    second, _ = missions.copy_mission(flight, other, [directory])
    assert second.name == "hover@" + "f" * 12


# -- software ----------------------------------------------------------------------


def test_software_from_the_deploy_stamp_build_stamp_and_packages(tmp_path):
    workspace = tmp_path / "ws"
    (workspace / ".iii-deployment").mkdir(parents=True)
    version = {"available": True, "commit": "abc" * 13 + "a", "describe": "abc1234-dirty", "dirty": True,
               "dirty_paths": ["docs/x.md"], "diff_sha256": "1234", "branch": "main", "lock_deviations": {}}
    (workspace / ".iii-deployment" / "stamp.json").write_text(json.dumps({
        "deployment": {"deployed_at": "2026-12-09T10:00:00Z", "deployed_from": {"host": "laptop"},
                       "version": version, "synced_paths": ["src/III-Drone-Core"]},
        "components": {"src/III-Drone-Core": {"commit": "c1"}},
    }))
    (workspace / "install" / "share" / "iii_drone_core").mkdir(parents=True)
    (workspace / "install" / "share" / "iii_drone_core" / "package.xml").write_text("<package><version>1.2.3</version></package>")
    (workspace / "install" / "iii-build-stamp.json").write_text(json.dumps({"built_at": "t", "version": version}))
    result = software.software_version(workspace)
    assert result["source"] == "deploy_stamp"
    assert result["summary"].startswith("abc1234-dirty (1 dirty path, diff 1234)")
    assert result["deployed_from"] == {"host": "laptop"}
    assert result["components"] == {"src/III-Drone-Core": {"commit": "c1"}}
    assert result["build"]["built_at"] == "t"
    assert result["packages"] == {"iii_drone_core": "1.2.3"}


def test_software_without_stamp_or_git_is_unknown(tmp_path):
    assert software.software_version(tmp_path) == {"source": "none", "summary": "unknown (no deploy stamp)"}
    (tmp_path / ".git").mkdir()
    result = software.software_version(tmp_path, git_version=lambda root: {"available": True, "commit": "f" * 40,
                                                                           "describe": "fff", "dirty": False})
    assert result["source"] == "git" and result["summary"] == "fff"


# -- resources ---------------------------------------------------------------------


def _fake_proc(root: Path, *, busy: int, idle: int, own: int) -> None:
    (root / "proc").mkdir(parents=True, exist_ok=True)
    (root / "proc" / "stat").write_text(
        f"cpu  {busy} 0 0 {idle} 0 0 0 0 0 0\ncpu0 {busy} 0 0 {idle} 0 0 0 0 0 0\nintr 1\n")
    (root / "proc" / "loadavg").write_text("1.50 1.00 0.50 2/300 999\n")
    (root / "proc" / "meminfo").write_text("MemTotal: 16000000 kB\nMemAvailable: 12000000 kB\n")
    for pid, ppid, name in ((100, 1, "daemon"), (200, 100, "agent"), (201, 200, "agent_child"), (300, 1, "mavsdk")):
        directory = root / "proc" / str(pid)
        directory.mkdir(exist_ok=True)
        fields = ["S", str(ppid)] + ["0"] * 9 + [str(own), "0"] + ["0"] * 8 + ["2560"]
        fields[17] = "181" if name == "mavsdk" else "3"  # num_threads
        (directory / "stat").write_text(f"{pid} ({name}) " + " ".join(fields) + "\n")
        (directory / "cmdline").write_text("mavsdk_server\0-p\0" if name == "mavsdk" else name)
    thermal = root / "sys" / "class" / "thermal" / "thermal_zone0"
    thermal.mkdir(parents=True, exist_ok=True)
    (thermal / "temp").write_text("71500\n")
    firmware = root / "sys" / "devices" / "platform" / "soc" / "soc:firmware"
    firmware.mkdir(parents=True, exist_ok=True)
    (firmware / "get_throttled").write_text("4\n")


def test_resources_sample_total_per_process_and_the_pi_flags(tmp_path):
    clock = {"t": 0.0}
    _fake_proc(tmp_path, busy=100, idle=900, own=10)
    monitor = ResourceMonitor(lambda: {"micro_ros_agent": 200}, disk_path=lambda: tmp_path,
                              proc_root=tmp_path / "proc", sys_root=tmp_path / "sys",
                              monotonic=lambda: clock["t"], vcgencmd="", self_pid=100)
    first = monitor.sample()
    assert first["cpu"]["total"] is None  # no previous reading yet
    clock["t"] = 1.0
    _fake_proc(tmp_path, busy=600, idle=1400, own=60)
    sample = monitor.sample()
    assert sample["cpu"]["total"] == 50.0 and sample["cpu"]["cores"] == [50.0]
    assert sample["load"] == [1.5, 1.0, 0.5]
    assert sample["mem"] == {"total_mb": 15625, "available_mb": 11719}
    assert sample["temp_c"] == 71.5 and sample["throttled_now"] == "0x4"
    assert sample["disk"]["free_gb"] >= 0
    # The agent with its child, the daemon itself and the PX4 link by name.
    assert sample["procs"]["micro_ros_agent"]["n"] == 2
    assert sample["procs"]["micro_ros_agent"]["cpu"] > 0
    assert set(sample["procs"]) == {"micro_ros_agent", "system_daemon", "px4_link"}
    # Threads per process: mavsdk_server's count shows the streams it never released.
    assert sample["procs"]["px4_link"]["threads"] == 181
    assert sample["procs"]["micro_ros_agent"]["threads"] == 6
    assert sample["monitor_ms"] >= 0

    monitor.switch(tmp_path / "flight")
    (tmp_path / "flight").mkdir()
    monitor._write(sample)
    monitor.switch(None)
    lines = (tmp_path / "flight" / "resources.jsonl").read_text().splitlines()
    assert json.loads(lines[0])["temp_c"] == 71.5


# -- the Runtime API's events --------------------------------------------------------


def _session(tmp_path: Path, name: str, boot: str, start_ns: int, lines=()) -> Path:
    """A Runtime API session as it writes it: its events and session.json (boot, start)."""
    session = tmp_path / "logs" / "sessions" / name
    session.mkdir(parents=True)
    (session / "session.json").write_text(json.dumps({"session_id": name, "boot_id": boot, "pid": 7,
                                                      "monotonic_ns": start_ns}))
    _append(session, *lines)
    return session


def _append(session: Path, *lines) -> None:
    with (session / "runtime-api.jsonl").open("a") as stream:
        for line in lines:
            stream.write(json.dumps(line) + "\n")


def _decision(request_id: str, at: datetime) -> dict:
    return {"event": {"category": "command_decision", "timestamp": _iso(at), "command_id": "runtime.start",
                      "request_id": request_id, "details": {"client_label": "remote-cli", "accepted": True}}}


def _commands(record: FlightRecord) -> list[str]:
    return [event["request_id"] for event in _events(record, "operator_command")]


def test_runtime_events_are_copied_with_operator_commands_on_the_timeline(tmp_path):
    before = {"event": {"category": "availability", "timestamp": _iso(START - timedelta(minutes=5))}}
    decision = {"event": {"category": "command_decision", "timestamp": _iso(START + timedelta(seconds=2)),
                          "command_id": "configuration.apply", "request_id": "r1",
                          "details": {"client_label": "iii-gc-v2-browser", "accepted": True, "reason": None,
                                      "requester": {"kind": "gui", "via": "runtime_api", "address": "10.0.0.5"}}}}
    result = {"event": {"category": "command_result", "timestamp": _iso(START + timedelta(seconds=3)),
                        "command_id": "configuration.apply", "request_id": "r1",
                        "details": {"status": "succeeded"}}}
    session = _session(tmp_path, "runtime-1", "boot-a", 10, (before, decision))
    record = _record(tmp_path)
    copier = RuntimeEventCopier(tmp_path / "logs", boot_id=lambda: "boot-a")
    # This boot's session from its start (no search by time: the clock may be stale).
    assert copier.copy_into(record) == 2
    _append(session, result)
    assert copier.copy_into(record) == 1  # resumes at the cursor
    copied = (record.logs_dir / "runtime_api" / "events.jsonl").read_text().splitlines()
    assert len(copied) == 3
    command = _events(record, "operator_command")[0]
    assert command["source"] == "gui" and command["accepted"] is True and command["command"] == "configuration.apply"
    # Who asked (docs/flight-data.md "Requests").
    assert command["requester"] == {"kind": "gui", "via": "runtime_api", "address": "10.0.0.5"}
    assert _events(record, "operator_command_result")[0]["status"] == "succeeded"
    cursor = json.loads((tmp_path / ".runtime_events.cursor").read_text())
    assert cursor == {"boot_id": "boot-a", "session": "runtime-1",
                      "offset": (session / "runtime-api.jsonl").stat().st_size, "flight": record.id}


def test_the_cursor_carries_across_a_cut_so_no_command_is_copied_twice(tmp_path):
    session = _session(tmp_path, "runtime-1", "boot-a", 10, (_decision("r1", START),))
    first = _record(tmp_path)
    copier = RuntimeEventCopier(tmp_path / "logs", boot_id=lambda: "boot-a")
    copier.copy_into(first)
    _append(session, _decision("r2", START + timedelta(seconds=5)))
    copier.copy_into(first)  # at the cut: the closing flight's last copy
    second = FlightRecord.open(tmp_path / "real", profile="real", reason="cut", host="iii",
                               now=START + timedelta(minutes=1))
    _append(session, _decision("r3", START + timedelta(minutes=2)))
    copier.copy_into(second)
    assert _commands(first) == ["r1", "r2"] and _commands(second) == ["r3"]


def test_a_runtime_api_restart_within_the_boot_finishes_its_old_session_then_the_new_one(tmp_path):
    old = _session(tmp_path, "runtime-old", "boot-a", 10, (_decision("r1", START),))
    record = _record(tmp_path)
    copier = RuntimeEventCopier(tmp_path / "logs", boot_id=lambda: "boot-a")
    copier.copy_into(record)
    _append(old, _decision("r2", START + timedelta(seconds=1)))  # written before it stopped
    _session(tmp_path, "runtime-new", "boot-a", 20, (_decision("r3", START + timedelta(seconds=9)),))
    copier.copy_into(record)
    copier.copy_into(record)
    assert _commands(record) == ["r1", "r2", "r3"]


def test_two_boots_with_a_stale_clock_never_duplicate_and_the_tail_goes_to_the_cut_off_flight(tmp_path):
    """2026-12-14: the 11:01 and 13:51 records held the previous boot's commands again."""
    # Boot A: a flight with commands; the last ones after its last copy (power off).
    boot_a = _session(tmp_path, "runtime-a", "boot-a", 10, (_decision("a1", START),))
    cut_off = _record(tmp_path)
    cut_off.update(boot_id="boot-a")
    RuntimeEventCopier(tmp_path / "logs", boot_id=lambda: "boot-a").copy_into(cut_off)
    _append(boot_a, _decision("a2", START + timedelta(seconds=30)))
    # Boot B: the clock is two months behind (no RTC); its own Runtime API session.
    stale = START - timedelta(days=60)
    _session(tmp_path, "runtime-b", "boot-b", 5, (_decision("b1", stale),))
    copier = RuntimeEventCopier(tmp_path / "logs", boot_id=lambda: "boot-b")
    # The daemon start: the rest of boot A into its cut-off flight ...
    assert copier.copy_rest_of_boot(cut_off, "boot-a") == 1
    assert copier.copy_rest_of_boot(cut_off, "boot-a") == 0
    # ... and the new flight only boot B's, although its start is before all of boot A's events.
    new = FlightRecord.open(tmp_path / "real", profile="real", reason="iii_boot", host="iii", now=stale)
    assert copier.copy_into(new) == 1
    assert copier.copy_into(new) == 0
    assert _commands(cut_off) == ["a1", "a2"] and _commands(new) == ["b1"]


def test_a_session_without_session_json_is_never_copied(tmp_path):
    legacy = tmp_path / "logs" / "sessions" / "runtime-legacy"
    legacy.mkdir(parents=True)
    _append(legacy, _decision("old", START))
    record = _record(tmp_path)
    assert RuntimeEventCopier(tmp_path / "logs", boot_id=lambda: "boot-a").copy_into(record) == 0
    assert _commands(record) == []


# -- journal -----------------------------------------------------------------------


class _Journal:
    def __init__(self, output: str):
        self.calls = []
        self.output = output

    def __call__(self, command, **kwargs):
        self.calls.append(command)
        return SimpleNamespace(returncode=0, stdout=self.output)


def test_journal_copies_this_boot_the_kernel_and_leaves_out_heartbeats(tmp_path):
    journal = _Journal('a "POST /session/heartbeat HTTP/1.1" 200\nreal line\n-- cursor: s=1\n')
    copier = JournalCopier(run=journal, journalctl="journalctl")
    copier.copy_into(tmp_path, START)
    assert all("--boot" in call for call in journal.calls)
    assert any("--dmesg" in call for call in journal.calls)
    text = (tmp_path / "journal" / "runtime_api.log").read_text()
    assert "heartbeat HTTP" not in text and "real line" in text
    assert "1 session heartbeat access line(s) left out" in text
    assert (tmp_path / "journal" / "kernel.log").is_file()


# -- message definitions -----------------------------------------------------------


def test_definitions_cover_action_feedback_types(tmp_path):
    bag = tmp_path / "rosbag"
    bag.mkdir()
    (bag / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": {"topics_with_message_count": [
        {"topic_metadata": {"name": "/a/_action/feedback", "type": "action_msgs/msg/GoalStatusArray"}},
        {"topic_metadata": {"name": "/x", "type": "std_msgs/msg/Header"}},
        {"topic_metadata": {"name": "/nope", "type": "no_such_pkg/msg/Nope"}},
    ]}}))
    result = definitions.write_definitions(tmp_path)
    document = json.loads((tmp_path / definitions.DEFINITIONS_FILE).read_text())
    assert document["encoding"] == "ros2msg"
    assert "action_msgs/GoalStatus[] status_list" in document["types"]["action_msgs/msg/GoalStatusArray"]
    assert "MSG: builtin_interfaces/Time" in document["types"]["std_msgs/msg/Header"]
    assert result["missing"] and result["missing"][0].startswith("no_such_pkg/msg/Nope")


def test_action_feedback_definition_includes_its_nested_types():
    text = definitions.message_definition("action_tutorials_interfaces/action/Fibonacci_FeedbackMessage") \
        if _has("action_tutorials_interfaces") else definitions.message_definition(
            "example_interfaces/action/Fibonacci_FeedbackMessage")
    assert text.startswith("unique_identifier_msgs/UUID goal_id\n")
    assert "MSG: unique_identifier_msgs/UUID\nuint8[16] uuid" in text
    assert "_Feedback feedback" in text and "int32[] " in text


def _has(package: str) -> bool:
    try:
        __import__(package)
        return True
    except ImportError:
        return False



def _big_dirty_version(count: int = 9242) -> dict:
    return {
        "schema": "iii.workspace-version/v1",
        "available": True,
        "commit": "a" * 40,
        "describe": "III-v2.2-1-gaaaaaaa-dirty",
        "dirty": True,
        "dirty_paths": [f"cc_ws/file_{index:05d}" for index in range(count)],
        "diff_sha256": "28581bef05cc9410",
    }


def test_software_lists_a_bounded_number_of_dirty_paths_with_their_count(tmp_path):
    # Workstation 2026-12-10: 9242 untracked files made every flight.yaml a
    # megabyte, rewritten at every record update; boots took minutes.
    (tmp_path / ".git").mkdir()
    record = software.software_version(tmp_path, git_version=lambda root: _big_dirty_version())
    version = record["version"]
    assert len(version["dirty_paths"]) == 50
    assert version["dirty_path_count"] == 9242 and version["dirty_paths_truncated"] is True
    assert "9242 dirty paths" in record["summary"]


def _write_flight(folder: Path, started: str, *, ended: str | None, software_size: int) -> None:
    folder.mkdir(parents=True)
    data = {"id": folder.name, "profile": "sim", "started_at": started}
    if ended:
        data.update(ended_at=ended, end_reason="shutdown")
    data["rosbag"] = {"directories": [], "size_bytes": 0}
    data["software"] = {"version": {"dirty_paths": [f"p{index}" for index in range(software_size)]}}
    (folder / layout.FLIGHT_FILE).write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")


def test_flight_spans_read_only_the_head_and_are_parsed_once_until_the_file_changes(tmp_path, monkeypatch):
    root = tmp_path / "sim"
    first = root / "2026-12-10" / "2026-12-10_07-03-56Z"
    second = root / "2026-12-10" / "2026-12-10_07-08-56Z"
    _write_flight(first, "2026-12-10T07:03:56Z", ended="2026-12-10T07:08:56Z", software_size=20000)
    _write_flight(second, "2026-12-10T07:08:56Z", ended=None, software_size=20000)

    loaded = []
    original = layout.load_yaml
    monkeypatch.setattr(layout, "load_yaml", lambda text: loaded.append(len(text)) or original(text))
    spans = layout.list_flights(root)
    assert [span.id for span in spans] == [first.name, second.name]
    assert not spans[0].open and spans[1].open
    # Only each head was parsed, never the large software section.
    assert len(loaded) == 2 and max(loaded) < 2000
    layout.list_flights(root)
    assert len(loaded) == 2  # cached: nothing changed
    record = FlightRecord.attach(second)
    record.close("shutdown", datetime(2026, 12, 10, 7, 20, tzinfo=timezone.utc))
    before = len(loaded)
    spans = layout.list_flights(root)
    assert not spans[1].open and len(loaded) == before + 1  # only the changed one is read again
    head = layout.read_flight_head(second)
    assert "software" not in head and head["end_reason"] == "shutdown"
