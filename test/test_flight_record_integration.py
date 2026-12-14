"""A flight opened and closed with the real recorder, ROS inputs and resource
monitor, then verified as complete (docs/flight-data.md "Verification").

Needs ROS 2 with ``ros2 bag`` (the devcontainer); it runs about 20 s. The PX4
link and the journal are fakes; the configuration server's feed and the
mission status come over ROS as the real ones publish them.
"""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path
import shutil
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("iii_drone_interfaces")
flight_record = pytest.importorskip("iii_drone_contracts.flight_record")

from iii_drone_supervision.flight_data import layout  # noqa: E402
from iii_drone_supervision.flight_data.controller import FlightDataController  # noqa: E402
from iii_drone_supervision.flight_data.recorder import (  # noqa: E402
    BagRecorder,
    flight_recorder_executable,
    parse_manifest,
)
from iii_drone_supervision.flight_data.runtime_events import RuntimeEventCopier  # noqa: E402
from iii_drone_supervision.flight_data.software import software_version  # noqa: E402

from test_flight_data_controller import FakeJournal, FakeLink  # noqa: E402

pytestmark = pytest.mark.skipif(shutil.which("ros2") is None, reason="needs ros2 bag (the devcontainer)")

ACTIVE_SET = "/configuration/configuration_server/active_set"
UPDATES = "/configuration/configuration_server/parameter_updates"


def _iso(moment: datetime | None = None) -> str:
    return (moment or datetime.now(timezone.utc)).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def _catalog(root: Path) -> tuple[Path, str, list[str]]:
    catalog = root / "mission_catalog"
    (catalog / "assets" / "sha256").mkdir(parents=True)
    assets = []
    for kind, name, data in (("mission_specification", "mission_specification/it.yaml", b"mission: it\n"),
                             ("behavior_tree", "behavior_trees/it.xml", b"<root BTCPP_format=\"4\"/>\n")):
        digest = hashlib.sha256(data).hexdigest()
        (catalog / "assets" / "sha256" / digest).write_bytes(data)
        assets.append({"asset_id": f"sha256:{digest}", "content_hash": f"sha256:{digest}", "kind": kind,
                       "logical_name": name})
    entry_hash = "sha256:" + "1" * 64
    (catalog / "catalog.json").write_text(json.dumps({
        "catalog_hash": "sha256:" + "2" * 64, "assets": assets,
        "entries": [{"id": "integration-hover", "entry_hash": entry_hash, "assets": assets}]}))
    return catalog, entry_hash, [asset["asset_id"] for asset in assets]


def _wait(condition, timeout: float = 15.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.1)
    return condition()


@pytest.mark.parametrize("recorder_name", ["flight_recorder", "ros2 bag record"])
def test_a_flight_is_recorded_completely(tmp_path, recorder_name):
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from iii_drone_interfaces.msg import MissionModeStatus

    executable = flight_recorder_executable() if recorder_name == "flight_recorder" else None
    if recorder_name == "flight_recorder" and executable is None:
        pytest.skip("iii_drone_core's flight_recorder is not installed")
    # It publishes a fake mission and configuration updates on the real topic
    # names: only ever in the session's own domain on this host (conftest),
    # never into a running SIM's flight record.
    assert os.environ.get("III_ROS_TEST_DOMAIN_ISOLATED") == "1", "no private ROS domain (conftest)"
    assert os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
    if not rclpy.ok():
        rclpy.init()
    workspace = tmp_path / "ws"
    (workspace / ".iii-deployment").mkdir(parents=True)
    version = {"available": True, "commit": "c" * 40, "describe": "cccccccc-dirty", "dirty": True,
               "dirty_paths": ["src/III-Drone-Core/x.cpp"], "diff_sha256": "abcd", "lock_deviations": {}}
    (workspace / ".iii-deployment" / "stamp.json").write_text(json.dumps({
        "deployment": {"deployed_at": _iso(), "deployed_from": {"host": "laptop"}, "version": version}}))
    sessions = tmp_path / "ros-log" / "sessions" / "runtime-it"
    sessions.mkdir(parents=True)
    # The Runtime API names its session's boot (docs/flight-data.md "Operator commands").
    (sessions / "session.json").write_text(json.dumps({
        "session_id": "runtime-it", "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        "pid": 1, "monotonic_ns": 1}))
    catalog, entry_hash, asset_ids = _catalog(tmp_path)
    sleeper = subprocess.Popen(["sleep", "60"])
    manifest = parse_manifest({"topics": [ACTIVE_SET, UPDATES, "/mission/status"]}, "sim")
    link = FakeLink()
    controller = FlightDataController(
        root=tmp_path / "flight-data",
        environ={"III_SYSTEM_PROFILE": "sim"},
        link=link,
        clock_keeper_factory=lambda *args, **kwargs: _Nothing(),
        downloader_factory=lambda *args, **kwargs: _Nothing(),
        recorder_factory=lambda manifest_: BagRecorder(
            manifest_, handover_overlap_s=1.0, recorder_executable=lambda: executable
        ),
        manifest_loader=lambda name: (manifest, None),
        journal=FakeJournal(),
        fallback_logs_dir=tmp_path / "runtime-logs",
        host="it",
        processes=lambda: {"sleeper": sleeper.pid},
        software=lambda: software_version(workspace),
        runtime_events=RuntimeEventCopier(tmp_path / "ros-log"),
        mission_catalogs=lambda: [catalog],
        clock_state=lambda: type("Clock", (), {"applicable": False, "settled": True, "detail": ""})(),
    )
    node = rclpy.create_node("flight_record_integration")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    active_pub = node.create_publisher(String, ACTIVE_SET, latched)
    update_pub = node.create_publisher(String, UPDATES, QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mission_pub = node.create_publisher(MissionModeStatus, "/mission/status", latched)
    try:
        controller.start()
        controller.on_boot("sim")
        first = controller._record
        assert first is not None
        active = {"schema": "iii.configuration-active-set/v1", "published_at": _iso(), "server_started_at": _iso(),
                  "parameter_set": "tracked/default.yaml", "source_file": "/x/default.yaml",
                  "source_file_sha256": "f" * 64, "revision": 3, "session_id": "s", "wal_sequence": 5,
                  "parameter_count": 2, "values": {"/a": 1.0, "/b": "x"}, "pending_boot_values": {}}
        active_pub.publish(String(data=json.dumps(active)))
        assert _wait(lambda: (first.path / "parameters" / "active.yaml").is_file())
        update = {"schema": "iii.configuration-parameter-update/v1", "t": _iso(), "kind": "committed",
                  "session_id": "s", "wal_sequence": 6, "revision": 4, "operator_id": "remote-cli", "source": "cli",
                  "changes": [{"name": "/a", "old": 1.0, "new": 2.0, "result": "applied_live"}]}
        update_pub.publish(String(data=json.dumps(update)))
        assert _wait(lambda: (first.path / "parameters" / "updates.jsonl").is_file())
        with (sessions / "runtime-api.jsonl").open("w") as stream:
            stream.write(json.dumps({"event": {"category": "command_decision", "timestamp": _iso(),
                                               "command_id": "runtime.start", "request_id": "r",
                                               "details": {"client_label": "remote-cli", "accepted": True}}}) + "\n")

        link.armed = True
        status = MissionModeStatus(mission_active=True, active_catalog_id="integration-hover",
                                   active_entry_hash=entry_hash, catalog_hash="sha256:" + "2" * 64,
                                   active_specification_asset_id=asset_ids[0],
                                   active_behavior_tree_asset_ids=[asset_ids[1]])
        mission_pub.publish(status)
        assert _wait(lambda: (first.path / "missions" / "integration-hover" / "mission.yaml").is_file())
        mission_pub.publish(MissionModeStatus(mission_active=False))
        time.sleep(4.0)  # a few resource samples and bag seconds
        link.armed = False  # the cut
        assert _wait(lambda: controller._record is not None and controller._record is not first)
        second = controller._record
        # The boot's recorder split its bag (no second recorder); its definitions follow.
        assert _wait(lambda: (first.path / "rosbag_definitions.json").is_file(), timeout=30.0)
        controller.on_shutdown()
    finally:
        controller.close("shutdown")
        node.destroy_node()
        sleeper.kill()
        sleeper.wait()

    checks = flight_record.verify_flight(first.path)
    levels = {check.part: (check.level, check.text) for check in checks}
    failing = [check for check in checks if check.level != flight_record.OK]
    assert not failing, failing
    for part in ("record", "software", "parameters", "parameter updates", "bag definitions", "missions",
                 "resources", "logs"):
        assert levels[part][0] == flight_record.OK, (part, levels[part])
    assert "cccccccc-dirty" in levels["software"][1]
    events = [event["event"] for event in flight_record.read_timeline(first.path / layout.TIMELINE_FILE)]
    for name in ("processes_running", "parameters_recorded", "parameter_updated", "mission_started",
                 "mission_content_recorded", "operator_command", "flight_closed"):
        assert name in events, name
    assert (first.path / "logs" / "sleeper" / "output.log").read_text().startswith("[flight_data] flight")
    # One recorder for both flights: the cut split its bag through the recorder's
    # split service (no restart), each flight holds its own closed file.
    first_bag = [p for p in (first.path / "rosbag").glob("*.mcap")]
    second_bag = [p for p in (second.path / "rosbag").glob("*.mcap")]
    assert first_bag and second_bag
    timeline = flight_record.read_timeline(first.path / layout.TIMELINE_FILE)
    split = [e for e in timeline if e["event"] == "recording_stopped"]
    assert len(split) == 1 and split[0].get("split") is True and "error" not in split[0], split
    second_timeline = flight_record.read_timeline(second.path / layout.TIMELINE_FILE)
    started = [e for e in second_timeline if e["event"] == "recording_started"]
    assert started[0].get("split") is True and started[0]["recording"] == split[0]["recording"]
    assert flight_yaml_segments(first.path) == [{"bag": "rosbag", "recording": split[0]["recording"],
                                                 "files": [p.name for p in first_bag], "split": True}]
    # Reindexed: the flight's own metadata.yaml, with every topic of the manifest.
    metadata = (first.path / "rosbag" / "metadata.yaml").read_text()
    for topic in (ACTIVE_SET, UPDATES, "/mission/status"):
        assert f"name: {topic}" in metadata, topic
    log = (first.path / "logs" / "ros2_bag" / "output.log").read_text()
    assert f"Subscribed to topic '{ACTIVE_SET}'" in log
    assert (first.path / "logs" / "ros2_bag" / "recorder_parameters.yaml").is_file() == (executable is not None)
    assert os.path.getsize(first.path / "resources.jsonl") > 0


def flight_yaml_segments(path):
    import yaml

    return (yaml.safe_load((path / "flight.yaml").read_text()).get("rosbag") or {}).get("segments")


class _Nothing:
    enabled = False

    def __getattr__(self, name):
        return lambda *args, **kwargs: {}
