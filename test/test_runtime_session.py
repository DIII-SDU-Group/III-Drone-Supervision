import asyncio
from datetime import datetime, timezone
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
import subprocess
import time

import yaml

from iii_drone_supervision import runtime_session
from iii_drone_supervision.runtime_session import (
    JournalExporter,
    open_session,
    prune_sessions,
    resolve_flight_data_root,
)
from iii_drone_supervision.service_manager import ServiceProcess
from iii_drone_supervision.system_daemon import _handle_request, _SessionJournalCopier
from iii_drone_supervision.system_manager import EntityRuntimeState, SystemManager
from iii_drone_supervision.system_spec import SystemServiceSpec
import iii_drone_supervision.system_manager as system_manager_module


START = datetime(2026, 12, 1, 14, 15, 2, tzinfo=timezone.utc)


def _read(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _open(tmp_path, **kwargs):
    kwargs.setdefault("now", START)
    kwargs.setdefault("host", "iii-pi")
    kwargs.setdefault("source", lambda: "v2.2-3-gabc")
    return open_session("real", root=tmp_path, **kwargs)


def test_open_session_creates_the_folder_and_session_yaml(tmp_path):
    session = _open(tmp_path, start_reason="operator start")

    assert session.session_id == "2026-12-01_14-15-02Z"
    assert session.directory == tmp_path / "real" / "logs" / "2026-12-01" / "2026-12-01_14-15-02Z"
    assert _read(session.directory / "session.yaml") == {
        "session_id": "2026-12-01_14-15-02Z",
        "profile": "real",
        "host": "iii-pi",
        "started_at": "2026-12-01T14:15:02Z",
        "start_reason": "operator start",
        "source": "v2.2-3-gabc",
    }
    assert session.status() == {
        "session_id": "2026-12-01_14-15-02Z",
        "session_dir": str(session.directory),
        "session_started_at": "2026-12-01T14:15:02Z",
    }


def test_open_session_defaults_the_start_reason_and_suffixes_a_clash(tmp_path):
    first = _open(tmp_path)
    second = _open(tmp_path)
    third = _open(tmp_path)

    assert _read(first.directory / "session.yaml")["start_reason"] == "system start"
    assert [first.session_id, second.session_id, third.session_id] == [
        "2026-12-01_14-15-02Z",
        "2026-12-01_14-15-02Z_2",
        "2026-12-01_14-15-02Z_3",
    ]


def test_session_end_records_the_reason_once_and_resume_reopens_it(tmp_path):
    session = _open(tmp_path)

    session.end("auto stop: disarmed", now=datetime(2026, 12, 1, 15, 0, 0, tzinfo=timezone.utc))
    session.end("system shutdown")
    record = _read(session.directory / "session.yaml")
    assert record["ended_at"] == "2026-12-01T15:00:00Z"
    assert record["end_reason"] == "auto stop: disarmed"

    session.resume()
    assert "ended_at" not in _read(session.directory / "session.yaml")

    session.end(None)
    assert _read(session.directory / "session.yaml")["end_reason"] == "system stop"


def test_prepare_entity_creates_the_ros_log_folder_and_environment(tmp_path):
    session = _open(tmp_path)

    directory, environment = session.prepare_entity("mission_executor")

    assert directory == session.directory / "mission_executor"
    assert (directory / "ros").is_dir()
    assert environment == {
        "III_SESSION_ID": session.session_id,
        "III_SESSION_DIR": str(session.directory),
        "ROS_LOG_DIR": str(directory / "ros"),
    }


def test_flight_data_root_follows_the_workspace_unless_overridden(tmp_path, monkeypatch):
    monkeypatch.delenv("III_FLIGHT_DATA_ROOT", raising=False)
    monkeypatch.setenv("WORKSPACE_DIR", str(tmp_path / "ws"))
    assert resolve_flight_data_root() == tmp_path / "ws" / "flight-data"

    monkeypatch.setenv("III_FLIGHT_DATA_ROOT", str(tmp_path / "isolated"))
    assert resolve_flight_data_root() == tmp_path / "isolated"


def _session_folder(logs: Path, session_id: str, size: int) -> Path:
    folder = logs / session_id[:10] / session_id
    folder.mkdir(parents=True)
    (folder / "data.log").write_bytes(b"x" * size)
    return folder


def test_retention_deletes_the_oldest_whole_sessions_beyond_the_budget(tmp_path):
    logs = tmp_path / "real" / "logs"
    oldest = _session_folder(logs, "2026-11-01_10-00-00Z", 400)
    older = _session_folder(logs, "2026-11-02_10-00-00Z", 400)
    clash = _session_folder(logs, "2026-11-02_10-00-00Z_2", 400)
    newer = _session_folder(logs, "2026-11-03_10-00-00Z", 400)
    ground = logs / "ground" / "2026-11-01"
    ground.mkdir(parents=True)
    (ground / "gc.log").write_bytes(b"g" * 5000)
    stray = logs / "2026-11-01" / "notes"
    stray.mkdir()

    removed = prune_sessions(logs, 1000, keep=newer)

    assert removed == [older, oldest]
    assert newer.exists() and clash.exists()
    assert not older.exists() and not oldest.exists()
    # Emptied date folders go; foreign folders and ground/ stay.
    assert stray.exists() and ground.exists()
    assert not (logs / "2026-11-02" / "2026-11-02_10-00-00Z").exists()


def test_retention_never_deletes_the_active_session(tmp_path):
    logs = tmp_path / "real" / "logs"
    older = _session_folder(logs, "2026-11-01_10-00-00Z", 400)
    active = _session_folder(logs, "2026-11-02_10-00-00Z", 4000)

    assert prune_sessions(logs, 1000, keep=active) == [older]
    assert active.exists()


def test_open_session_applies_the_configured_retention(tmp_path, monkeypatch):
    logs = tmp_path / "real" / "logs"
    old = _session_folder(logs, "2026-11-01_10-00-00Z", 5000)
    monkeypatch.setenv("III_SESSION_LOG_MAX_BYTES", "1000")

    session = _open(tmp_path)

    assert not old.exists() and not old.parent.exists()
    assert session.directory.exists()


class _FakeJournalctl:
    def __init__(self, outputs):
        self.outputs = list(outputs)
        self.commands = []

    def __call__(self, command, **kwargs):
        self.commands.append(command)
        return subprocess.CompletedProcess(command, 0, stdout=self.outputs.pop(0), stderr="")


def test_journal_exporter_appends_from_the_session_start_then_from_the_cursor(tmp_path):
    session = _open(tmp_path)
    journalctl = _FakeJournalctl([
        "2026-12-01T14:15:03.000001+0000 pi python[1]: api started\n-- cursor: s=1\n",
        "2026-12-01T14:15:40.000001+0000 pi python[1]: api request\n-- cursor: s=2\n",
        "-- cursor: s=2\n",
    ])
    exporter = JournalExporter(
        units={"runtime_api": "iii-runtime-api.service"}, journalctl="/bin/journalctl", run=journalctl
    )

    exporter.export(session)
    exporter.export(session)
    exporter.export(session)

    first, second, third = journalctl.commands
    assert first[:3] == ["/bin/journalctl", "--unit", "iii-runtime-api.service"]
    assert "short-iso-precise" in first
    assert first[first.index("--since") + 1] == "2026-12-01 14:15:02 UTC"
    assert second[second.index("--after-cursor") + 1] == "s=1"
    assert third[third.index("--after-cursor") + 1] == "s=2"
    log = (session.directory / "journal" / "runtime_api.log").read_text(encoding="utf-8")
    assert log.splitlines() == [
        "2026-12-01T14:15:03.000001+0000 pi python[1]: api started",
        "2026-12-01T14:15:40.000001+0000 pi python[1]: api request",
    ]


def test_journal_exporter_skips_silently_without_journalctl_or_on_failure(tmp_path):
    session = _open(tmp_path)
    calls = []
    unavailable = JournalExporter(journalctl="", run=lambda *a, **k: calls.append(a))
    unavailable.export(session)
    assert calls == [] and not unavailable.available

    def failing(command, **kwargs):
        return subprocess.CompletedProcess(command, 1, stdout="", stderr="no such unit")

    JournalExporter(journalctl="/bin/journalctl", run=failing).export(session)
    assert not (session.directory / "journal" / "runtime_api.log").exists()


def test_journal_copier_gives_a_replaced_session_a_last_copy(tmp_path):
    first = _open(tmp_path)
    second = _open(tmp_path)
    exported = []
    exporter = SimpleNamespace(available=True, export=lambda session: exported.append(session))
    manager = SimpleNamespace(session=first)
    manager.active_session = lambda: manager.session
    copier = _SessionJournalCopier(manager, exporter, period_sec=3600)

    copier.copy_once()
    manager.session = None
    copier.copy_once()
    manager.session = second
    copier.copy_once()

    assert exported == [first, first, None, second]


def _booted_manager(session):
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = True
    manager._profile_name = "real"
    manager._session = session
    manager._entity_states = {}
    manager._service_runtimes = {}
    manager._ensure_ros_runtime = lambda: None
    manager._return_with_health = lambda payload: payload
    manager._service_statuses = lambda: {}
    manager.managed_node_ids = lambda: ["mission_executor"]
    return manager


class _Supervisor:
    def _get_node_states(self):
        return {}

    def stop(self, **_kwargs):
        return True, []

    def start(self, **_kwargs):
        return True, []

    def shutdown(self, **_kwargs):
        return None

    def destroy(self):
        return None

    def wait_for_managed_nodes(self, **_kwargs):
        return True, []

    def cached_node_states(self):
        return {}


def test_boot_opens_a_session_and_passes_it_to_every_entity(tmp_path, monkeypatch):
    monkeypatch.setenv("III_FLIGHT_DATA_ROOT", str(tmp_path))
    monkeypatch.setattr(runtime_session, "_workspace_source", lambda: "")
    built = {}
    manager = SystemManager.__new__(SystemManager)
    manager._lock = Lock()
    manager._booted = False
    manager._launch_generation = 0
    manager._node = None
    manager._service_runtimes = {}
    manager._ensure_ros_runtime = lambda: None
    manager._return_with_health = lambda payload: payload
    manager.tmux_session_spec = lambda: {}

    def build_launch_description(profile_name, generation, session):
        built["launch"] = session
        return system_manager_module.LaunchDescription([])

    def build_services(profile_name, session):
        built["services"] = session

    manager._build_launch_description = build_launch_description
    manager._build_services = build_services

    class _LaunchService:
        def include_launch_description(self, _description):
            return None

        async def run_async(self):
            return 0

    monkeypatch.setattr(system_manager_module, "LaunchService", _LaunchService)
    monkeypatch.setattr(system_manager_module, "Supervisor", lambda *_a, **_k: _Supervisor())
    monkeypatch.setattr(system_manager_module.time, "sleep", lambda _s: None)

    async def boot():
        return manager.boot("real", reason="operator start")

    result = asyncio.run(boot())

    session = manager.active_session()
    assert built == {"launch": session, "services": session}
    assert result["session_id"] == session.session_id
    assert result["session_dir"] == str(session.directory)
    assert session.directory.parent.parent == tmp_path / "real" / "logs"
    assert _read(session.directory / "session.yaml")["start_reason"] == "operator start"


def test_whole_system_stop_ends_the_session_with_its_reason(tmp_path):
    session = _open(tmp_path)
    manager = _booted_manager(session)
    manager._supervisor = _Supervisor()

    selected = manager.stop(cleanup=True, select_nodes=["mission_executor"], include_dependencies=False,
                            reason="partial")
    assert selected["success"] and "ended_at" not in _read(session.directory / "session.yaml")

    manager.stop(cleanup=True, select_nodes=[], include_dependencies=False, reason="auto stop: disarmed")
    record = _read(session.directory / "session.yaml")
    assert record["end_reason"] == "auto stop: disarmed"
    assert "ended_at" in record
    # The processes run on: the stopped session is still the one reported.
    assert manager.status()["session_id"] == session.session_id
    assert manager.runtime_snapshot()["session_dir"] == str(session.directory)


def test_start_after_a_whole_system_stop_resumes_the_session(tmp_path):
    session = _open(tmp_path)
    manager = _booted_manager(session)
    manager._supervisor = _Supervisor()
    manager._start_profile_services = lambda *_a, **_k: {}
    manager._nodes_blocked_by_services = lambda *_a: {}

    manager.stop(cleanup=True, select_nodes=[], include_dependencies=False)
    assert _read(session.directory / "session.yaml")["end_reason"] == "system stop"
    manager.start(activate=True, select_nodes=[], include_dependencies=False)

    assert "ended_at" not in _read(session.directory / "session.yaml")


def test_shutdown_ends_the_session_and_clears_it(tmp_path):
    session = _open(tmp_path)
    manager = _booted_manager(session)
    manager._supervisor = _Supervisor()
    manager._launch_service = None
    manager._launch_task = None
    manager._launch_generation = 1

    asyncio.run(manager.shutdown_runtime(select_nodes=[], include_dependencies=False,
                                         reason="auto stop: mission ended while disarmed"))

    record = _read(session.directory / "session.yaml")
    assert record["end_reason"] == "auto stop: mission ended while disarmed"
    assert manager.active_session() is None
    assert manager.status()["session_id"] is None


def test_shutdown_keeps_the_end_of_an_already_stopped_session(tmp_path):
    session = _open(tmp_path)
    session.end("auto stop: disarmed")
    manager = _booted_manager(session)
    manager._supervisor = _Supervisor()
    manager._launch_service = None
    manager._launch_task = None
    manager._launch_generation = 1

    asyncio.run(manager.shutdown_runtime(select_nodes=[], include_dependencies=False))

    assert _read(session.directory / "session.yaml")["end_reason"] == "auto stop: disarmed"


def test_daemon_passes_the_optional_reason_through():
    calls = []

    class _Manager:
        def boot(self, profile, reason=None):
            calls.append(("boot", reason))
            return {}

        def stop(self, **kwargs):
            calls.append(("stop", kwargs["reason"]))
            return {}

        def shutdown_runtime(self, **kwargs):
            calls.append(("shutdown", kwargs["reason"]))
            return {}

    manager = _Manager()
    asyncio.run(_handle_request(manager, {"command": "boot", "profile": "real", "reason": "rc switch"}))
    asyncio.run(_handle_request(manager, {"command": "stop", "cleanup": True, "select_nodes": [],
                                          "include_dependencies": False, "reason": "auto stop: disarmed"}))
    asyncio.run(_handle_request(manager, {"command": "shutdown", "select_nodes": [],
                                          "include_dependencies": False}))

    assert calls == [("boot", "rc switch"), ("stop", "auto stop: disarmed"), ("shutdown", None)]


def test_service_process_gets_the_session_environment(tmp_path):
    output = tmp_path / "env.txt"
    spec = SystemServiceSpec(
        service_id="demo_service",
        command_factory=lambda profile: f"echo \"$III_SESSION_ID $III_SESSION_DIR\" > {output}",
        restart_on_exit=False,
        stop_timeout_sec=1.0,
    )
    service = ServiceProcess(
        spec, "sim", None, tmp_path / "demo_service",
        environment={"III_SESSION_ID": "2026-12-01_14-15-02Z", "III_SESSION_DIR": "/s"},
    )
    try:
        assert service.start()["success"]
        deadline = time.time() + 3.0
        while time.time() < deadline and not (output.exists() and output.read_text().strip()):
            time.sleep(0.05)
        assert output.read_text().strip() == "2026-12-01_14-15-02Z /s"
    finally:
        service.destroy()
