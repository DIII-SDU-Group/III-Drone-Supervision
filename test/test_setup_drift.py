"""Setup drift: a long-running process notices its setup or code changed on disk (docs: "Setup drift")."""

import io
import json
import os
from pathlib import Path
import types

from iii_drone_supervision import setup_drift
from iii_drone_supervision.setup_drift import SetupFingerprint


def _workspace(tmp_path: Path) -> Path:
    workspace = tmp_path / "ws"
    (workspace / "setup").mkdir(parents=True)
    (workspace / "setup" / "setup_dev.bash").write_text(
        'if [ "${III_PYTHON_DEBUG:-0}" = "1" ]; then\n    source python_debug_ports.bash\nfi\n')
    (workspace / "setup" / "python_debug_ports.bash").write_text("export CHARGER_GRIPPER_DEBUG_PORT=49163\n")
    (workspace / "build" / "iii_drone_supervision").mkdir(parents=True)
    (workspace / "build" / "iii_drone_supervision" / "system_spec.py").write_text('COARSE_CLOCK_TOPIC = None\n')
    (workspace / ".venv" / "lib").mkdir(parents=True)
    (workspace / ".venv" / "lib" / "third_party.py").write_text("x = 1\n")
    return workspace


def _modules(workspace: Path) -> dict:
    return {
        "iii_drone_supervision.system_spec": types.SimpleNamespace(
            __file__=str(workspace / "build" / "iii_drone_supervision" / "system_spec.py")),
        "third_party": types.SimpleNamespace(__file__=str(workspace / ".venv" / "lib" / "third_party.py")),
        "os": os,
        "builtin_like": types.SimpleNamespace(),
    }


def _fingerprint(workspace: Path, *, environ: dict | None = None, host_env_files=()) -> SetupFingerprint:
    environ = {"WORKSPACE_DIR": str(workspace), "III_SYSTEM_PROFILE": "sim",
               "CHARGER_GRIPPER_DEBUG_PORT": "49163", "SUPERVISOR_DEBUG_PORT": "49160",
               **(environ or {})}
    return SetupFingerprint(environ=environ, modules=_modules(workspace), host_env_files=host_env_files,
                            now=lambda: "2026-12-11T20:40:00Z")


def _touch(path: Path, text: str) -> None:
    path.write_text(text)
    # A rewrite within the same mtime tick and size must still count.
    stat = path.stat()
    os.utime(path, ns=(stat.st_atime_ns, stat.st_mtime_ns + 1_000_000))


def test_a_fresh_process_runs_its_current_setup(tmp_path):
    workspace = _workspace(tmp_path)
    snapshot = _fingerprint(workspace).snapshot()
    assert snapshot["state"] == "current"
    assert snapshot["changed"] == []
    assert snapshot["started_at"] == "2026-12-11T20:40:00Z"
    # What the process hands its children: the profile and the debugger ports.
    assert snapshot["environment"] == {
        "III_SYSTEM_PROFILE": "sim",
        "debug_ports": ["CHARGER_GRIPPER_DEBUG_PORT", "SUPERVISOR_DEBUG_PORT"],
    }


def test_a_changed_setup_script_is_drift(tmp_path):
    """The 2026-12-11 case: setup_dev.bash made the debugger ports opt-in after the daemon started."""
    workspace = _workspace(tmp_path)
    fingerprint = _fingerprint(workspace)
    _touch(workspace / "setup" / "setup_dev.bash", "# debugger ports only with III_PYTHON_DEBUG=1\n")
    snapshot = fingerprint.snapshot()
    assert snapshot["state"] == "changed"
    assert snapshot["changed"] == ["setup/setup_dev.bash"]
    assert "setup/setup_dev.bash" in snapshot["detail"]
    assert "2026-12-11T20:40:00Z" in snapshot["detail"]


def test_changed_daemon_code_is_drift_and_the_venv_is_not_followed(tmp_path):
    """The other half: system_spec gained the coarse clock remap after the daemon imported it."""
    workspace = _workspace(tmp_path)
    fingerprint = _fingerprint(workspace)
    _touch(workspace / "build" / "iii_drone_supervision" / "system_spec.py",
           'COARSE_CLOCK_TOPIC = "/simulation/clock_coarse"\n')
    _touch(workspace / ".venv" / "lib" / "third_party.py", "x = 2\n")
    assert fingerprint.snapshot()["changed"] == ["iii_drone_supervision.system_spec (code)"]


def test_a_created_or_removed_env_file_is_drift(tmp_path):
    workspace = _workspace(tmp_path)
    host_env = tmp_path / "etc" / "runtime.env"
    host_env.parent.mkdir()
    host_env.write_text("III_SYSTEM_PROFILE=real\n")
    fingerprint = _fingerprint(workspace, host_env_files=(str(host_env),))
    (workspace / ".config").mkdir()
    (workspace / ".config" / "iii-dev.env").write_text("III_PYTHON_DEBUG=1\n")
    host_env.unlink()
    assert fingerprint.snapshot()["changed"] == [str(host_env), ".config/iii-dev.env"]


def test_a_restored_input_is_current_again(tmp_path):
    workspace = _workspace(tmp_path)
    fingerprint = _fingerprint(workspace)
    script = workspace / "setup" / "setup_dev.bash"
    original = script.read_text()
    _touch(script, "changed\n")
    assert fingerprint.snapshot()["state"] == "changed"
    _touch(script, original)
    assert fingerprint.snapshot()["state"] == "current"


def test_setup_scripts_count_only_when_the_environment_came_from_one(tmp_path):
    """A Pi's units read /etc/iii/runtime.env and source no setup script: a deployed setup/ is no drift."""
    workspace = _workspace(tmp_path)
    fingerprint = SetupFingerprint(environ={"III_SYSTEM_PROFILE": "real"}, workspace=workspace,
                                   modules=_modules(workspace), host_env_files=())
    _touch(workspace / "setup" / "setup_dev.bash", "changed\n")
    assert fingerprint.snapshot()["state"] == "current"


def test_many_changes_are_named_up_to_a_bound(tmp_path):
    workspace = _workspace(tmp_path)
    for index in range(8):
        (workspace / "setup" / f"extra_{index}.bash").write_text("a\n")
    fingerprint = _fingerprint(workspace)
    for index in range(8):
        _touch(workspace / "setup" / f"extra_{index}.bash", "b\n")
    snapshot = fingerprint.snapshot()
    assert len(snapshot["changed"]) == 8
    assert snapshot["detail"].endswith("and 3 more")


def test_digests_are_cached_until_the_file_changes(tmp_path, monkeypatch):
    workspace = _workspace(tmp_path)
    fingerprint = _fingerprint(workspace)
    reads = []
    original = Path.read_bytes

    def counting(self):
        reads.append(self)
        return original(self)

    monkeypatch.setattr(Path, "read_bytes", counting)
    fingerprint.snapshot()
    fingerprint.snapshot()
    assert reads == []
    _touch(workspace / "setup" / "setup_dev.bash", "changed\n")
    fingerprint.snapshot()
    assert reads == [workspace / "setup" / "setup_dev.bash"]


def test_the_status_field_never_fails():
    assert setup_drift.snapshot_of(None)["state"] == "unknown"

    class _Broken:
        def snapshot(self):
            raise OSError("disk gone")

    assert setup_drift.snapshot_of(_Broken()) == {"state": "unknown", "detail": "setup drift check failed: disk gone"}


def test_the_daemon_reports_setup_drift_in_ping_status_and_runtime_status(tmp_path):
    from iii_drone_supervision.system_daemon import _DaemonHandler

    workspace = _workspace(tmp_path)
    fingerprint = _fingerprint(workspace)

    class _Manager:
        booted = False

        def status(self):
            return {"booted": False}

        def runtime_snapshot(self):
            return {"booted": False}

    class _Server:
        manager = _Manager()
        flight_data = None
        visualization = None
        runtime = None
        setup_drift = fingerprint

    def ask(request):
        handler = _DaemonHandler.__new__(_DaemonHandler)
        handler.server = _Server()
        handler.rfile = io.BytesIO((json.dumps(request) + "\n").encode())
        handler.wfile = io.BytesIO()
        handler.handle()
        return json.loads(handler.wfile.getvalue())

    assert ask({"command": "ping"})["result"]["setup_drift"]["state"] == "current"
    _touch(workspace / "setup" / "setup_dev.bash", "changed\n")
    for command in ("ping", "status", "runtime_status"):
        drift = ask({"command": command})["result"]["setup_drift"]
        assert drift["state"] == "changed", command
        assert drift["changed"] == ["setup/setup_dev.bash"], command


def test_code_loaded_after_the_fingerprint_is_added_without_retaking_the_files(tmp_path):
    """The daemon fingerprints first thing and adds the code its set-up loads afterwards."""
    workspace = _workspace(tmp_path)
    modules = {}
    fingerprint = SetupFingerprint(environ={"WORKSPACE_DIR": str(workspace)}, modules=modules, host_env_files=())
    # Changed during the start-up, after the fingerprint: drift, not the new baseline.
    _touch(workspace / "setup" / "setup_dev.bash", "changed during start-up\n")
    modules.update(_modules(workspace))
    assert fingerprint.record_loaded_modules(modules) == 1
    assert fingerprint.record_loaded_modules(modules) == 0
    assert fingerprint.snapshot()["changed"] == ["setup/setup_dev.bash"]
    _touch(workspace / "build" / "iii_drone_supervision" / "system_spec.py", "changed\n")
    assert fingerprint.snapshot()["changed"] == ["setup/setup_dev.bash", "iii_drone_supervision.system_spec (code)"]


def test_code_loaded_never_fails_the_process():
    setup_drift.code_loaded(None)

    class _Broken:
        def record_loaded_modules(self):
            raise RuntimeError("boom")

    setup_drift.code_loaded(_Broken())


def test_a_module_run_as_main_is_named_by_its_package(tmp_path):
    workspace = _workspace(tmp_path)
    source = str(workspace / "build" / "iii_drone_supervision" / "system_spec.py")
    main = types.SimpleNamespace(__file__=source,
                                 __spec__=types.SimpleNamespace(name="iii_drone_supervision.system_daemon"))
    found = setup_drift.loaded_workspace_modules(workspace, {"__main__": main, "__mp_main__": main})
    assert found == {"iii_drone_supervision.system_daemon": Path(source)}


def test_a_polled_reply_reuses_a_recent_comparison_and_a_fresh_one_compares_again(tmp_path):
    """runtime_status (polled several times a second) may reuse a comparison up to POLL_MAX_AGE_SEC old."""
    workspace = _workspace(tmp_path)
    clock = [100.0]
    fingerprint = SetupFingerprint(
        environ={"WORKSPACE_DIR": str(workspace)}, modules=_modules(workspace), host_env_files=(),
        now=lambda: "2026-12-11T20:40:00Z", clock=lambda: clock[0])
    stats = []
    original = os.stat

    def counting(path, *args, **kwargs):
        stats.append(path)
        return original(path, *args, **kwargs)

    assert fingerprint.snapshot(max_age_sec=5.0)["state"] == "current"
    _touch(workspace / "setup" / "setup_dev.bash", "changed\n")
    os_stat = setup_drift.os.stat
    setup_drift.os.stat = counting
    try:
        clock[0] += 4.9
        assert fingerprint.snapshot(max_age_sec=5.0)["state"] == "current"
        assert stats == []
        clock[0] += 0.2
        polled = fingerprint.snapshot(max_age_sec=5.0)
        assert polled["state"] == "changed" and polled["changed"] == ["setup/setup_dev.bash"]
        assert stats
    finally:
        setup_drift.os.stat = os_stat
    # A fresh comparison (ping, status) never reuses one.
    _touch(workspace / "setup" / "setup_dev.bash",
           'if [ "${III_PYTHON_DEBUG:-0}" = "1" ]; then\n    source python_debug_ports.bash\nfi\n')
    assert fingerprint.snapshot()["state"] == "current"
    assert setup_drift.snapshot_of(fingerprint, max_age_sec=5.0)["state"] == "current"
