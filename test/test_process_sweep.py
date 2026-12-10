"""Nothing III launched outlives a shutdown (process_sweep, SIM 2026-12-10).

The wrapped launches of crashed ``tf`` and ``sim_assets`` wrappers kept running
in sessions of their own; shutdown did not see them and the next boot ran a
second pair (two /clock bridges, TF time jumps, aborted moves).
"""

from __future__ import annotations

import asyncio
import os
import subprocess
import sys
import time
from threading import Lock

import pytest

from iii_drone_supervision import process_sweep
from iii_drone_supervision.system_manager import EntityRuntimeState, SystemManager


def _spawn(command: str, token: str | None, entity: str = "tf", wrapper_pid: int | None = None,
           new_session: bool = True) -> subprocess.Popen:
    env = dict(os.environ)
    for key in (process_sweep.RUNTIME_ENV, process_sweep.ENTITY_ENV, process_sweep.WRAPPER_PID_ENV):
        env.pop(key, None)
    if token is not None:
        env.update(process_sweep.supervised_environment(token, entity))
    if wrapper_pid is not None:
        env[process_sweep.WRAPPER_PID_ENV] = str(wrapper_pid)
    return subprocess.Popen(["/bin/bash", "-c", command], env=env, start_new_session=new_session)


def _wait_listed(token: str, count: int, **kwargs) -> list[dict]:
    deadline = time.monotonic() + 5.0
    found = []
    while time.monotonic() < deadline:
        found = process_sweep.find_supervised_processes(token, **kwargs)
        if len(found) >= count:
            return found
        time.sleep(0.05)
    return found


@pytest.fixture
def token(tmp_path):
    return str(tmp_path / "runtime")


@pytest.fixture
def processes():
    started: list[subprocess.Popen] = []
    yield started
    for process in started:
        if process.poll() is None:
            try:
                os.killpg(process.pid, 9)
            except ProcessLookupError:
                pass
            process.wait(timeout=5)


def test_the_sweep_ends_only_this_runtimes_processes_and_their_children(token, processes):
    # A wrapped launch with a child of its own, in a session of its own.
    leaked = _spawn("sleep 60 & sleep 60; wait", token, "sim_assets")
    other_runtime = _spawn("sleep 60", token + "-other", "sim_assets")
    unmarked = _spawn("sleep 60", None)
    processes.extend([leaked, other_runtime, unmarked])
    assert len(_wait_listed(token, 3)) >= 3  # bash and both sleeps

    result = process_sweep.sweep(token)

    assert {item["entity"] for item in result["leftovers"]} == {"sim_assets"}
    assert result["survivors"] == []
    assert leaked.wait(timeout=5) is not None
    assert process_sweep.find_supervised_processes(token) == []
    assert other_runtime.poll() is None
    assert unmarked.poll() is None


def test_a_process_that_ignores_sigterm_is_killed(token, processes):
    stubborn = _spawn("trap '' TERM; while true; do sleep 0.1; done", token, "tf")
    processes.append(stubborn)
    _wait_listed(token, 1)
    result = process_sweep.sweep(token, terminate_timeout_sec=0.3)
    assert result["leftovers"] and result["survivors"] == []
    assert stubborn.wait(timeout=5) is not None


def test_a_dead_wrappers_processes_are_ended_not_its_successors(token, processes):
    left_by_dead = _spawn("sleep 60", token, "tf", wrapper_pid=111111)
    of_respawned = _spawn("sleep 60", token, "tf", wrapper_pid=222222)
    of_other_entity = _spawn("sleep 60", token, "sim_assets", wrapper_pid=111111)
    processes.extend([left_by_dead, of_respawned, of_other_entity])
    _wait_listed(token, 3)

    result = process_sweep.sweep(token, entity_id="tf", wrapper_pid=111111)

    assert [item["pid"] for item in result["leftovers"]] and result["survivors"] == []
    assert left_by_dead.wait(timeout=5) is not None
    assert of_respawned.poll() is None
    assert of_other_entity.poll() is None


def test_the_sweep_never_ends_the_caller_or_needs_a_token(token):
    marked_env = dict(os.environ, **process_sweep.supervised_environment(token, "tf"))
    code = (
        "from iii_drone_supervision import process_sweep; import sys; "
        f"r = process_sweep.sweep({token!r}); print(len(r['leftovers']))"
    )
    out = subprocess.run([sys.executable, "-c", code], env=marked_env, capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == "0"
    assert process_sweep.sweep("") == {"leftovers": [], "survivors": []}


class _FlightData:
    def __init__(self):
        self.events = []
        self.shutdowns = 0

    def write_log(self, entity_id, text):
        pass

    def event(self, name, **fields):
        self.events.append((name, fields))

    def on_shutdown(self):
        self.shutdowns += 1

    def open_flight(self):
        return None


def test_shutdown_ends_and_reports_a_process_nothing_tracks(token, processes):
    orphan = _spawn("sleep 60", token, "tf", wrapper_pid=333333)
    processes.append(orphan)
    _wait_listed(token, 1)

    manager = SystemManager.__new__(SystemManager)
    manager._booted = True
    manager._lock = Lock()
    manager._launch_generation = 1
    manager._entity_states = {"tf": EntityRuntimeState(entity_id="tf", alive=False, generation=1, pid=None)}
    manager._service_runtimes = {}
    manager._launch_task = None
    manager._profile_name = "sim"
    manager._supervised_token = token
    manager._set_desired_active = lambda *_args, **_kwargs: None
    manager.managed_node_ids = lambda: ["tf"]
    manager._return_with_health = lambda payload: payload

    class _Supervisor:
        def shutdown(self, **_kwargs):
            return None

        def destroy(self):
            return None

    class _LaunchService:
        def shutdown(self):
            return None

    manager._supervisor = _Supervisor()
    manager._launch_service = _LaunchService()
    manager._flight_data = _FlightData()

    result = asyncio.run(manager.shutdown_runtime(select_nodes=[], include_dependencies=False))

    assert result["success"] is True
    assert [item["entity"] for item in result["leftover_processes"]] == ["tf"]
    assert orphan.wait(timeout=5) is not None
    names = [name for name, _fields in manager._flight_data.events]
    assert "processes_left_running" in names
