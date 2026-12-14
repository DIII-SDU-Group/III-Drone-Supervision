import sys
from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_SRC = PACKAGE_ROOT.parent

for candidate in [
    PACKAGE_ROOT,
    WORKSPACE_SRC / "III-Drone-Configuration",
]:
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))


# --- A ROS domain of the session's own ----------------------------------------
# The same block is in the test conftest of Configuration, Supervision, Runtime
# and Simulation; keep the copies identical.
#
# pytest inherits the shell's ROS domain, 0 in the devcontainer: the domain of
# a developer SIM, and of every other test run in the container. Supervision's
# flight record integration test published its fake mission
# ("integration-hover") there, into the running SIM's flight record
# (2026-12-09). Before any test initializes rclpy or starts a ROS subprocess,
# the session takes a coordinated free domain, never the inherited one or a
# live stack's, with discovery limited to this host; subprocesses inherit it.
# A process that test/ros_domain_isolated_runner.py already isolated keeps its
# domain. Tests that pick their own domain still do.

import contextlib as _ros_contextlib
import os as _ros_os

_LIVE_STACK_DOMAINS = {42, 74}  # III_HIL_ROS_DOMAIN_ID and III_DATASET_ROS_DOMAIN_ID defaults
_ROS_DOMAIN_HOLD = _ros_contextlib.ExitStack()


def _reserved_ros_domains() -> set[int]:
    reserved = set(_LIVE_STACK_DOMAINS)
    for name in ("ROS_DOMAIN_ID", "III_HIL_ROS_DOMAIN_ID", "III_DATASET_ROS_DOMAIN_ID"):
        value = _ros_os.environ.get(name, "").strip()
        if value.isdigit():
            reserved.add(int(value))
    return reserved


def _take_private_ros_domain() -> None:
    # A pytest-xdist worker inherits the controller's environment, domain
    # included, so it always takes one of its own: parallel workers never
    # share a graph. Otherwise an already isolated process keeps its domain.
    if _ros_os.environ.get("III_ROS_TEST_DOMAIN_ISOLATED") == "1" and not _ros_os.environ.get("PYTEST_XDIST_WORKER"):
        return
    try:
        import domain_coordinator
    except ImportError:  # no ROS: nothing here can join a graph
        return
    candidates = iter([domain for domain in range(1, 101) if domain not in _reserved_ros_domains()] * 2)
    domain = _ROS_DOMAIN_HOLD.enter_context(domain_coordinator.domain_id(lambda: next(candidates)))
    _ros_os.environ["ROS_DOMAIN_ID"] = str(domain)
    _ros_os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    _ros_os.environ["III_ROS_TEST_DOMAIN_ISOLATED"] = "1"


_take_private_ros_domain()


# --- Live configuration roots: isolated and guarded ------------------------
# The same block is in the test conftest of every III package whose tests can
# reach the developer configuration (Configuration, Supervision, Runtime, GC,
# Core, CLI, the workspace's scripts/workspace); keep the copies identical.
#
# Resolving a profile's parameters seeds and reconciles the living sets under
# CONFIG_BASE_DIR and records an operation under III_OPERATIONS_ROOT
# (iii_drone_configuration.schema_utils.seed_runtime_configuration). In the
# devcontainer both point at the main workspace (/home/iii/ws/.config, .iii),
# so tests run from worktrees with other installs reconciled the one shared
# living set back and forth until the main install's startup needed a review
# (2026-12-09). The CLI's operation registry (III_OPERATION_STATE_DIR, else
# WORKSPACE_DIR/.iii/operations) shares that root. Every test gets empty roots
# of its own, and fails if it still writes into the live ones (a path built
# from the checkout or the home).

import os as _live_os
import sys as _live_sys
from pathlib import Path as _LivePath

import pytest as _live_pytest

_LIVE_ROOT_VARIABLES = (
    "CONFIG_BASE_DIR", "III_OPERATIONS_ROOT", "III_TUNING_STATE_ROOT", "III_CONFIGURATION_STATE_ROOT",
    "III_OPERATION_STATE_DIR",
)
_LIVE_WRITE_FLAGS = (
    _live_os.O_WRONLY | _live_os.O_RDWR | _live_os.O_CREAT | _live_os.O_TRUNC | _live_os.O_APPEND
)
# Audit event -> the indices of its arguments that are written.
_LIVE_PATH_EVENTS = {
    "os.mkdir": (0,), "os.remove": (0,), "os.rmdir": (0,), "os.rename": (0, 1), "os.symlink": (1,),
    "os.link": (1,), "os.truncate": (0,), "shutil.rmtree": (0,), "shutil.move": (0, 1),
}


def _live_configuration_roots() -> list[str]:
    """The roots a run on this host would write without isolation."""
    roots = set()
    for name in _LIVE_ROOT_VARIABLES:
        if _live_os.environ.get(name):
            roots.add(_live_os.environ[name])
    workspaces = []
    if _live_os.environ.get("WORKSPACE_DIR"):
        workspaces.append(_live_os.environ["WORKSPACE_DIR"])
    parents = _LivePath(__file__).resolve().parents
    worktrees = [parent for parent in parents if parent.name == ".worktrees"]
    if worktrees:
        workspaces.append(str(worktrees[0].parent))  # the main checkout of this worktree
    else:
        workspaces += [str(parent) for parent in parents if (parent / "setup" / "paths.bash").is_file()][:1]
    for workspace in workspaces:
        roots.update((_live_os.path.join(workspace, ".config"), _live_os.path.join(workspace, ".iii")))
    home = _live_os.path.expanduser("~")
    roots.update((_live_os.path.join(home, ".config", "iii_drone"), _live_os.path.join(home, ".local", "state", "iii")))
    return sorted({_live_os.path.realpath(_live_os.path.expanduser(root)) for root in roots})


_LIVE_ROOTS = _live_configuration_roots()
_LIVE_WRITES: list[str] = []


def _live_write_into(path, roots=None):
    """The live root ``path`` lies in, or None."""
    try:
        if isinstance(path, int):
            return None
        text = _live_os.fsdecode(_live_os.fspath(path))
    except TypeError:
        return None
    resolved = _live_os.path.realpath(_live_os.path.abspath(text))
    for root in _LIVE_ROOTS if roots is None else roots:
        if resolved == root or resolved.startswith(root + _live_os.sep):
            return root
    return None


def _live_audit(event, args):
    if event == "open":
        if len(args) < 3 or not isinstance(args[2], int) or not args[2] & _LIVE_WRITE_FLAGS:
            return
        paths = args[:1]
    elif event in _LIVE_PATH_EVENTS:
        paths = [args[index] for index in _LIVE_PATH_EVENTS[event] if index < len(args)]
    else:
        return
    for path in paths:
        if _live_write_into(path) is not None:
            _LIVE_WRITES.append(f"{event} {path}")


if not getattr(_live_sys, "_iii_live_root_guard", False):
    _live_sys._iii_live_root_guard = True
    _live_sys.addaudithook(_live_audit)


@_live_pytest.fixture(autouse=True)
def _private_configuration_roots(tmp_path_factory, monkeypatch):
    roots = tmp_path_factory.mktemp("iii-roots")
    monkeypatch.setenv("CONFIG_BASE_DIR", str(roots / "config"))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(roots / "operations"))
    monkeypatch.setenv("III_TUNING_STATE_ROOT", str(roots / "tuning"))
    monkeypatch.setenv("III_OPERATION_STATE_DIR", str(roots / "cli-operations"))
    # The system manager's process sweep matches its runtime directory: a test
    # never sweeps (or marks) the processes of a live runtime.
    monkeypatch.setenv("III_SYSTEM_RUNTIME_DIR", str(roots / "runtime"))
    for name in ("III_CONFIGURATION_STATE_ROOT", "III_SYSTEM_PARAMETER_FILE", "III_DRONE_SCHEMA_FILE"):
        monkeypatch.delenv(name, raising=False)
    del _LIVE_WRITES[:]
    yield roots
    written, _LIVE_WRITES[:] = list(_LIVE_WRITES), []
    if written:
        _live_pytest.fail(
            "the test wrote into the live configuration roots (use a temporary root): "
            + "; ".join(sorted(set(written))[:5]),
            pytrace=False,
        )


# --- Test markers ---------------------------------------------------------------
# scripts/workspace/run_iii_test_suite.sh --fast deselects `slow` (-m "not slow");
# --full runs everything (docs/testing.md).


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: takes minutes; the FAST suite skips it, the FULL suite runs it")
    config.addinivalue_line(
        "markers", "dry_configure: configures every managed node of every profile with real ROS (slow)"
    )
