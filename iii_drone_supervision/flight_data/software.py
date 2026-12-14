"""The software a flight ran (docs/flight-data.md "Software").

``software_version(workspace) -> dict``, written into every flight's
``flight.yaml`` as ``software`` (and its one-line ``summary`` as ``source``):

- on the runtime host, the deployment stamp ``iii deploy dev`` writes
  (``<workspace>/.iii-deployment/stamp.json``: the deploying tree's commit,
  ``git describe``, dirty paths with a hash of their content, every
  submodule's commit, the lock file's hash and deviations, the time and the
  deploying host, and per synchronized path the deployment it came from), and
  the build stamp of the cross-built install
  (``<workspace>/install/iii-build-stamp.json``);
- without a stamp, a workspace with git (SIM, the devcontainer): its git state
  (``iii_drone_contracts.software_version.workspace_version``);
- otherwise ``source: none``, ``summary: unknown (no deploy stamp)``.

``packages`` lists the version of every installed package
(``<install>/share/<package>/package.xml`` or ``<install>/<package>/share/...``).

``workspace_root()`` finds the workspace: ``WORKSPACE_DIR``, the checkout this
module lives in, or the flight data root's parent (``/home/iii/ws``).
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
from typing import Any, Callable

from . import layout

STAMP_RELATIVE = Path(".iii-deployment") / "stamp.json"
BUILD_STAMP_NAME = "iii-build-stamp.json"
NO_STAMP = "unknown (no deploy stamp)"
_VERSION = re.compile(r"<version>\s*([^<\s]+)\s*</version>")


def workspace_root() -> Path | None:
    configured = os.environ.get("WORKSPACE_DIR")
    if configured:
        return Path(configured)
    root = layout._workspace_root()
    if root is not None:
        return root
    parent = layout.flight_data_root().parent
    if (parent / "install").is_dir() or (parent / "src").is_dir():
        return parent
    return None


def _read_json(path: Path) -> dict | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):  # silent: absent or unreadable; the fallback stands in
        return None
    return value if isinstance(value, dict) else None


def installed_packages(install: Path) -> dict[str, str]:
    """``{package: version}`` of an install tree (merged or isolated layout)."""
    found: dict[str, str] = {}
    candidates = list(install.glob("share/*/package.xml")) + list(install.glob("*/share/*/package.xml"))
    for path in candidates:
        try:
            match = _VERSION.search(path.read_text(encoding="utf-8", errors="replace"))
        except OSError:
            continue
        if match:
            found.setdefault(path.parent.name, match.group(1))
    return dict(sorted(found.items()))


def _summary(version: dict | None) -> str:
    try:
        from iii_drone_contracts.software_version import summary
    except ImportError:  # pragma: no cover - contracts are installed beside us
        return str((version or {}).get("describe") or "unknown")  # silent: not installed in this environment; the fallback stands in
    return summary(version)


def _compact(record: dict[str, Any]) -> dict[str, Any]:
    """At most RECORDED_DIRTY_PATHS dirty paths per version (and their count)."""
    try:
        from iii_drone_contracts.software_version import compact_version
    except ImportError:  # pragma: no cover  # silent: contracts are installed beside us; uncompacted then
        return record
    if isinstance(record.get("version"), dict):
        record["version"] = compact_version(record["version"])
    deployment = record.get("deployment")
    if isinstance(deployment, dict) and isinstance(deployment.get("version"), dict):
        record["deployment"] = {**deployment, "version": compact_version(deployment["version"])}
    components = record.get("components")
    if isinstance(components, dict):
        record["components"] = {
            path: (compact_version(component) if isinstance(component, dict) and "dirty_paths" in component
                   else component)
            for path, component in components.items()
        }
    build = record.get("build")
    if isinstance(build, dict) and isinstance(build.get("version"), dict):
        record["build"] = {**build, "version": compact_version(build["version"])}
    return record


def software_version(
    workspace: Path | None = None,
    *,
    git_version: Callable[[Path], dict] | None = None,
) -> dict[str, Any]:
    root = workspace if workspace is not None else workspace_root()
    if root is None:
        return {"source": "none", "summary": NO_STAMP, "error": "workspace not found"}
    root = Path(root)
    build = _read_json(root / "install" / BUILD_STAMP_NAME)
    record: dict[str, Any]
    stamp = _read_json(root / STAMP_RELATIVE)
    if stamp is not None:
        deployment = stamp.get("deployment") or {}
        version = deployment.get("version") or {}
        record = {
            "source": "deploy_stamp",
            "summary": _summary(version),
            "deployed_at": deployment.get("deployed_at"),
            "deployed_from": deployment.get("deployed_from"),
            "deployment": deployment,
            "components": stamp.get("components") or {},
        }
    elif (root / ".git").exists():
        if git_version is None:
            try:
                from iii_drone_contracts.software_version import workspace_version as git_version
            except ImportError as exc:  # pragma: no cover
                return {"source": "none", "summary": NO_STAMP, "error": f"no git reader: {exc}"}
        version = git_version(root)
        if version.get("available", True) and version.get("commit"):
            record = {"source": "git", "summary": _summary(version), "version": version}
        else:
            record = {"source": "none", "summary": NO_STAMP, "error": version.get("error")}
    else:
        record = {"source": "none", "summary": NO_STAMP}
    if build is not None:
        record["build"] = {
            "summary": _summary(build.get("version") or {}),
            "built_at": build.get("built_at"),
            "built_on": build.get("built_on"),
            "version": build.get("version"),
        }
    packages = installed_packages(root / "install") if (root / "install").is_dir() else {}
    if packages:
        record["packages"] = packages
    return _compact(record)
