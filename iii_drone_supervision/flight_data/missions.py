"""The missions a flight ran, as executed (docs/flight-data.md "Missions").

The mission executor runs catalog entries of the installed, content-addressed
catalog (``share/iii_drone_mission/mission_catalog``: ``catalog.json`` and
``assets/sha256/<digest>``). Its ``/mission/status`` names the active entry
(``active_catalog_id``, ``active_entry_hash``, ``catalog_hash``, the
specification's and behaviour trees' asset ids). At each mission start the
daemon copies that entry once per flight into
``missions/<catalog id>/`` (``<catalog id>@<hash>`` for other content of the
same id later in the flight):

- ``mission.yaml``: catalog id, entry hash, catalog hash, the catalog entry
  (classification, profiles, specification, compatibility hashes) and per
  asset its id, kind, logical name and file;
- each asset at its logical name (``mission_specification/...yaml``,
  ``behavior_trees/...xml``), checked against its content address.

``copy_mission(flight_path, mission, catalog_dirs) -> (folder, files)``; raises
``MissionContentError`` when the content cannot be found or does not match.
``catalog_directories()``: the installed catalog and its variants.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
from typing import Any, Iterable, Sequence

import yaml

from . import layout

MISSIONS_DIRECTORY = "missions"
MISSION_FILE = "mission.yaml"


class MissionContentError(RuntimeError):
    pass


@dataclass(frozen=True)
class MissionRun:
    """What ``/mission/status`` names for the active mission."""

    catalog_id: str
    entry_hash: str = ""
    catalog_hash: str = ""
    specification_asset_id: str = ""
    behavior_tree_asset_ids: tuple[str, ...] = field(default_factory=tuple)


def catalog_directories() -> list[Path]:
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory("iii_drone_mission"))
    except Exception:  # silent: not installed in this environment; the fallback stands in
        return []
    found = [share / "mission_catalog"]
    variants = share / "mission_catalog_variants"
    if variants.is_dir():
        found += sorted(path for path in variants.iterdir() if path.is_dir())
    return [path for path in found if (path / "catalog.json").is_file()]


def _sha256(data: bytes) -> str:
    return "sha256:" + hashlib.sha256(data).hexdigest()


def _load_catalog(directory: Path) -> dict | None:
    try:
        value = json.loads((directory / "catalog.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):  # silent: absent or unreadable; the fallback stands in
        return None
    return value if isinstance(value, dict) else None


def _find_entry(mission: MissionRun, catalogs: Sequence[tuple[Path, dict]]) -> tuple[Path, dict, dict] | None:
    """The catalog (directory, document) and the entry the run names, best match first."""
    for want_catalog in (True, False):
        for directory, catalog in catalogs:
            if want_catalog and mission.catalog_hash and catalog.get("catalog_hash") != mission.catalog_hash:
                continue
            for entry in catalog.get("entries") or []:
                if entry.get("id") != mission.catalog_id:
                    continue
                if mission.entry_hash and entry.get("entry_hash") != mission.entry_hash:
                    continue
                return directory, catalog, entry
    return None


def _asset_bytes(asset_id: str, catalogs: Sequence[tuple[Path, dict]]) -> bytes:
    digest = asset_id.removeprefix("sha256:")
    for directory, _ in catalogs:
        path = directory / "assets" / "sha256" / digest
        try:
            data = path.read_bytes()
        except OSError:
            continue
        if _sha256(data) == asset_id:
            return data
    raise MissionContentError(f"asset {asset_id} is in no installed catalog")


def folder_for(flight_path: Path, mission: MissionRun) -> Path:
    base = Path(flight_path) / MISSIONS_DIRECTORY / mission.catalog_id
    existing = base / MISSION_FILE
    if not existing.is_file():
        return base
    try:
        noted = (yaml.safe_load(existing.read_text(encoding="utf-8")) or {}).get("entry_hash")
    except (OSError, yaml.YAMLError):
        noted = None
    if noted in (None, mission.entry_hash):
        return base
    suffix = mission.entry_hash.removeprefix("sha256:")[:12]
    return Path(flight_path) / MISSIONS_DIRECTORY / f"{mission.catalog_id}@{suffix}"


def _safe_relative(name: str, fallback: str) -> PurePosixPath:
    path = PurePosixPath(name or fallback)
    if path.is_absolute() or ".." in path.parts or not path.parts:
        return PurePosixPath(fallback)
    return path


def copy_mission(
    flight_path: Path,
    mission: MissionRun,
    catalog_dirs: Iterable[Path] | None = None,
    *,
    copied_at: str | None = None,
) -> tuple[Path, list[str]]:
    """Copy the run's catalog entry into the flight (once); returns (folder, files)."""
    folder = folder_for(flight_path, mission)
    if (folder / MISSION_FILE).is_file():
        return folder, []
    dirs = list(catalog_dirs) if catalog_dirs is not None else catalog_directories()
    catalogs = [(directory, catalog) for directory in dirs if (catalog := _load_catalog(directory)) is not None]
    if not catalogs:
        raise MissionContentError("no installed mission catalog")
    found = _find_entry(mission, catalogs)
    assets: list[dict[str, Any]] = []
    if found is not None:
        directory, catalog, entry = found
        catalog_assets = {asset.get("asset_id"): asset for asset in catalog.get("assets") or []}
        for asset in entry.get("assets") or []:
            merged = {**catalog_assets.get(asset.get("asset_id"), {}), **asset}
            assets.append(merged)
        catalog_hash = catalog.get("catalog_hash")
    else:
        if not mission.specification_asset_id:
            raise MissionContentError(
                f"mission {mission.catalog_id} ({mission.entry_hash or 'no hash'}) is in no installed catalog"
            )
        # Not in the installed catalog any more: the status still names the
        # content addresses, which identify it.
        directory, entry, catalog_hash = None, {"id": mission.catalog_id, "entry_hash": mission.entry_hash}, mission.catalog_hash
        assets = [{"asset_id": mission.specification_asset_id, "kind": "mission_specification"}]
        assets += [{"asset_id": asset_id, "kind": "behavior_tree"} for asset_id in mission.behavior_tree_asset_ids]
    staging = folder.with_name(f".{folder.name}.partial")
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)
    files = []
    described = []
    for asset in assets:
        asset_id = str(asset.get("asset_id") or "")
        digest = asset_id.removeprefix("sha256:")
        relative = _safe_relative(str(asset.get("logical_name") or ""), f"assets/{digest}")
        data = _asset_bytes(asset_id, catalogs)
        target = staging / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        files.append(str(relative))
        described.append({
            "asset_id": asset_id,
            "kind": asset.get("kind"),
            "logical_name": asset.get("logical_name"),
            "file": str(relative),
            **({"tree_ids": asset["tree_ids"]} if asset.get("tree_ids") else {}),
        })
    document = {
        "catalog_id": mission.catalog_id,
        "entry_hash": entry.get("entry_hash") or mission.entry_hash,
        "catalog_hash": catalog_hash,
        "status_catalog_hash": mission.catalog_hash or None,
        "catalog_directory": str(directory) if directory is not None else None,
        "copied_at": copied_at,
        "entry": {key: value for key, value in entry.items() if key != "assets"},
        "assets": described,
    }
    layout.write_atomically(
        staging / MISSION_FILE,
        yaml.safe_dump(document, sort_keys=False, default_flow_style=False, width=1000),
    )
    for path in staging.rglob("*"):
        if path.is_file() and path.name != MISSION_FILE:
            with path.open("rb") as stream:
                os.fsync(stream.fileno())
    if folder.exists():
        shutil.rmtree(folder)  # a copy without mission.yaml: incomplete
    os.replace(staging, folder)
    layout.fsync_directory(folder.parent)
    return folder, files
