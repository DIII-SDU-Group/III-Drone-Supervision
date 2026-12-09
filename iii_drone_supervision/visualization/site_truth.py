"""True power-line structure of a field site, georeferenced, and its place in the stack's ``world`` frame.

A *site file* (``deployment/sites/<site>/powerline_truth.yaml`` in the
workspace, written by ``scripts/workspace/extract_powerline_truth.py`` from the
SIM world) holds the conductors and pylons in WGS84 latitude/longitude plus an
altitude whose vertical datum the file states, and places the world's own
meshes (pylons, ground; ``meshes/`` next to it) by a WGS84 position, a yaw and
a scale. This module is the shared,
ROS-free part: it reads site files and the stored overview files, converts
between Gazebo's local ENU frame and WGS84 the way Gazebo does (extraction),
and between WGS84 and the stack's ``world`` frame the way PX4 does
(visualization), and estimates the vertical datum offset from the aircraft
standing on the ground. ``ground_layers_node.py`` publishes the result as RViz
markers; the replay ("digital twin") tooling on the workstation reuses it.

Frames:

- Gazebo world (SIM): x east, y north, z up about the world's
  ``<spherical_coordinates>`` (heading 0), WGS84 ellipsoid (gz-math).
- ``world`` (the stack): PX4's local frame about its EKF origin
  (``vehicle_local_position`` ref_lat/ref_lon/ref_alt) with x north, y west
  and z up = altitude - ref_alt. PX4 maps WGS84 to it with an azimuthal
  equidistant projection on a sphere of radius 6371000 m (lib/geo
  MapProjection). ``gnss_to_world``/``world_to_gnss`` are the same functions as
  the overview provider's (``overview_gnss_persistence.cpp``), so a stored
  overview and the truth land in the same place under any origin.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import statistics
import struct
from typing import Any, Iterable, Mapping, Sequence

import yaml


SITE_FORMAT = "iii_powerline_truth"
SITE_FORMAT_VERSION = 2

# PX4 lib/geo CONSTANTS_RADIUS_OF_EARTH (and overview_gnss::kPx4EarthRadiusM).
PX4_EARTH_RADIUS_M = 6371000.0

# WGS84 (gz-math SphericalCoordinates uses the same ellipsoid).
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


class SiteError(ValueError):
    """A site or overview file that cannot be used."""


# ----------------------------------------------------------- Gazebo <-> WGS84


def _geodetic_to_ecef(lat_deg: float, lon_deg: float, h: float) -> tuple[float, float, float]:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
    return ((n + h) * math.cos(lat) * math.cos(lon),
            (n + h) * math.cos(lat) * math.sin(lon),
            (n * (1.0 - WGS84_E2) + h) * math.sin(lat))


def _ecef_to_geodetic(x: float, y: float, z: float) -> tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    h = 0.0
    for _ in range(10):  # converges to well below 1e-12 rad in a few steps
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - WGS84_E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def enu_to_geodetic(east: float, north: float, up: float,
                    lat0_deg: float, lon0_deg: float, h0: float) -> tuple[float, float, float]:
    """Gazebo local ENU (heading 0) -> WGS84 latitude, longitude, height (Gazebo's elevation datum)."""
    lat0, lon0 = math.radians(lat0_deg), math.radians(lon0_deg)
    x0, y0, z0 = _geodetic_to_ecef(lat0_deg, lon0_deg, h0)
    sl, cl, so, co = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    dx = -so * east - sl * co * north + cl * co * up
    dy = co * east - sl * so * north + cl * so * up
    dz = cl * north + sl * up
    return _ecef_to_geodetic(x0 + dx, y0 + dy, z0 + dz)


def geodetic_to_enu(lat_deg: float, lon_deg: float, h: float,
                    lat0_deg: float, lon0_deg: float, h0: float) -> tuple[float, float, float]:
    """The inverse of ``enu_to_geodetic``."""
    lat0, lon0 = math.radians(lat0_deg), math.radians(lon0_deg)
    x, y, z = _geodetic_to_ecef(lat_deg, lon_deg, h)
    x0, y0, z0 = _geodetic_to_ecef(lat0_deg, lon0_deg, h0)
    dx, dy, dz = x - x0, y - y0, z - z0
    sl, cl, so, co = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    return (-so * dx + co * dy,
            -sl * co * dx - sl * so * dy + cl * dz,
            cl * co * dx + cl * so * dy + sl * dz)


# ---------------------------------------------------------- WGS84 <-> world


def _float32(value: float) -> float:
    return struct.unpack("f", struct.pack("f", float(value)))[0]


@dataclass(frozen=True)
class Origin:
    """PX4's EKF origin; its identity is the whole tuple. ``ref_alt_m`` is a float32 as in PX4."""

    ref_timestamp_us: int
    ref_lat_deg: float
    ref_lon_deg: float
    ref_alt_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "ref_alt_m", _float32(self.ref_alt_m))

    def describe(self) -> str:
        return (f"{self.ref_lat_deg:.7f}, {self.ref_lon_deg:.7f}, {self.ref_alt_m:.2f} m "
                f"(ref_timestamp {self.ref_timestamp_us})")


def origin_from_local_position(msg: Any) -> Origin | None:
    """The origin of a px4_msgs VehicleLocalPosition, or None (overview_gnss::originFromLocalPosition)."""
    if not msg.xy_global or not msg.z_global or msg.ref_timestamp == 0:
        return None
    lat, lon, alt = float(msg.ref_lat), float(msg.ref_lon), float(msg.ref_alt)
    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)) or abs(lat) > 90 or abs(lon) > 180:
        return None
    return Origin(int(msg.ref_timestamp), lat, lon, alt)


def gnss_to_world(lat_deg: float, lon_deg: float, alt_m: float, origin: Origin) -> tuple[float, float, float]:
    """WGS84 -> world (x north, y west, z up) about the origin: PX4 MapProjection::project."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    ref_lat, ref_lon = math.radians(origin.ref_lat_deg), math.radians(origin.ref_lon_deg)
    ref_sin, ref_cos = math.sin(ref_lat), math.cos(ref_lat)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    cos_d_lon = math.cos(lon - ref_lon)
    arg = min(1.0, max(-1.0, ref_sin * sin_lat + ref_cos * cos_lat * cos_d_lon))
    c = math.acos(arg)
    k = c / math.sin(c) if abs(c) > 0.0 else 1.0
    north = k * (ref_cos * sin_lat - ref_sin * cos_lat * cos_d_lon) * PX4_EARTH_RADIUS_M
    east = k * cos_lat * math.sin(lon - ref_lon) * PX4_EARTH_RADIUS_M
    return north, -east, alt_m - origin.ref_alt_m


def world_to_gnss(x: float, y: float, z: float, origin: Origin) -> tuple[float, float, float]:
    """World -> WGS84 about the origin: PX4 MapProjection::reproject."""
    x_rad, y_rad = x / PX4_EARTH_RADIUS_M, -y / PX4_EARTH_RADIUS_M
    c = math.hypot(x_rad, y_rad)
    ref_lat, ref_lon = math.radians(origin.ref_lat_deg), math.radians(origin.ref_lon_deg)
    ref_sin, ref_cos = math.sin(ref_lat), math.cos(ref_lat)
    if abs(c) > 0.0:
        sin_c, cos_c = math.sin(c), math.cos(c)
        lat = math.asin(cos_c * ref_sin + (x_rad * sin_c * ref_cos) / c)
        lon = ref_lon + math.atan2(y_rad * sin_c, c * ref_cos * cos_c - x_rad * ref_sin * sin_c)
        lat_deg, lon_deg = math.degrees(lat), math.degrees(lon)
    else:
        lat_deg, lon_deg = origin.ref_lat_deg, origin.ref_lon_deg
    return lat_deg, lon_deg, z + origin.ref_alt_m


# ---------------------------------------------------------------- site file


@dataclass(frozen=True)
class GeoPoint:
    lat: float
    lon: float
    alt: float


@dataclass(frozen=True)
class MeshPlacement:
    """A world mesh where the world puts it: its frame's origin, turn about up and uniform scale."""

    file: str                 # relative to the site file
    position: GeoPoint        # the mesh frame's origin
    yaw_deg: float            # counterclockwise from east (local ENU at ``position``)
    scale: float
    rgba: tuple[float, float, float, float] | None = None  # None: the mesh's own (embedded) materials


@dataclass(frozen=True)
class Conductor:
    id: str
    radius_m: float
    points: tuple[GeoPoint, ...]


@dataclass(frozen=True)
class Pylon:
    id: str
    footprint: tuple[GeoPoint, ...]   # corners at the base altitude, in order
    base_alt: float
    top_alt: float
    mesh: MeshPlacement


@dataclass(frozen=True)
class FieldAlignment:
    """Where the real site lies relative to the SIM world's georeference (a horizontal shift)."""

    north_m: float
    east_m: float
    applies_to: tuple[str, ...]
    source: str


@dataclass(frozen=True)
class Site:
    name: str
    vertical_datum: str
    ground_alt: float
    conductors: tuple[Conductor, ...]
    pylons: tuple[Pylon, ...]
    source: Mapping[str, Any] = field(default_factory=dict)
    path: Path | None = None
    field_alignment: FieldAlignment | None = None
    ground_mesh: MeshPlacement | None = None

    def mesh_path(self, mesh: MeshPlacement) -> Path:
        """The mesh file, absolute: relative paths are relative to the site file."""
        path = Path(mesh.file)
        if not path.is_absolute() and self.path is not None:
            path = Path(self.path).parent / path
        return path.resolve()

    def mesh_paths(self) -> list[Path]:
        meshes = [p.mesh for p in self.pylons] + ([self.ground_mesh] if self.ground_mesh else [])
        return sorted({self.mesh_path(m) for m in meshes})

    def alignment_for(self, profile: str | None) -> FieldAlignment | None:
        """The field alignment when it applies to the runtime profile (real flights), else None."""
        alignment = self.field_alignment
        return alignment if alignment is not None and profile in alignment.applies_to else None


def _geo(raw: Any, where: str) -> GeoPoint:
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        raise SiteError(f"{where}: expected [latitude_deg, longitude_deg, altitude_m], got {raw!r}")
    lat, lon, alt = (float(v) for v in raw)
    if abs(lat) > 90 or abs(lon) > 180:
        raise SiteError(f"{where}: latitude/longitude out of range: {raw!r}")
    return GeoPoint(lat, lon, alt)


def _mesh(raw: Any, where: str) -> MeshPlacement:
    if not isinstance(raw, Mapping) or not raw.get("file"):
        raise SiteError(f"{where}: mesh needs file, position, yaw_deg and scale")
    rgba = raw.get("rgba")
    if rgba is not None:
        rgba = tuple(float(v) for v in rgba)
        if len(rgba) != 4:
            raise SiteError(f"{where}: mesh rgba needs 4 values")
    scale = float(raw.get("scale", 1.0))
    if not scale > 0:
        raise SiteError(f"{where}: mesh scale must be positive")
    return MeshPlacement(str(raw["file"]), _geo(raw.get("position"), f"{where}: mesh position"),
                         float(raw.get("yaw_deg", 0.0)), scale, rgba)


def parse_site(raw: Mapping[str, Any], path: Path | None = None) -> Site:
    if not isinstance(raw, Mapping) or raw.get("format") != SITE_FORMAT:
        raise SiteError(f"{path or 'site'}: not a {SITE_FORMAT} file")
    if raw.get("format_version") != SITE_FORMAT_VERSION:
        raise SiteError(f"{path}: format_version {raw.get('format_version')!r}, expected {SITE_FORMAT_VERSION}")
    if raw.get("horizontal_datum") != "WGS84":
        raise SiteError(f"{path}: horizontal_datum must be WGS84")
    datum = raw.get("vertical_datum")
    if not isinstance(datum, Mapping) or not datum.get("name"):
        raise SiteError(f"{path}: vertical_datum.name is required (what altitude_m is measured from)")
    conductors = tuple(
        Conductor(str(c["id"]), float(c.get("radius_m", 0.0)),
                  tuple(_geo(p, f"{path}: conductor {c['id']}") for p in c["points"]))
        for c in raw.get("conductors") or ()
    )
    pylons = tuple(
        Pylon(str(p["id"]), tuple(_geo(q, f"{path}: pylon {p['id']}") for q in p["footprint"]),
              float(p["base_altitude_m"]), float(p["top_altitude_m"]),
              _mesh(p.get("mesh"), f"{path}: pylon {p['id']}"))
        for p in raw.get("pylons") or ()
    )
    if not conductors:
        raise SiteError(f"{path}: no conductors")
    alignment = None
    if raw.get("field_alignment"):
        a = raw["field_alignment"]
        alignment = FieldAlignment(float(a["north_m"]), float(a["east_m"]),
                                   tuple(str(p) for p in a.get("applies_to") or ()), str(a.get("source", "")))
    ground_mesh = _mesh(raw["ground"]["mesh"], f"{path}: ground") if raw["ground"].get("mesh") else None
    return Site(str(raw.get("site", "")), str(datum["name"]), float(raw["ground"]["altitude_m"]),
                conductors, pylons, dict(raw.get("source") or {}), path, alignment, ground_mesh)


def load_site(path: Path | str) -> Site:
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise SiteError(f"{path}: {exc}") from exc
    return parse_site(raw, path)


def site_in_world(site: Site, origin: Origin, datum_offset_m: float = 0.0,
                  alignment: FieldAlignment | None = None) -> dict[str, Any]:
    """The site in the world frame: conductor polylines, pylon boxes and the meshes' poses.

    ``datum_offset_m`` is added to the site's altitudes to give PX4's (AMSL)
    altitude: world z = site altitude + offset - ref_alt. ``alignment`` shifts
    the site horizontally (north_m, east_m) to where it lies in the field.
    A mesh pose is {path, position, yaw (about world z), scale, rgba}.
    """
    dx, dy = (alignment.north_m, -alignment.east_m) if alignment is not None else (0.0, 0.0)

    def point(p: GeoPoint, alt: float | None = None) -> tuple[float, float, float]:
        x, y, z = gnss_to_world(p.lat, p.lon, (p.alt if alt is None else alt) + datum_offset_m, origin)
        return x + dx, y + dy, z

    def pose(mesh: MeshPlacement) -> dict[str, Any]:
        # The yaw in world: the mesh's x axis, 10 m of it, through the same projection.
        yaw = math.radians(mesh.yaw_deg)
        p = mesh.position
        ahead = GeoPoint(*enu_to_geodetic(10.0 * math.cos(yaw), 10.0 * math.sin(yaw), 0.0, p.lat, p.lon, p.alt))
        start, end = point(p), point(ahead)
        return {"path": site.mesh_path(mesh), "position": start,
                "yaw": math.atan2(end[1] - start[1], end[0] - start[0]), "scale": mesh.scale, "rgba": mesh.rgba}

    return {
        "conductors": {c.id: [point(p) for p in c.points] for c in site.conductors},
        "conductor_radius": {c.id: c.radius_m for c in site.conductors},
        "pylons": {
            p.id: {"base": [point(q, p.base_alt) for q in p.footprint],
                   "top": [point(q, p.top_alt) for q in p.footprint],
                   "mesh": pose(p.mesh)}
            for p in site.pylons
        },
        "ground_z": site.ground_alt + datum_offset_m - origin.ref_alt_m,
        "ground_mesh": pose(site.ground_mesh) if site.ground_mesh is not None else None,
    }


def segment_cylinders(points: Sequence[Sequence[float]], radius: float) -> list[dict[str, Any]]:
    """A conductor as the SIM world's collisions model it: one cylinder per pair of consecutive points.

    Each is {centre, length, axis (unit, start to end)}; it is extended by the
    radius at both ends so that the joints leave no gap (Gazebo-simulation-assets
    scripts/generate_conductor_collisions.py).
    """
    cylinders = []
    for start, end in zip(points, points[1:]):
        delta = [end[i] - start[i] for i in range(3)]
        length = math.sqrt(sum(v * v for v in delta))
        if length == 0.0:
            continue
        cylinders.append({"centre": tuple((start[i] + end[i]) / 2.0 for i in range(3)),
                          "length": length + 2.0 * radius, "axis": tuple(v / length for v in delta)})
    return cylinders


def quaternion_z_to(axis: Sequence[float]) -> tuple[float, float, float, float]:
    """(x, y, z, w): the shortest rotation of +z onto a unit ``axis`` (a cylinder marker's orientation)."""
    ax, ay, az = axis
    w = 1.0 + az
    if w < 1e-12:  # pointing down: half a turn about x
        return 1.0, 0.0, 0.0, 0.0
    x, y = -ay, ax  # (0, 0, 1) x axis
    norm = math.sqrt(x * x + y * y + w * w)
    return x / norm, y / norm, 0.0, w / norm


def quaternion_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


# --------------------------------------------------------- datum estimation


@dataclass
class DatumEstimator:
    """The vertical datum offset from the aircraft standing on the site's ground.

    Before takeoff the aircraft's PX4 altitude (ref_alt - z_NED) is the
    ground's altitude in PX4's datum plus the height of the aircraft's
    reference point above the ground (``clearance_m``). The offset is
    median(aircraft altitude - clearance) - the site's ground altitude, over
    ``required`` landed samples (at most ``maximum``, then it is fixed).
    Samples while flying are ignored.
    """

    ground_alt: float
    clearance_m: float = 0.1
    required: int = 20
    maximum: int = 60
    samples: list[float] = field(default_factory=list)

    def add(self, *, landed: bool, aircraft_alt_amsl: float, clearance_m: float | None = None) -> float | None:
        """Add a sample; the estimate is fixed once ``maximum`` samples are in."""
        if landed and math.isfinite(aircraft_alt_amsl) and len(self.samples) < self.maximum:
            clearance = self.clearance_m if clearance_m is None or not math.isfinite(clearance_m) else clearance_m
            self.samples.append(aircraft_alt_amsl - clearance - self.ground_alt)
        return self.offset()

    def offset(self) -> float | None:
        if len(self.samples) < self.required:
            return None
        return statistics.median(self.samples)


# -------------------------------------------------------- stored overviews


@dataclass(frozen=True)
class OverviewLine:
    id: int
    position: GeoPoint


@dataclass(frozen=True)
class PowerlineOverview:
    lines: tuple[OverviewLine, ...]
    normal_neu: tuple[float, float, float]
    captured_at: str
    path: Path


@dataclass(frozen=True)
class PylonOverview:
    pylons: tuple[OverviewLine, ...]
    path: Path


def _gnss(raw: Mapping[str, Any]) -> GeoPoint:
    return GeoPoint(float(raw["latitude_deg"]), float(raw["longitude_deg"]), float(raw["altitude_m"]))


def load_powerline_overview(path: Path | str) -> PowerlineOverview:
    """A stored powerline overview (format_version 3, gnss_wgs84_amsl)."""
    path = Path(path)
    raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if raw.get("format") != "iii_drone_powerline_overview" or raw.get("format_version") != 3:
        raise SiteError(f"{path}: not a format 3 powerline overview")
    normal = raw.get("projection_plane", {}).get("normal", {})
    return PowerlineOverview(
        tuple(OverviewLine(int(line["id"]), _gnss(line["position"])) for line in raw.get("lines") or ()),
        (float(normal.get("north", 0.0)), float(normal.get("east", 0.0)), float(normal.get("up", 0.0))),
        str(raw.get("captured_at_utc", "")), path,
    )


def load_pylon_overview(path: Path | str) -> PylonOverview:
    path = Path(path)
    raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if raw.get("format") != "iii_drone_pylon_overview" or raw.get("format_version") != 3:
        raise SiteError(f"{path}: not a format 3 pylon overview")
    return PylonOverview(
        tuple(OverviewLine(int(p["id"]), _gnss(p["position"])) for p in raw.get("pylons") or ()), path,
    )


def find_overview_files(candidates: Iterable[Path]) -> dict[str, Path]:
    """The first ``powerline_overview.yaml`` and ``pylon_overview.yaml`` among the directories."""
    found: dict[str, Path] = {}
    for directory in candidates:
        for kind in ("powerline", "pylon"):
            path = Path(directory) / f"{kind}_overview.yaml"
            if kind not in found and path.is_file():
                found[kind] = path
    return found


def pylon_alignment(site: Site, captures: Sequence[GeoPoint]) -> tuple[float, float, float]:
    """(north_m, east_m, spread_m): the shift that moves the site's pylon centres onto captured pylon positions.

    The captures (a stored pylon overview: the aircraft over each pylon) are
    paired with the pylons by the assignment whose shifts agree best; the
    shift is their mean and ``spread_m`` the largest distance of one from it.
    """
    import itertools

    if not site.pylons or len(captures) < 1:
        raise SiteError("pylon alignment needs the site's pylons and at least one capture")
    ref = site.pylons[0].footprint[0]
    origin = Origin(1, ref.lat, ref.lon, 0.0)

    def centre(pylon: Pylon) -> tuple[float, float]:
        points = [gnss_to_world(q.lat, q.lon, 0.0, origin) for q in pylon.footprint]
        return (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))

    centres = [centre(p) for p in site.pylons]
    taken = [gnss_to_world(c.lat, c.lon, 0.0, origin)[:2] for c in captures]
    best = None
    for chosen in itertools.permutations(range(len(centres)), len(taken)):
        shifts = [(t[0] - centres[j][0], t[1] - centres[j][1]) for t, j in zip(taken, chosen)]
        mean = (sum(s[0] for s in shifts) / len(shifts), sum(s[1] for s in shifts) / len(shifts))
        spread = max(math.dist(s, mean) for s in shifts)
        if best is None or spread < best[2]:
            best = (mean[0], -mean[1], spread)
    return best


def polyline_distance(point: Sequence[float], polyline: Sequence[Sequence[float]]) -> float:
    """The shortest distance from a point to a polyline (same frame, metres)."""
    best = math.inf
    for a, b in zip(polyline, polyline[1:]):
        ab = [b[i] - a[i] for i in range(3)]
        ap = [point[i] - a[i] for i in range(3)]
        length2 = sum(v * v for v in ab)
        t = 0.0 if length2 == 0 else max(0.0, min(1.0, sum(ab[i] * ap[i] for i in range(3)) / length2))
        best = min(best, math.dist(point, [a[i] + t * ab[i] for i in range(3)]))
    return best
