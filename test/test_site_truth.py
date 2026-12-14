"""The site's true structure: geodesy, the world-frame projection, the world's meshes and conductor cylinders,
origin changes and the datum estimate."""

from __future__ import annotations

import math
from pathlib import Path
import random
import re
import struct
import xml.etree.ElementTree as ET

import pytest
import yaml

from iii_drone_supervision.visualization import profiles, site_truth
from iii_drone_supervision.visualization.ground_layers_node import GroundLayers

PACKAGE = Path(__file__).resolve().parents[1]


def _workspace_candidates() -> list[Path]:
    """This checkout and, for a git worktree, the main checkout (submodules and flight data live there)."""
    root = PACKAGE.parents[1]
    found = [root]
    for parent in root.parents:
        if (parent / ".git").is_dir() and (parent / "deps" / "submodule-lock.txt").is_file():
            found.append(parent)
            break
    return found


def _find(relative: str) -> Path | None:
    for root in _workspace_candidates():
        if (root / relative).exists():
            return root / relative
    return None


SITE = _find("deployment/sites/hca/powerline_truth.yaml")
ASSETS = "src/III-Drone-Simulation/Gazebo-simulation-assets"
CONDUCTORS = _find(f"{ASSETS}/world_models/hcaa_pylon_setup/conductors.yaml")
MODEL_SDF = _find(f"{ASSETS}/world_models/hcaa_pylon_setup/model.sdf")
WORLD_SDF = _find(f"{ASSETS}/worlds/hca_full_pylon_setup.sdf")
FIELD_BAG = _find("flight-data/real/2026-12-08/2026-12-08_14-36-17Z/rosbag")


def origin(lat: float, lon: float, alt: float = 0.0, stamp: int = 1) -> site_truth.Origin:
    return site_truth.Origin(stamp, lat, lon, alt)


# ------------------------------------------------- the projection (PX4 = overview provider)

# PX4 lib/geo MapProjection outputs, the same vectors as III-Drone-Mission's
# test/overview_gnss_persistence_test.cpp (MatchesPx4MapProjection*).
PX4_REPROJECT = [
    (55.367500000, 10.431200000, 0.000, 0.000, 55.367500000000, 10.431200000000),
    (55.367500000, 10.431200000, 123.250, -47.500, 55.368608411574, 10.430448316403),
    (55.367500000, 10.431200000, 1500.000, 2500.000, 55.380983434910, 10.470774673087),
    (55.367500000, 10.431200000, -4200.000, 3100.000, 55.329718683284, 10.480209092996),
    (47.397742000, 8.545594000, 812.500, -1937.750, 47.405046105731, 8.519845894351),
    (-33.900000000, 18.400000000, -2500.000, -1200.000, -33.922482356881, 18.386994522429),
]
PX4_PROJECT = [
    (55.367500000, 10.431200000, 55.376500000, 10.451200000, 1000.9358, 1263.5775),
    (55.367500000, 10.431200000, 55.350000000, 10.390000000, -1945.1407, -2604.7131),
    (47.397742000, 8.545594000, 47.410000000, 8.520000000, 1363.3441, -1925.9712),
]


def test_world_projection_matches_px4_and_the_overview_provider_to_the_millimetre():
    for lat0, lon0, x, y, lat, lon in PX4_REPROJECT:
        got = site_truth.world_to_gnss(x, -y, 0.0, origin(lat0, lon0))  # world y = -east
        assert got[0] == pytest.approx(lat, abs=1e-9) and got[1] == pytest.approx(lon, abs=1e-9)  # 0.1 mm
    for lat0, lon0, lat, lon, x, y in PX4_PROJECT:
        north, west, _ = site_truth.gnss_to_world(lat, lon, 0.0, origin(lat0, lon0))
        assert north == pytest.approx(x, abs=1e-3) and -west == pytest.approx(y, abs=1e-3)


def _twin_geo():
    """The workstation digital twin's geodesy (tools/digital_twin/iii_twin/geo.py), when checked out."""
    path = _find("tools/digital_twin/iii_twin/geo.py")
    if path is None:
        return None
    from importlib.util import module_from_spec, spec_from_file_location

    import sys

    spec = spec_from_file_location("iii_twin_geo", path)
    module = module_from_spec(spec)
    sys.modules[spec.name] = module  # its dataclasses look themselves up there
    spec.loader.exec_module(module)
    return module


def test_site_points_far_from_the_origin_land_where_px4_puts_them_not_at_their_true_distance():
    """PX4's local frame is sphere-metric (R = 6371 km): at 55.47 deg north true distances are 1.0012x (N) and
    1.0034x (E) PX4's local metres. Every site
    point (conductor samples, footprints, each mesh origin) goes through PX4's projection itself, so it lands
    where PX4 puts that WGS84 position at any distance, not where a rigid true-metre transform would (17 cm off
    at 50 m)."""
    site = site_truth.parse_site({
        "format": site_truth.SITE_FORMAT, "format_version": 2, "site": "t", "horizontal_datum": "WGS84",
        "vertical_datum": {"name": "t"}, "ground": {"altitude_m": 16.0},
        "conductors": [{"id": "c", "points": [list(site_truth.enu_to_geodetic(e, n, 9.0, 55.47, 10.33, 16.0))
                                               for e, n in ((0.0, 0.0), (50.0, 0.0), (0.0, 50.0), (-60.0, 80.0))]}],
        "pylons": [{"id": "p", "base_altitude_m": 16.0, "top_altitude_m": 26.0, "footprint": [[55.47, 10.33, 16.0]],
                    "mesh": {"file": "p.stl", "yaw_deg": 0.0,
                             "position": list(site_truth.enu_to_geodetic(-60.0, 80.0, 9.0, 55.47, 10.33, 16.0))}}],
    })
    o = origin(55.47, 10.33, 0.0)
    world = site_truth.site_in_world(site, o)
    points = world["conductors"]["c"]
    # 50 m true east and 50 m true north of the origin, in PX4's local metres.
    assert points[1][0] == pytest.approx(0.0, abs=0.01) and -points[1][1] == pytest.approx(50.0 / 1.0034, abs=0.01)
    assert points[2][0] == pytest.approx(50.0 / 1.0012, abs=0.01) and points[2][1] == pytest.approx(0.0, abs=0.01)
    assert 50.0 - (-points[1][1]) == pytest.approx(0.17, abs=0.01)  # what a rigid transform would get wrong
    # Exactly PX4's MapProjection::project of each WGS84 position (PX4's own vectors: the test above).
    for point, raw in zip(points, site.conductors[0].points):
        north, west, _ = site_truth.gnss_to_world(raw.lat, raw.lon, raw.alt, o)
        assert point[:2] == pytest.approx((north, west), abs=1e-9)
        lat, lon, _ = site_truth.world_to_gnss(point[0], point[1], point[2], o)
        assert (lat, lon) == pytest.approx((raw.lat, raw.lon), abs=1e-11)  # round trip, sub-millimetre
    mesh = world["pylons"]["p"]["mesh"]
    assert mesh["position"][:2] == pytest.approx(points[3][:2], abs=1e-6)  # the mesh origin: the same projection
    twin = _twin_geo()
    if twin is not None:  # the digital twin's exact conversion agrees to the micrometre
        for point, raw in zip(points, site.conductors[0].points):
            north, east = twin.px4_project(raw.lat, raw.lon, o.ref_lat_deg, o.ref_lon_deg)
            assert (point[0], -point[1]) == pytest.approx((float(north), float(east)), abs=1e-6)


def test_world_axes_are_north_west_up_about_a_float32_ref_alt():
    o = origin(55.0, 10.0, -0.91409206390380859)
    assert o.ref_alt_m == pytest.approx(-0.914092063903808, abs=1e-12)  # float32, as PX4 sends it
    assert site_truth.world_to_gnss(100.0, 0.0, 0.0, o)[0] > 55.0
    assert site_truth.world_to_gnss(0.0, 100.0, 0.0, o)[1] < 10.0
    assert site_truth.gnss_to_world(55.0, 10.0, 16.0, o)[2] == pytest.approx(16.0 - o.ref_alt_m, abs=1e-12)
    rng = random.Random(3)
    for _ in range(200):
        world = (rng.uniform(-3000, 3000), rng.uniform(-3000, 3000), rng.uniform(-100, 100))
        back = site_truth.gnss_to_world(*site_truth.world_to_gnss(*world, o), o)
        assert math.dist(back, world) < 1e-6


# ----------------------------------------------------------- extraction geodesy


def test_gazebo_enu_round_trips_through_wgs84():
    rng = random.Random(7)
    for _ in range(200):
        enu = (rng.uniform(-200, 200), rng.uniform(-200, 200), rng.uniform(-5, 40))
        geo = site_truth.enu_to_geodetic(*enu, 55.47009678, 10.32940528, 16.0)
        assert math.dist(site_truth.geodetic_to_enu(*geo, 55.47009678, 10.32940528, 16.0), enu) < 1e-6
    # 100 m north at 55.47 deg is 0.000898 deg of latitude on WGS84.
    lat, lon, h = site_truth.enu_to_geodetic(0.0, 100.0, 0.0, 55.47009678, 10.32940528, 16.0)
    assert lat - 55.47009678 == pytest.approx(100.0 / 111334.0, rel=2e-3) and lon == pytest.approx(10.32940528)


@pytest.mark.skipif(SITE is None, reason="no site file in this checkout")
def test_the_site_file_holds_the_sim_conductors_and_pylons():
    site = site_truth.load_site(SITE)
    assert [c.id for c in site.conductors] == ["conductor_1", "conductor_2", "conductor_3", "conductor_4"]
    assert len(site.pylons) == 2 and site.vertical_datum and site.ground_alt == pytest.approx(15.97, abs=1e-4)
    raw = yaml.safe_load(SITE.read_text())
    gz = raw["source"]["gazebo_origin"]
    lat0, lon0, h0 = gz["latitude_deg"], gz["longitude_deg"], gz["elevation_m"]
    if CONDUCTORS is not None:
        samples = yaml.safe_load(CONDUCTORS.read_text())["conductors"]
        for conductor, raw_conductor in zip(site.conductors, samples):
            for point, sample in zip(conductor.points, raw_conductor["samples"]):
                back = site_truth.geodetic_to_enu(point.lat, point.lon, point.alt, lat0, lon0, h0)
                assert math.dist(back, sample) < 2e-3  # the file rounds to 1e-10 deg and 0.1 mm
    # The pylons stand at the conductor ends: the first and last sample of each
    # conductor lie inside a pylon's footprint (in Gazebo ENU).
    footprints = []
    for pylon in site.pylons:
        corners = [site_truth.geodetic_to_enu(q.lat, q.lon, q.alt, lat0, lon0, h0) for q in pylon.footprint]
        footprints.append((min(c[0] for c in corners), max(c[0] for c in corners),
                           min(c[1] for c in corners), max(c[1] for c in corners)))
        assert pylon.top_alt - pylon.base_alt == pytest.approx(9.71, abs=0.05)
    for conductor in site.conductors:
        for end in (conductor.points[0], conductor.points[-1]):
            e, n, _ = site_truth.geodetic_to_enu(end.lat, end.lon, end.alt, lat0, lon0, h0)
            assert any(x0 - 0.5 <= e <= x1 + 0.5 and y0 - 0.5 <= n <= y1 + 0.5 for x0, x1, y0, y1 in footprints)


@pytest.mark.skipif(SITE is None, reason="no site file in this checkout")
def test_field_alignment_applies_to_real_flights_only():
    site = site_truth.load_site(SITE)
    assert site.alignment_for("real") is not None and site.alignment_for("sim") is None
    o = origin(55.470206325183696, 10.329188222818917, -0.914)
    plain = site_truth.site_in_world(site, o)
    shifted = site_truth.site_in_world(site, o, alignment=site.field_alignment)
    a, b = plain["conductors"]["conductor_1"][0], shifted["conductors"]["conductor_1"][0]
    assert b[0] - a[0] == pytest.approx(site.field_alignment.north_m)
    assert b[1] - a[1] == pytest.approx(-site.field_alignment.east_m)


def test_pylon_alignment_pairs_captures_by_agreement():
    site = _square_site()
    ref = site.pylons[0].footprint[0]
    o = origin(ref.lat, ref.lon)
    shift = (4.0, -7.0)  # north, west in world

    def captured(pylon):
        cx = sum(site_truth.gnss_to_world(q.lat, q.lon, 0, o)[0] for q in pylon.footprint) / 4
        cy = sum(site_truth.gnss_to_world(q.lat, q.lon, 0, o)[1] for q in pylon.footprint) / 4
        return site_truth.GeoPoint(*site_truth.world_to_gnss(cx + shift[0], cy + shift[1], 10.0, o))

    north, east, spread = site_truth.pylon_alignment(site, [captured(site.pylons[1]), captured(site.pylons[0])])
    assert north == pytest.approx(4.0, abs=1e-6) and east == pytest.approx(7.0, abs=1e-6) and spread < 1e-6


# ----------------------------------------------------- the world's meshes


def _stl_corners(path: Path) -> list[tuple[float, float, float]]:
    data = path.read_bytes()
    (count,) = struct.unpack_from("<I", data, 80)
    assert len(data) == 84 + 50 * count
    corners = []
    for i in range(count):
        values = struct.unpack_from("<12f", data, 84 + 50 * i)
        corners += [values[3:6], values[6:9], values[9:12]]
    return corners


def test_meshes_are_placed_through_the_projection_with_yaw_alignment_and_datum(tmp_path):
    site = site_truth.parse_site({
        "format": site_truth.SITE_FORMAT, "format_version": 2, "site": "t", "horizontal_datum": "WGS84",
        "vertical_datum": {"name": "t"}, "ground": {"altitude_m": 16.0},
        "conductors": [{"id": "c", "points": [[55.47, 10.33, 20.0], [55.4701, 10.33, 20.0]]}],
        "pylons": [{"id": "p", "base_altitude_m": 16.0, "top_altitude_m": 26.0, "footprint": [[55.47, 10.33, 16.0]],
                    "mesh": {"file": "meshes/p.stl", "position": [55.47, 10.33, 16.0], "yaw_deg": 30.0}}],
        "field_alignment": {"north_m": 5.0, "east_m": -20.0, "applies_to": ["real"]},
    }, tmp_path / "site.yaml")
    o = origin(55.47, 10.33, 1.0)
    plain = site_truth.site_in_world(site, o)["pylons"]["p"]["mesh"]
    # At the origin; 30 deg counterclockwise from east is -60 deg from north in world (x north, y west), up to
    # the turn of directions between the WGS84 ellipsoid (Gazebo) and PX4's sphere (0.05 deg at 55 deg north):
    # the mesh turns with the projected conductors and footprints.
    assert plain["position"] == pytest.approx((0.0, 0.0, 15.0), abs=1e-9)
    assert math.degrees(plain["yaw"]) == pytest.approx(-60.0, abs=0.1)
    assert plain["scale"] == 1.0 and plain["rgba"] is None
    assert plain["path"] == (tmp_path / "meshes" / "p.stl").resolve()
    moved = site_truth.site_in_world(site, o, datum_offset_m=-0.5, alignment=site.field_alignment)["pylons"]["p"]["mesh"]
    assert moved["position"] == pytest.approx((5.0, 20.0, 14.5), abs=1e-9)  # 5 m north, 20 m west, 0.5 m down
    assert moved["yaw"] == pytest.approx(plain["yaw"], abs=1e-12)
    # About another origin 2 km away the yaw follows the projection (PX4's azimuthal frame) as well.
    far = site_truth.site_in_world(site, origin(55.48, 10.36))["pylons"]["p"]["mesh"]
    assert math.degrees(far["yaw"]) == pytest.approx(math.degrees(plain["yaw"]), abs=0.05)


def test_conductor_cylinders_join_consecutive_points_with_overlap():
    cylinders = site_truth.segment_cylinders([(0, 0, 0), (3, 4, 0), (3, 4, 0), (3, 4, 2)], 0.0125)
    assert len(cylinders) == 2  # the repeated point draws nothing
    assert cylinders[0]["centre"] == pytest.approx((1.5, 2.0, 0.0)) and cylinders[0]["length"] == pytest.approx(5.025)
    assert cylinders[0]["axis"] == pytest.approx((0.6, 0.8, 0.0))
    rng = random.Random(5)
    for _ in range(100):
        axis = [rng.uniform(-1, 1) for _ in range(3)]
        norm = math.sqrt(sum(v * v for v in axis))
        axis = [v / norm for v in axis]
        x, y, z, w = site_truth.quaternion_z_to(axis)
        # The rotated +z (third column of the rotation matrix).
        rotated = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
        assert rotated == pytest.approx(axis, abs=1e-9)
    assert site_truth.quaternion_z_to((0.0, 0.0, -1.0)) == (1.0, 0.0, 0.0, 0.0)


@pytest.mark.skipif(None in (CONDUCTORS, MODEL_SDF, WORLD_SDF), reason="Gazebo-simulation-assets is not checked out")
def test_conductor_cylinders_are_the_sim_worlds_collision_cylinders():
    """The same cylinders as the world's model.sdf conductor collisions: centre, length, axis and radius."""
    raw = yaml.safe_load(CONDUCTORS.read_text())
    include = re.search(r"<uri>model://hcaa_pylon_setup</uri>\s*<pose[^>]*>([^<]+)</pose>", WORLD_SDF.read_text())
    offset = [float(v) for v in include.group(1).split()[:3]]
    collisions = {}
    for collision in ET.fromstring(MODEL_SDF.read_text()).iter("collision"):
        if "_segment_" in collision.get("name"):
            x, y, z, _roll, pitch, yaw = (float(v) for v in collision.findtext("pose").split())
            collisions[collision.get("name")] = ((x + offset[0], y + offset[1], z + offset[2]), pitch, yaw,
                                                 float(collision.findtext(".//radius")),
                                                 float(collision.findtext(".//length")))
    drawn = 0
    for conductor in raw["conductors"]:
        for index, cylinder in enumerate(site_truth.segment_cylinders(conductor["samples"],
                                                                      raw["conductor_radius_m"])):
            centre, pitch, yaw, radius, length = collisions[f"{conductor['id']}_segment_{index:02d}"]
            assert cylinder["centre"] == pytest.approx(centre, abs=2e-6)
            assert cylinder["length"] == pytest.approx(length, abs=2e-6) and radius == raw["conductor_radius_m"]
            axis = (math.sin(pitch) * math.cos(yaw), math.sin(pitch) * math.sin(yaw), math.cos(pitch))
            assert cylinder["axis"] == pytest.approx(axis, abs=1e-6)
            drawn += 1
    assert drawn == len(collisions) == 96


@pytest.mark.skipif(SITE is None, reason="no site file in this checkout")
def test_the_site_meshes_exist_and_sit_on_the_pylon_boxes():
    """Each pylon's STL, placed by its world pose (SIM and real), fills its bounding box from the world's mesh."""
    site = site_truth.load_site(SITE)
    assert all(path.is_file() for path in site.mesh_paths()), site.mesh_paths()
    assert [p.name for p in site.mesh_paths()] == ["pylon.stl"]  # the pylons only: no ground or terrain
    assert "mesh" not in yaml.safe_load(SITE.read_text())["ground"]
    o = origin(55.470206325183696, 10.329188222818917, -0.914)
    for alignment in (None, site.field_alignment):
        world = site_truth.site_in_world(site, o, alignment=alignment)
        for pylon in world["pylons"].values():
            pose = pylon["mesh"]
            c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
            corners = _stl_corners(pose["path"])
            placed = [(pose["position"][0] + pose["scale"] * (c * x - s * y),
                       pose["position"][1] + pose["scale"] * (s * x + c * y),
                       pose["position"][2] + pose["scale"] * z) for x, y, z in corners]
            # The box (axis-aligned in Gazebo ENU) is a rectangle in world, up to the projection's scale (~0.3 %).
            box = pylon["base"] + pylon["top"]
            for axis in range(3):
                low, high = min(p[axis] for p in box), max(p[axis] for p in box)
                assert min(p[axis] for p in placed) == pytest.approx(low, abs=0.04)
                assert max(p[axis] for p in placed) == pytest.approx(high, abs=0.04)


# ------------------------------------------------------- origin and datum


def _square_site(alignment: dict | None = None) -> site_truth.Site:
    lat0, lon0 = 55.47, 10.33

    def geo(e, n, u):
        return list(site_truth.enu_to_geodetic(e, n, u, lat0, lon0, 16.0))

    raw = {
        "format": site_truth.SITE_FORMAT, "format_version": 2, "site": "test", "horizontal_datum": "WGS84",
        "vertical_datum": {"name": "test"},
        "ground": {"altitude_m": 16.0},
        "conductors": [{"id": "c1", "radius_m": 0.0125, "points": [geo(0, 0, 8), geo(15, 0, 7), geo(30, 0, 8)]}],
        "pylons": [{"id": f"p{i}", "base_altitude_m": 16.0, "top_altitude_m": 26.0,
                    "footprint": [geo(x, -1, 0), geo(x + 2, -1, 0), geo(x + 2, 1, 0), geo(x, 1, 0)],
                    "mesh": {"file": "meshes/pylon.stl", "position": geo(x + 1, 0, 0), "yaw_deg": yaw, "scale": 1.0,
                             "rgba": [0.45, 0.48, 0.5, 1.0]}}
                   for i, x, yaw in ((1, -1, 0.0), (2, 29, 90.0))],
    }
    if alignment:
        raw["field_alignment"] = alignment
    return site_truth.parse_site(raw)


def test_layers_reproject_when_the_px4_origin_changes():
    layers = GroundLayers(_square_site(), datum_offset=0.0)
    assert not layers.needs_publish()  # nothing to draw without an origin
    a = origin(55.47, 10.33, 1.0, stamp=10)
    assert layers.update_origin(a) and layers.needs_publish()
    first = layers.truth()["conductors"]["c1"][0]
    layers.mark_published()
    assert not layers.update_origin(origin(55.47, 10.33, 1.0, stamp=10)) and not layers.needs_publish()
    b = origin(55.4701, 10.3302, 3.0, stamp=20)  # a new EKF origin ~11 m north, ~13 m east, 2 m higher
    assert layers.update_origin(b) and layers.needs_publish()
    second = layers.truth()["conductors"]["c1"][0]
    # Same place on Earth: the shift is the old origin's position in the new frame.
    expected = site_truth.gnss_to_world(a.ref_lat_deg, a.ref_lon_deg, a.ref_alt_m, b)
    assert math.dist([second[i] - first[i] for i in range(3)], expected) < 1e-3
    # And the projection is exactly the overview provider's under the new origin.
    p = layers.site.conductors[0].points[0]
    assert math.dist(second, site_truth.gnss_to_world(p.lat, p.lon, p.alt, b)) < 1e-9


def test_datum_auto_estimate_waits_for_the_ground_and_ignores_flight():
    layers = GroundLayers(_square_site(), datum_offset="auto", clearance_m=0.1, required_samples=5)
    layers.update_origin(origin(55.47, 10.33, -0.9))
    assert "provisional" in layers.datum_text() and layers.datum_offset == 0.0
    for i in range(20):  # flying: ignored
        layers.add_ground_sample(t_s=i, landed=False, z_ned=-10.0)
    assert layers.estimator.offset() is None
    for i in range(20, 30):  # standing: PX4 altitude -0.9 + 17.0 = 16.1 m, minus 0.1 clearance, minus 16.0 ground
        layers.add_ground_sample(t_s=i, landed=True, z_ned=-17.0)
    assert layers.datum_offset == pytest.approx(0.0, abs=1e-5)
    assert "auto" in layers.datum_text() and layers.needs_publish()
    fixed = GroundLayers(_square_site(), datum_offset="-0.5")
    fixed.update_origin(origin(55.47, 10.33))
    assert fixed.datum_offset == -0.5 and fixed.truth()["ground_z"] == pytest.approx(15.5)


@pytest.mark.skipif(FIELD_BAG is None or SITE is None, reason="the 2026-12-08 field bag is not pulled here")
def test_datum_auto_estimate_on_a_recorded_pre_takeoff_segment():
    """2026-12-08 14:36, P2 approach flight: 60 s standing on the ground before takeoff (519 s)."""
    rosbag2_py = pytest.importorskip("rosbag2_py")
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    layers = GroundLayers(site_truth.load_site(SITE), profile="real", datum_offset="auto")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(FIELD_BAG)), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = ["/fmu/out/vehicle_local_position", "/fmu/out/vehicle_land_detected"]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    classes = {name: get_message(types[name]) for name in topics}
    start, landed = None, None
    while reader.has_next():
        name, data, stamp = reader.read_next()
        start = stamp if start is None else start
        if stamp - start > 60e9:
            break
        msg = deserialize_message(data, classes[name])
        if name.endswith("land_detected"):
            landed = bool(msg.landed)
        elif landed is not None:
            layers.update_origin(site_truth.origin_from_local_position(msg))
            layers.add_ground_sample(t_s=msg.timestamp * 1e-6, landed=landed, z_ned=float(msg.z))
    assert layers.origin is not None and layers.origin.ref_alt_m == pytest.approx(-0.914, abs=1e-3)
    offset = layers.estimator.offset()
    assert offset is not None
    # PX4 put the standing aircraft at 16.06 m AMSL: the SIM world's 16.0 m elevation is ~AMSL.
    assert offset == pytest.approx(-0.01, abs=0.1)  # against the SIM ground at 15.97 m


# ------------------------------------------------------------- RViz views


def test_the_replay_view_shows_profile_and_ground_layer_topics_only():
    directory = PACKAGE / "config" / "visualization"
    known = {t for name in profiles.available_profiles(directory)
             for t in profiles.load_profile(name, directory).topic_names}
    path = directory / "rviz" / "replay.rviz"
    assert profiles.rviz_fixed_frame(path) == "world"
    shown = {topic for _, topic in profiles.rviz_topics(path)}
    assert shown <= known | set(profiles.GROUND_LAYER_TOPICS), shown - known
    assert set(profiles.GROUND_LAYER_TOPICS) <= shown
    perception = {topic for _, topic in profiles.rviz_topics(directory / "rviz" / "perception.rviz")}
    assert set(profiles.GROUND_LAYER_TOPICS) <= perception
    assert "/fmu/out/vehicle_local_position" in profiles.load_profile("perception", directory).topic_names
