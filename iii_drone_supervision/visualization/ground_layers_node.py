#!/usr/bin/env python3
"""Ground-side RViz layers: the site's true power-line structure and the stored overviews, in ``world``.

Runs on the ground computer (devcontainer), in the visualization or playback
domain, never on the Pi. It subscribes to PX4's ``/fmu/out/vehicle_local_position``
(the live forwarded topic in ``iii viz open perception``, the bag's in
``iii viz play``) and publishes:

- ``/viz/ground/site_truth`` (MarkerArray): the SIM world's own structure, from
  the site file (``site_truth.py``): the pylon meshes (MESH_RESOURCE, placed and
  scaled as the world places them), the conductors as the world's collision
  cylinders (true diameter), the satellite-textured ground quad, labels and a
  caption. Mesh URIs are ``file://`` paths resolved here from the site file's
  location, so RViz must see the same filesystem: it does, both run in the
  ground computer's devcontainer (``iii viz open`` and ``iii viz play``);
- ``/viz/ground/overviews`` (MarkerArray): the stored powerline and pylon
  overviews, from ``powerline_overview.yaml`` / ``pylon_overview.yaml``.

Both are projected through PX4's CURRENT EKF origin with the overview
provider's projection, and again whenever the origin changes. Parameters:

- ``site_file``: the site file (required);
- ``profile``: the runtime profile of the data (``real``, ``sim`` ...); the
  site's ``field_alignment`` applies to the profiles it names;
- ``alignment``: ``auto`` (by profile), ``field`` or ``none``;
- ``datum_offset``: metres added to the site's altitudes to give PX4's AMSL
  altitude, or ``auto``: estimated from the aircraft standing on the ground
  (landed) as ref_alt - z minus ``clearance_m`` minus the site's ground
  altitude; 0 until estimated;
- ``clearance_m``: height of the aircraft's reference point above the ground
  when it stands on it (default 0.1 m);
- ``overview_dir``: a directory with stored overview files (optional).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Any

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from iii_drone_supervision.visualization import site_truth  # noqa: E402


CONDUCTOR_RGBA = (1.0, 0.78, 0.0, 1.0)  # the SIM draws them near black; yellow stands out in RViz
PYLON_LABEL_RGBA = (0.8, 0.85, 1.0, 1.0)
OVERVIEW_LINE_RGBA = (0.0, 0.85, 1.0, 0.9)
OVERVIEW_PYLON_RGBA = (1.0, 0.2, 1.0, 0.8)
SAMPLE_PERIOD_S = 0.5


class GroundLayers:
    """The layers' content as plain data; ``GroundLayersNode`` turns it into markers."""

    def __init__(self, site: site_truth.Site, *, profile: str = "", alignment: str = "auto",
                 datum_offset: str | float = "auto", clearance_m: float = 0.1,
                 overviews: dict[str, Path] | None = None, required_samples: int = 5) -> None:
        self.site = site
        if alignment == "auto":
            self.alignment = site.alignment_for(profile)
        elif alignment == "field":
            self.alignment = site.field_alignment
        elif alignment == "none":
            self.alignment = None
        else:
            raise ValueError(f"alignment must be auto, field or none, got {alignment!r}")
        self.auto_datum = str(datum_offset).strip().lower() == "auto"
        self.fixed_datum = 0.0 if self.auto_datum else float(datum_offset)
        self.estimator = site_truth.DatumEstimator(site.ground_alt, clearance_m, required_samples)
        self.origin: site_truth.Origin | None = None
        self.overview_line = (site_truth.load_powerline_overview(overviews["powerline"])
                              if overviews and "powerline" in overviews else None)
        self.overview_pylons = (site_truth.load_pylon_overview(overviews["pylon"])
                                if overviews and "pylon" in overviews else None)
        self._last_sample_s = -math.inf
        self._published: tuple | None = None

    # --- inputs
    def update_origin(self, origin: site_truth.Origin | None) -> bool:
        """True when the origin changed (the layers must be re-projected)."""
        if origin is None or origin == self.origin:
            return False
        self.origin = origin
        return True

    def add_ground_sample(self, *, t_s: float, landed: bool, z_ned: float) -> None:
        if not self.auto_datum or self.origin is None or t_s - self._last_sample_s < SAMPLE_PERIOD_S:
            return
        self._last_sample_s = t_s
        self.estimator.add(landed=landed, aircraft_alt_amsl=self.origin.ref_alt_m - z_ned)

    @property
    def datum_offset(self) -> float:
        if not self.auto_datum:
            return self.fixed_datum
        estimate = self.estimator.offset()
        return 0.0 if estimate is None else estimate

    def datum_text(self) -> str:
        if not self.auto_datum:
            return f"datum offset {self.fixed_datum:+.2f} m (set)"
        estimate = self.estimator.offset()
        if estimate is None:
            return (f"datum offset 0.00 m provisional (auto: waiting for the aircraft on the ground, "
                    f"{len(self.estimator.samples)}/{self.estimator.required})")
        return f"datum offset {estimate:+.2f} m (auto, {len(self.estimator.samples)} ground samples)"

    def needs_publish(self) -> bool:
        """True when what the layers show changed since the last ``mark_published``."""
        return self.origin is not None and self._state() != self._published

    def mark_published(self) -> None:
        self._published = self._state()

    def _state(self) -> tuple:
        return (self.origin, round(self.datum_offset, 2), self.estimator.offset() is None)

    # --- outputs (world frame)
    def truth(self) -> dict[str, Any]:
        assert self.origin is not None
        return site_truth.site_in_world(self.site, self.origin, self.datum_offset, self.alignment)

    def caption(self) -> str:
        shift = ("field alignment {:+.2f} m N, {:+.2f} m E".format(self.alignment.north_m, self.alignment.east_m)
                 if self.alignment else "no field alignment")
        return f"TRUE STRUCTURE (site {self.site.name}): {shift}; {self.datum_text()}"

    def missing_meshes(self) -> list[Path]:
        return [path for path in self.site.mesh_paths() if not path.is_file()]

    def overview_items(self) -> dict[str, list]:
        assert self.origin is not None
        items: dict[str, list] = {"lines": [], "pylons": []}
        if self.overview_line is not None:
            n, e, u = self.overview_line.normal_neu
            norm = math.sqrt(n * n + e * e + u * u) or 1.0
            direction = (n / norm, -e / norm, u / norm)
            for line in self.overview_line.lines:
                p = line.position
                items["lines"].append((line.id, site_truth.gnss_to_world(p.lat, p.lon, p.alt, self.origin),
                                       direction))
        if self.overview_pylons is not None:
            for pylon in self.overview_pylons.pylons:
                p = pylon.position
                items["pylons"].append((pylon.id, site_truth.gnss_to_world(p.lat, p.lon, p.alt, self.origin)))
        return items


# -------------------------------------------------------------------- node


def main(argv: list[str] | None = None) -> int:  # pragma: no cover - ROS runtime
    import rclpy
    from geometry_msgs.msg import Point
    from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray

    class GroundLayersNode(Node):
        def __init__(self) -> None:
            super().__init__("ground_layers")
            declare = self.declare_parameter
            site_file = declare("site_file", "").value
            overview_dir = declare("overview_dir", "").value
            overviews = site_truth.find_overview_files([Path(overview_dir)]) if overview_dir else {}
            self.layers = GroundLayers(
                site_truth.load_site(site_file),
                profile=declare("profile", "").value,
                alignment=declare("alignment", "auto").value,
                datum_offset=declare("datum_offset", "auto").value,
                clearance_m=declare("clearance_m", 0.1).value,
                overviews=overviews,
            )
            self.frame = declare("frame", "world").value
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.truth_pub = self.create_publisher(MarkerArray, "/viz/ground/site_truth", latched)
            self.overview_pub = self.create_publisher(MarkerArray, "/viz/ground/overviews", latched)
            px4 = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            self.landed: tuple[float, bool] | None = None
            self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._on_position, px4)
            self.create_subscription(VehicleLandDetected, "/fmu/out/vehicle_land_detected", self._on_land, px4)
            # Republished every second as well: RViz clears markers when a replay jumps back in time.
            self.create_timer(1.0, lambda: self._publish(force=True))
            self.get_logger().info(
                f"site {site_file}; meshes {', '.join(str(p) for p in self.layers.site.mesh_paths())}; "
                f"overviews {', '.join(str(p) for p in overviews.values()) or 'none'}")
            for path in self.layers.missing_meshes():
                self.get_logger().warning(f"mesh {path} does not exist: RViz cannot draw it "
                                          "(regenerate with scripts/workspace/extract_powerline_truth.py)")

        def _now(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_land(self, msg) -> None:
            self.landed = (self._now(), bool(msg.landed))

        def _on_position(self, msg) -> None:
            if self.layers.update_origin(site_truth.origin_from_local_position(msg)):
                self.get_logger().info(f"PX4 origin {self.layers.origin.describe()}: re-projecting")
            if self.landed is not None and self._now() - self.landed[0] < 2.0:
                landed = self.landed[1]
            else:  # no land detector forwarded: standing still with the ground under it
                landed = (bool(msg.dist_bottom_valid) and msg.dist_bottom < 0.3
                          and abs(msg.vx) < 0.2 and abs(msg.vy) < 0.2 and abs(msg.vz) < 0.2)
            self.layers.add_ground_sample(t_s=msg.timestamp * 1e-6, landed=landed, z_ned=float(msg.z))
            if self.layers.needs_publish():
                self.get_logger().info(self.layers.caption())
                self._publish()

        def _marker(self, ns: str, marker_id: int, kind: int, rgba) -> Marker:
            m = Marker()
            m.header.frame_id = self.frame
            m.ns, m.id, m.type, m.action = ns, marker_id, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        def _text(self, ns: str, marker_id: int, xyz, text: str, rgba, size: float = 0.6) -> Marker:
            m = self._marker(ns, marker_id, Marker.TEXT_VIEW_FACING, rgba)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
            m.scale.z = size
            m.text = text
            return m

        def _mesh(self, ns: str, marker_id: int, pose: dict) -> Marker:
            """A world mesh at its world pose: the site's colour, or the mesh's own materials (textured ground)."""
            embedded = pose["rgba"] is None
            m = self._marker(ns, marker_id, Marker.MESH_RESOURCE, (1.0, 1.0, 1.0, 1.0) if embedded else pose["rgba"])
            m.mesh_resource = pose["path"].as_uri()
            m.mesh_use_embedded_materials = embedded
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pose["position"]
            q = site_truth.quaternion_yaw(pose["yaw"])
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
            m.scale.x = m.scale.y = m.scale.z = pose["scale"]
            return m

        def _publish(self, force: bool = False) -> None:
            if self.layers.origin is None or (not force and not self.layers.needs_publish()):
                return
            self.layers.mark_published()
            truth = self.layers.truth()
            array = MarkerArray()
            segment_id = 0
            for index, (cid, points) in enumerate(sorted(truth["conductors"].items())):
                radius = truth["conductor_radius"][cid]
                for cylinder in site_truth.segment_cylinders(points, radius):
                    m = self._marker("conductors", segment_id, Marker.CYLINDER, CONDUCTOR_RGBA)
                    segment_id += 1
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = cylinder["centre"]
                    q = site_truth.quaternion_z_to(cylinder["axis"])
                    m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
                    m.scale.x = m.scale.y = 2.0 * radius
                    m.scale.z = cylinder["length"]
                    array.markers.append(m)
                end = points[-1]
                array.markers.append(self._text("conductor_labels", index, (end[0], end[1], end[2] + 0.5),
                                                cid, CONDUCTOR_RGBA, 0.4))
            for index, (pid, pylon) in enumerate(sorted(truth["pylons"].items())):
                array.markers.append(self._mesh("pylons", index, pylon["mesh"]))
                base, top = pylon["base"], pylon["top"]
                cx = sum(p[0] for p in base) / len(base)
                cy = sum(p[1] for p in base) / len(base)
                array.markers.append(self._text("pylon_labels", index, (cx, cy, top[0][2] + 0.8), pid,
                                                PYLON_LABEL_RGBA, 0.5))
            if truth["ground_mesh"] is not None:
                array.markers.append(self._mesh("ground", 0, truth["ground_mesh"]))
            all_points = [p for pts in truth["conductors"].values() for p in pts]
            cx = sum(p[0] for p in all_points) / len(all_points)
            cy = sum(p[1] for p in all_points) / len(all_points)
            top_z = max(p[2] for p in all_points)
            array.markers.append(self._text("caption", 0, (cx, cy, top_z + 3.0), self.layers.caption(),
                                            (1.0, 0.9, 0.5, 1.0), 0.6))
            self.truth_pub.publish(array)

            overview = MarkerArray()
            items = self.layers.overview_items()
            for index, (line_id, p, d) in enumerate(items["lines"]):
                segment = self._marker("overview_lines", index, Marker.LINE_LIST, OVERVIEW_LINE_RGBA)
                segment.scale.x = 0.08
                segment.points = [Point(x=p[0] - 20 * d[0], y=p[1] - 20 * d[1], z=p[2] - 20 * d[2]),
                                  Point(x=p[0] + 20 * d[0], y=p[1] + 20 * d[1], z=p[2] + 20 * d[2])]
                overview.markers.append(segment)
                overview.markers.append(self._text("overview_line_labels", index, (p[0], p[1], p[2] + 0.4),
                                                   f"stored line {line_id}", OVERVIEW_LINE_RGBA, 0.35))
            for index, (pylon_id, p) in enumerate(items["pylons"]):
                marker = self._marker("overview_pylons", index, Marker.SPHERE, OVERVIEW_PYLON_RGBA)
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = p
                marker.scale.x = marker.scale.y = marker.scale.z = 0.8
                overview.markers.append(marker)
                overview.markers.append(self._text("overview_pylon_labels", index, (p[0], p[1], p[2] + 0.9),
                                                   f"stored pylon {pylon_id}", OVERVIEW_PYLON_RGBA, 0.4))
            self.overview_pub.publish(overview)

    rclpy.init(args=argv)
    node = GroundLayersNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
