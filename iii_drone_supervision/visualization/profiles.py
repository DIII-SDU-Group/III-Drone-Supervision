"""Visualization profiles: the topics ``iii viz`` shows live and replays.

One YAML file per profile in ``config/visualization/`` (this package), with
the RViz configuration it opens beside it in ``config/visualization/rviz/``::

    description: what the profile is for
    rviz: rviz/flight.rviz
    topics:
      - name: /tf
        type: tf2_msgs/msg/TFMessage
        qos: {reliability: reliable, durability: volatile, depth: 100}
      - name: /sensor/mmwave/points
        type: sensor_msgs/msg/PointCloud2
        qos: {reliability: best_effort, durability: volatile, depth: 1}
        max_rate_hz: 10

``qos`` is what the visualization domain offers (what RViz must request).
A topic without ``max_rate_hz`` is bridged by ``domain_bridge``, which
subscribes in the stack domain with the same QoS. A rate-limited topic is
forwarded by the bridge process's own rate limiter (``bridge``): it
subscribes best effort in the stack domain only while someone subscribes in
the visualization domain and republishes at most ``max_rate_hz`` with
``qos``. Raw images are refused: images only go out as ``.../compressed``
topics, rate-limited, and so do point clouds.

This module is ROS-free: the ground computer's CLI loads it from the
checkout (PyYAML only).
"""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import re
from typing import Any, Mapping

import yaml


PROFILE_DIRECTORY_ENV = "III_VIZ_PROFILE_DIR"
# The visualization domain the Pi forwards into and the laptop's RViz joins;
# provisioned as iii_viz_ros_domain_id in /etc/iii/runtime.env.
VIZ_DOMAIN_ENV = "III_VIZ_DOMAIN_ID"
DEFAULT_VIZ_DOMAIN_ID = 43
# The laptop-local domain a pulled bag is replayed into (no network).
PLAYBACK_DOMAIN_ENV = "III_VIZ_PLAYBACK_DOMAIN_ID"
DEFAULT_PLAYBACK_DOMAIN_ID = 44
# The portable ROS 2 domain range on Linux (as the provisioning preflight).
MAX_DOMAIN_ID = 101

RELIABILITY = ("reliable", "best_effort")
DURABILITY = ("volatile", "transient_local")
# Too heavy for the Wi-Fi link at their native rate: always rate-limited.
# Published on the ground computer by ground_layers_node.py (the site's true
# structure and the stored overviews), never forwarded: RViz views may show them.
GROUND_LAYER_TOPICS = ("/viz/ground/site_truth", "/viz/ground/overviews")
RATE_LIMITED_TYPES = ("sensor_msgs/msg/PointCloud2", "sensor_msgs/msg/CompressedImage")
REFUSED_TYPES = {
    "sensor_msgs/msg/Image": "raw images are never forwarded; use the .../compressed topic (sensor_msgs/msg/CompressedImage)",
}
_TYPE = re.compile(r"^[a-z][a-z0-9_]*/msg/[A-Z][A-Za-z0-9]*$")
_TOPIC = re.compile(r"^(/[A-Za-z][A-Za-z0-9_]*)+$")
_PROFILE_NAME = re.compile(r"^[a-z][a-z0-9_]*$")


class ProfileError(ValueError):
    """A profile that does not exist or does not validate."""


@dataclass(frozen=True)
class TopicQos:
    reliability: str
    durability: str
    depth: int

    def as_bridge_qos(self) -> dict[str, Any]:
        return {
            "reliability": self.reliability,
            "durability": self.durability,
            "history": "keep_last",
            "depth": self.depth,
        }


@dataclass(frozen=True)
class VizTopic:
    name: str
    type: str
    qos: TopicQos
    max_rate_hz: float | None = None

    @property
    def rate_limited(self) -> bool:
        return self.max_rate_hz is not None


@dataclass(frozen=True)
class VizProfile:
    name: str
    description: str
    rviz: Path
    topics: tuple[VizTopic, ...]

    @property
    def topic_names(self) -> tuple[str, ...]:
        return tuple(topic.name for topic in self.topics)

    def topic(self, name: str) -> VizTopic:
        for topic in self.topics:
            if topic.name == name:
                return topic
        raise KeyError(name)


# ----------------------------------------------------------------- location


def profile_directory(environment: Mapping[str, str] | None = None) -> Path:
    """Where the profiles are: III_VIZ_PROFILE_DIR, else this checkout's
    Supervision sources, else the installed package share."""
    env = os.environ if environment is None else environment
    configured = env.get(PROFILE_DIRECTORY_ENV)
    if configured:
        return Path(configured).expanduser()
    candidates = []
    workspace = env.get("WORKSPACE_DIR")
    if workspace:
        candidates.append(Path(workspace) / "src" / "III-Drone-Supervision" / "config" / "visualization")
    candidates.append(Path(__file__).resolve().parents[2] / "config" / "visualization")
    for candidate in candidates:
        if candidate.is_dir():
            return candidate
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("iii_drone_supervision")) / "config" / "visualization"
    except Exception:  # pragma: no cover - only without the sources and ROS
        return candidates[-1]  # silent: not installed in this environment; the fallback stands in


def available_profiles(directory: Path | None = None) -> list[str]:
    root = profile_directory() if directory is None else directory
    if not root.is_dir():
        return []
    return sorted(path.stem for path in root.glob("*.yaml"))


# ------------------------------------------------------------------ loading


def _qos(raw: Any, where: str, problems: list[str]) -> TopicQos:
    if not isinstance(raw, Mapping):
        problems.append(f"{where}: qos must be a mapping with reliability, durability and depth")
        return TopicQos("reliable", "volatile", 1)
    unknown = sorted(set(raw) - {"reliability", "durability", "depth"})
    if unknown:
        problems.append(f"{where}: unknown qos keys {unknown}")
    reliability = raw.get("reliability")
    durability = raw.get("durability")
    depth = raw.get("depth")
    if reliability not in RELIABILITY:
        problems.append(f"{where}: qos reliability must be one of {RELIABILITY}, got {reliability!r}")
    if durability not in DURABILITY:
        problems.append(f"{where}: qos durability must be one of {DURABILITY}, got {durability!r}")
    if not isinstance(depth, int) or isinstance(depth, bool) or not 1 <= depth <= 1000:
        problems.append(f"{where}: qos depth must be an integer 1..1000, got {depth!r}")
        depth = 1
    return TopicQos(str(reliability), str(durability), int(depth))


def _topic(raw: Any, index: int, problems: list[str]) -> VizTopic | None:
    where = f"topics[{index}]"
    if not isinstance(raw, Mapping):
        problems.append(f"{where}: must be a mapping")
        return None
    unknown = sorted(set(raw) - {"name", "type", "qos", "max_rate_hz"})
    if unknown:
        problems.append(f"{where}: unknown keys {unknown}")
    name = raw.get("name")
    if not isinstance(name, str) or not _TOPIC.match(name):
        problems.append(f"{where}: name must be an absolute topic name, got {name!r}")
        return None
    where = f"{name}"
    message_type = raw.get("type")
    if not isinstance(message_type, str) or not _TYPE.match(message_type):
        problems.append(f"{where}: type must look like package/msg/Type, got {message_type!r}")
        message_type = str(message_type)
    if message_type in REFUSED_TYPES:
        problems.append(f"{where}: {REFUSED_TYPES[message_type]}")
    qos = _qos(raw.get("qos"), where, problems)
    rate = raw.get("max_rate_hz")
    if rate is not None:
        if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not 0 < rate <= 100:
            problems.append(f"{where}: max_rate_hz must be a number in (0, 100], got {rate!r}")
            rate = None
        else:
            rate = float(rate)
    if message_type in RATE_LIMITED_TYPES and rate is None:
        problems.append(f"{where}: {message_type} is too heavy for the Wi-Fi link; give it a max_rate_hz")
    if message_type == "sensor_msgs/msg/CompressedImage" and not name.endswith("/compressed"):
        problems.append(f"{where}: an image topic must be the compressed transport (.../compressed)")
    if rate is not None and qos.durability == "transient_local":
        problems.append(f"{where}: a rate-limited topic cannot be transient_local")
    return VizTopic(name=name, type=message_type, qos=qos, max_rate_hz=rate)


def parse_profile(name: str, raw: Any, directory: Path) -> VizProfile:
    """Validate a profile's YAML; raises ProfileError listing every problem."""
    problems: list[str] = []
    if not _PROFILE_NAME.match(name):
        problems.append(f"profile name must be lower_snake_case, got {name!r}")
    if not isinstance(raw, Mapping):
        raise ProfileError(f"visualization profile {name!r}: the file must be a mapping")
    unknown = sorted(set(raw) - {"description", "rviz", "topics"})
    if unknown:
        problems.append(f"unknown keys {unknown}")
    description = raw.get("description")
    if not isinstance(description, str) or not description.strip():
        problems.append("description is required")
        description = ""
    rviz = raw.get("rviz")
    rviz_path = directory / str(rviz) if isinstance(rviz, str) and rviz else directory / f"rviz/{name}.rviz"
    if not isinstance(rviz, str) or not rviz:
        problems.append("rviz (the RViz configuration, relative to the profile) is required")
    elif not rviz_path.is_file():
        problems.append(f"rviz configuration not found: {rviz_path}")
    topics_raw = raw.get("topics")
    topics: list[VizTopic] = []
    if not isinstance(topics_raw, list) or not topics_raw:
        problems.append("topics must be a non-empty list")
        topics_raw = []
    for index, entry in enumerate(topics_raw):
        topic = _topic(entry, index, problems)
        if topic is not None:
            topics.append(topic)
    names = [topic.name for topic in topics]
    duplicates = sorted({topic for topic in names if names.count(topic) > 1})
    if duplicates:
        problems.append(f"duplicate topics {duplicates}")
    if problems:
        raise ProfileError(
            f"visualization profile {name!r} is invalid:\n  " + "\n  ".join(problems)
        )
    return VizProfile(name=name, description=description.strip(), rviz=rviz_path, topics=tuple(topics))


def load_profile(name: str, directory: Path | None = None) -> VizProfile:
    root = profile_directory() if directory is None else directory
    path = root / f"{name}.yaml"
    if not _PROFILE_NAME.match(name) or not path.is_file():
        known = ", ".join(available_profiles(root)) or "none"
        raise ProfileError(f"no visualization profile {name!r} (profiles: {known}; in {root})")
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ProfileError(f"visualization profile {name!r} cannot be read: {exc}") from exc
    return parse_profile(name, raw, root)


# ------------------------------------------------------------------ domains


def _domain(environment: Mapping[str, str], key: str, default: int) -> int:
    raw = str(environment.get(key, "") or "").strip()
    if not raw:
        return default
    if not raw.isdigit() or int(raw) > MAX_DOMAIN_ID:
        raise ProfileError(f"{key} must be a ROS domain id 0..{MAX_DOMAIN_ID}, got {raw!r}")
    return int(raw)


def stack_domain_id(environment: Mapping[str, str] | None = None) -> int:
    """The stack's domain: ROS_DOMAIN_ID of the runtime (provisioned, default 0)."""
    return _domain(os.environ if environment is None else environment, "ROS_DOMAIN_ID", 0)


def viz_domain_id(environment: Mapping[str, str] | None = None) -> int:
    return _domain(os.environ if environment is None else environment, VIZ_DOMAIN_ENV, DEFAULT_VIZ_DOMAIN_ID)


def playback_domain_id(environment: Mapping[str, str] | None = None) -> int:
    return _domain(
        os.environ if environment is None else environment, PLAYBACK_DOMAIN_ENV, DEFAULT_PLAYBACK_DOMAIN_ID
    )


# ------------------------------------------------------------------- bridge


def bridge_config(profile: VizProfile, from_domain: int, to_domain: int) -> dict[str, Any]:
    """The domain_bridge YAML configuration: the profile's topics without a rate limit."""
    if from_domain == to_domain:
        raise ProfileError(
            f"the visualization domain ({to_domain}) must differ from the stack domain ({from_domain})"
        )
    return {
        "name": f"iii_viz_{profile.name}",
        "from_domain": from_domain,
        "to_domain": to_domain,
        "topics": {
            topic.name: {"type": topic.type, "qos": topic.qos.as_bridge_qos()}
            for topic in profile.topics
            if not topic.rate_limited
        },
    }


def rate_limited_topics(profile: VizProfile) -> tuple[VizTopic, ...]:
    return tuple(topic for topic in profile.topics if topic.rate_limited)


# --------------------------------------------------------------------- RViz


def rviz_topics(path: Path) -> list[tuple[str, str]]:
    """``(display class, topic)`` of every display with a topic in an RViz file."""
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    displays = ((data.get("Visualization Manager") or {}).get("Displays")) or []
    found: list[tuple[str, str]] = []

    def visit(items: list) -> None:
        for display in items:
            if not isinstance(display, Mapping):
                continue
            topic = display.get("Topic")
            if isinstance(topic, Mapping) and topic.get("Value"):
                found.append((str(display.get("Class")), str(topic["Value"])))
            nested = display.get("Displays")
            if isinstance(nested, list):
                visit(nested)

    visit(displays)
    return found


def rviz_fixed_frame(path: Path) -> str | None:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    options = (data.get("Visualization Manager") or {}).get("Global Options") or {}
    frame = options.get("Fixed Frame")
    return str(frame) if frame else None
