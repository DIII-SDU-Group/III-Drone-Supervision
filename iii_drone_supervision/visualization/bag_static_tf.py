#!/usr/bin/env python3
"""Publish a bag's recorded ``/tf_static``, latched: ``bag_static_tf.py <bag folder>``.

A ``ros2 bag play`` started at an offset (or after a seek) skips the static
transforms recorded at the bag's start, so ``iii viz play`` latches them
separately (``replay_session.py``).
"""

from __future__ import annotations

import sys


def recorded_static_transforms(bag: str) -> list:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("", ""))
    if "/tf_static" not in {t.name for t in reader.get_all_topics_and_types()}:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf_static"]))
    transforms = {}
    while reader.has_next():
        _, data, _ = reader.read_next()
        for transform in deserialize_message(data, TFMessage).transforms:
            transforms[(transform.header.frame_id, transform.child_frame_id)] = transform
    return list(transforms.values())


def main(argv: list[str] | None = None) -> int:  # pragma: no cover - ROS runtime
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    argv = sys.argv[1:] if argv is None else argv
    transforms = recorded_static_transforms(argv[0])
    if not transforms:
        print(f"{argv[0]} holds no /tf_static; nothing to publish", flush=True)
        return 0
    rclpy.init()
    node = rclpy.create_node("bag_static_tf")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_publisher(TFMessage, "/tf_static", qos).publish(TFMessage(transforms=transforms))
    for t in transforms:
        print(f"recorded /tf_static {t.header.frame_id} -> {t.child_frame_id}", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # silent: a shutdown ends the spin
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
