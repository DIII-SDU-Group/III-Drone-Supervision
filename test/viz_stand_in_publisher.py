"""Stand-in for the stack in a test domain: a few profile topics at their
native rates plus topics no profile forwards (test_visualization_bridge.py)."""

import sys

import rclpy
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
from std_msgs.msg import Float32, String
from tf2_msgs.msg import TFMessage


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("viz_stand_in_stack")
    latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
    tf_pub = node.create_publisher(TFMessage, "/tf", 100)
    static_a = node.create_publisher(TFMessage, "/tf_static", latched)
    points_pub = node.create_publisher(PointCloud2, "/sensor/mmwave/points", 10)
    image_pub = node.create_publisher(CompressedImage, "/sensor/cable_camera/image_raw/compressed", 10)
    raw_image_pub = node.create_publisher(Image, "/sensor/cable_camera/image_raw", 10)
    yaw_pub = node.create_publisher(Float32, "/perception/hough_transformer/cable_yaw_angle", 10)
    secret_pub = node.create_publisher(String, "/not_in_any_profile", 10)

    static = TransformStamped()
    static.header.frame_id = "drone"
    static.child_frame_id = "mmwave"
    static.transform.rotation.w = 1.0
    static_a.publish(TFMessage(transforms=[static]))

    cloud = PointCloud2(height=1, width=100, point_step=12, row_step=1200, is_dense=True)
    cloud.header.frame_id = "mmwave"
    cloud.fields = [PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, axis in enumerate("xyz")]
    cloud.data = bytes(1200)
    image = CompressedImage(format="jpeg", data=bytes(20000))
    raw = Image(height=480, width=640, encoding="mono8", step=640, data=bytes(640 * 480))

    def at_50_hz():
        transform = TransformStamped()
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.header.frame_id = "world"
        transform.child_frame_id = "drone"
        transform.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[transform]))

    def at_30_hz():
        cloud.header.stamp = node.get_clock().now().to_msg()
        points_pub.publish(cloud)

    def at_10_hz():
        image.header.stamp = node.get_clock().now().to_msg()
        image_pub.publish(image)
        raw_image_pub.publish(raw)
        yaw_pub.publish(Float32(data=0.5))
        secret_pub.publish(String(data="stack only"))

    node.create_timer(0.02, at_50_hz)
    node.create_timer(1 / 30, at_30_hz)
    node.create_timer(0.1, at_10_hz)
    try:
        rclpy.spin(node)
    except Exception:  # SIGTERM/SIGINT shut the context down mid-spin
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
