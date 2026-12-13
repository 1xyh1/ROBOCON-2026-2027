"""Subscribe to local odometry and fixed-map pose in the launch's ROS domain."""

from math import atan2, degrees

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time

from robocon_core.ros_runtime import spin_node


def coordinates(pose):
    p = pose.position
    q = pose.orientation
    yaw = atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return f"x={p.x:.3f} m y={p.y:.3f} m z={p.z:.3f} m yaw={degrees(yaw):.1f}°"


class LocalizationSubscriber(Node):
    def __init__(self):
        super().__init__("localization_subscriber_example")
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(PoseStamped, "/localization/pose", self.on_map_pose, 10)

    def on_odom(self, message):
        frames = f"{message.header.frame_id} → {message.child_frame_id}"
        self.get_logger().info(f"{frames}: {coordinates(message.pose.pose)}", throttle_duration_sec=1.0)

    def on_map_pose(self, message):
        age_s = (self.get_clock().now() - Time.from_msg(message.header.stamp)).nanoseconds * 1e-9
        if -0.02 <= age_s <= 0.75:
            self.get_logger().info(
                f"{message.header.frame_id} → mid360_imu: {coordinates(message.pose)}",
                throttle_duration_sec=1.0,
            )


if __name__ == "__main__":
    spin_node(LocalizationSubscriber)
