"""Follow one XY goal using live relative pose and body-frame point clouds."""

from math import atan2, cos, sin
from time import monotonic

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger

from .navigation import (
    base_in_start, plan_translation, rotation_from_quaternion, rotation_from_rpy,
)


START_FRAME = "mid360_start"
IMU_FRAME = "mid360_imu"
DRIVE_TOPIC = "/mecanum_drive_controller/reference_unstamped"
INPUT_TIMEOUT_S = 0.35


class GoalNavigator(Node):
    def __init__(self):
        super().__init__("mid360_goal_navigator")
        drive = self.declare_parameter("drive_enabled", False).value
        mounting = self.declare_parameter("imu_in_base_xyz_rpy", [0.0]).value
        radius = self.declare_parameter("footprint_radius_m", 0.0).value
        heights = self.declare_parameter("obstacle_z_bounds_m", [0.0]).value
        self.max_speed = self.declare_parameter("max_speed_mps", 0.12).value
        self.lookahead = self.declare_parameter("lookahead_m", 0.6).value
        self.tolerance = self.declare_parameter("goal_tolerance_m", 0.08).value
        self.goal_timeout = self.declare_parameter("goal_timeout_s", 30.0).value
        self._configure_geometry(drive, mounting, radius, heights)

        self.goal = None
        self.deadline = None
        self.epoch = None
        self.epoch_received = None
        self.pose = None
        self.cloud = None
        self.status = "waiting_for_sensors"
        self.base_pose_pub = self.create_publisher(PoseStamped, "/lidar_navigation/base_pose", 10)
        self.preview_pub = self.create_publisher(Twist, "/lidar_navigation/cmd_vel", 1)
        self.drive_pub = self.create_publisher(Twist, DRIVE_TOPIC, 1) if drive else None
        self.status_pub = self.create_publisher(String, "/lidar_navigation/status", 1)
        self.create_subscription(PoseStamped, "/localization/pose", self.on_pose, 1)
        self.create_subscription(UInt64, "/localization/odom_epoch", self.on_epoch, 1)
        self.create_subscription(PointCloud2, "/cloud_registered_body", self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(PointStamped, "/lidar_navigation/goal", self.on_goal, 1)
        self.create_service(Trigger, "/lidar_navigation/cancel", self.on_cancel)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _configure_geometry(self, drive, mounting, radius, heights):
        if drive and (len(mounting) != 6 or radius <= 0.0 or len(heights) != 2):
            raise ValueError("Set measured IMU mounting, footprint radius and obstacle height bounds for drive mode")
        mounting = [0.0] * 6 if len(mounting) == 1 else mounting
        heights = [-0.45, 0.65] if len(heights) == 1 else heights
        self.radius = radius or 0.5
        if (len(mounting) != 6 or len(heights) != 2 or
                not np.isfinite([*mounting, *heights, self.radius, self.max_speed,
                                 self.tolerance, self.lookahead, self.goal_timeout]).all() or
                not heights[0] < heights[1] or
                min(self.radius, self.max_speed, self.lookahead, self.tolerance, self.goal_timeout) <= 0.0):
            raise ValueError("Invalid chassis geometry or navigation limits")
        self.imu_in_base = np.array(mounting[:3])
        self.base_from_imu = rotation_from_rpy(*mounting[3:])
        self.height_min, self.height_max = heights

    def on_epoch(self, message):
        if message.data != self.epoch:
            if self.epoch is not None:
                self.stop("origin_reset")
            self.epoch = message.data
            self.pose = self.cloud = None
        self.epoch_received = monotonic()

    def on_pose(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        age_s = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if message.header.frame_id != START_FRAME or stamp <= 0 or not -0.02 <= age_s <= INPUT_TIMEOUT_S:
            self.pose = None
            return
        p, q = message.pose.position, message.pose.orientation
        position = np.array([p.x, p.y])
        rotation = rotation_from_quaternion((q.x, q.y, q.z, q.w))
        if rotation is None or not np.isfinite(position).all():
            self.pose = None
            return
        base = base_in_start(position, rotation, self.base_from_imu, self.imu_in_base)
        if base is None:
            self.pose = None
            return
        self.pose = (stamp, base)
        center, heading = base
        yaw = atan2(heading[1, 0], heading[0, 0])
        output = PoseStamped()
        output.header = message.header
        output.pose.position.x, output.pose.position.y = map(float, center)
        output.pose.orientation.z = sin(yaw / 2.0)
        output.pose.orientation.w = cos(yaw / 2.0)
        self.base_pose_pub.publish(output)

    def on_cloud(self, message):
        if message.header.frame_id != IMU_FRAME:
            self.cloud = None
            return
        try:
            points = point_cloud2.read_points_numpy(message, field_names=("x", "y", "z"))
        except (AssertionError, KeyError, ValueError, TypeError, IndexError):
            self.cloud = None
            return
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) < 30:
            self.cloud = None
            return
        points = points @ self.base_from_imu.T + self.imu_in_base
        in_height = (points[:, 2] >= self.height_min) & (points[:, 2] <= self.height_max)
        self.cloud = (Time.from_msg(message.header.stamp).nanoseconds, points[in_height, :2])

    def sensors_ready(self):
        if self.epoch_received is None or monotonic() - self.epoch_received > 0.6:
            return False
        if self.pose is None or self.cloud is None:
            return False
        now = self.get_clock().now().nanoseconds
        pose_stamp, cloud_stamp = self.pose[0], self.cloud[0]
        return (pose_stamp > 0 and cloud_stamp > 0 and
                abs(pose_stamp - cloud_stamp) <= 180_000_000 and
                all(-0.02 <= (now - stamp) * 1e-9 <= INPUT_TIMEOUT_S
                    for stamp in (pose_stamp, cloud_stamp)))

    def on_goal(self, message):
        point = np.array([message.point.x, message.point.y])
        if message.header.frame_id != START_FRAME or not np.isfinite(point).all():
            self.stop("invalid_goal")
        elif not self.sensors_ready():
            self.stop("stale_inputs")
        else:
            self.goal = point
            self.deadline = monotonic() + self.goal_timeout

    def on_cancel(self, _request, response):
        self.stop("cancelled")
        response.success = True
        response.message = "Goal cleared"
        return response

    def tick(self):
        if self.goal is None:
            if self.status in ("waiting_for_sensors", "ready"):
                self.status = "ready" if self.sensors_ready() else "waiting_for_sensors"
            self.publish_velocity()
        elif not self.sensors_ready():
            self.stop("stale_inputs")
        elif monotonic() >= self.deadline:
            self.stop("goal_timeout")
        else:
            center, start_from_base = self.pose[1]
            target = start_from_base.T @ (self.goal - center)
            status, velocity = plan_translation(
                target, self.cloud[1], radius=self.radius, lookahead=self.lookahead,
                tolerance=self.tolerance, max_speed=self.max_speed,
            )
            if status == "moving":
                self.status = status
                self.publish_velocity(*velocity)
            else:
                self.stop(status)
        self.status_pub.publish(String(data=self.status))

    def publish_velocity(self, x=0.0, y=0.0):
        message = Twist()
        message.linear.x, message.linear.y = float(x), float(y)
        self.preview_pub.publish(message)
        if self.drive_pub is not None:
            self.drive_pub.publish(message)

    def stop(self, status):
        self.goal = self.deadline = None
        self.status = status
        self.publish_velocity()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = GoalNavigator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_velocity()
            node.destroy_node()
        rclpy.try_shutdown()
