"""Follow one XY goal using live relative pose."""

from math import atan2, cos, sin
from time import monotonic

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger

from .navigation import (
    base_in_start, plan_translation, rotation_from_quaternion, rotation_from_rpy,
)


START_FRAME = "mid360_start"
DRIVE_TOPIC = "/mecanum_drive_controller/reference_unstamped"
INPUT_TIMEOUT_S = 0.35


class GoalNavigator(Node):
    def __init__(self):
        super().__init__("mid360_goal_navigator")
        drive = self.declare_parameter("drive_enabled", False).value
        mounting = self.declare_parameter("imu_in_base_xyz_rpy", [0.0] * 6).value
        self.max_speed = self.declare_parameter("max_speed_mps", 0.12).value
        self.tolerance = self.declare_parameter("goal_tolerance_m", 0.08).value
        self.goal_timeout = self.declare_parameter("goal_timeout_s", 30.0).value
        self._configure_geometry(mounting)

        self.goal = None
        self.deadline = None
        self.epoch = None
        self.epoch_received = None
        self.pose = None
        self.status = "waiting_for_sensors"
        self.base_pose_pub = self.create_publisher(PoseStamped, "/lidar_navigation/base_pose", 10)
        self.preview_pub = self.create_publisher(Twist, "/lidar_navigation/cmd_vel", 1)
        self.drive_pub = self.create_publisher(Twist, DRIVE_TOPIC, 1) if drive else None
        self.status_pub = self.create_publisher(String, "/lidar_navigation/status", 1)
        self.create_subscription(PoseStamped, "/localization/pose", self.on_pose, 1)
        self.create_subscription(UInt64, "/localization/odom_epoch", self.on_epoch, 1)
        self.create_subscription(PointStamped, "/lidar_navigation/goal", self.on_goal, 1)
        self.create_service(Trigger, "/lidar_navigation/cancel", self.on_cancel)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _configure_geometry(self, mounting):
        limits = (self.max_speed, self.tolerance, self.goal_timeout)
        if (len(mounting) != 6 or not np.isfinite([*mounting, *limits]).all()
                or min(limits) <= 0.0):
            raise ValueError("Invalid IMU mounting or navigation limits")
        self.imu_in_base = np.array(mounting[:3])
        self.base_from_imu = rotation_from_rpy(*mounting[3:])

    def on_epoch(self, message):
        if message.data != self.epoch:
            if self.epoch is not None:
                self.stop("origin_reset")
            self.epoch = message.data
            self.pose = None
        self.epoch_received = monotonic()

    def on_pose(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.header.frame_id != START_FRAME or not self.pose_is_fresh(stamp):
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

    def pose_is_fresh(self, stamp):
        age_s = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        return stamp > 0 and -0.02 <= age_s <= INPUT_TIMEOUT_S

    def localization_ready(self):
        return (self.epoch_received is not None
                and monotonic() - self.epoch_received <= 0.6
                and self.pose is not None
                and self.pose_is_fresh(self.pose[0]))

    def on_goal(self, message):
        point = np.array([message.point.x, message.point.y])
        if message.header.frame_id != START_FRAME or not np.isfinite(point).all():
            self.stop("invalid_goal")
        elif not self.localization_ready():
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
                self.status = "ready" if self.localization_ready() else "waiting_for_sensors"
            self.publish_velocity()
        elif not self.localization_ready():
            self.stop("stale_inputs")
        elif monotonic() >= self.deadline:
            self.stop("goal_timeout")
        else:
            center, start_from_base = self.pose[1]
            target = start_from_base.T @ (self.goal - center)
            status, velocity = plan_translation(
                target, tolerance=self.tolerance, max_speed=self.max_speed,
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
