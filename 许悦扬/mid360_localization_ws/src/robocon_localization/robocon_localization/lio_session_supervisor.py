"""Own the LIO child process and publish its assigned epoch while it lives."""
import os
from pathlib import Path
import signal
import subprocess

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robocon_interfaces.msg import TimeAlignmentStatus
from std_msgs.msg import UInt64

from robocon_core.ros_runtime import spin_node
from robocon_localization.pose_filter import PoseFilter
from robocon_localization.relative_pose import RelativePose


MAX_POSE_AGE_NS = 500_000_000
FUTURE_TOLERANCE_NS = 20_000_000


class LioSessionSupervisor(Node):
    def __init__(self):
        super().__init__('lio_session_supervisor')
        self.declare_parameter('frontend_executable', '')
        self.declare_parameter('config_file', '')
        self.declare_parameter('fast_livo2', False)
        self.declare_parameter('odom_epoch', -1)
        self.declare_parameter('publish_relative_pose', False)
        executable = Path(self.get_parameter('frontend_executable').value)
        config = Path(self.get_parameter('config_file').value)
        epoch = self.get_parameter('odom_epoch').value
        if not executable.is_absolute() or not os.access(executable, os.X_OK) or not config.is_file():
            raise ValueError('An executable frontend and existing parameter file are required')
        if type(epoch) is not int or epoch < 1:
            raise ValueError('A launch-assigned odometry epoch is required')
        self.epoch = UInt64(data=epoch)
        self.publisher = self.create_publisher(UInt64, '/localization/odom_epoch', 10)
        self.odom_publisher = self.create_publisher(Odometry, '/odom', 10)
        self.relative_pose = None
        if self.get_parameter('publish_relative_pose').value:
            self.relative_pose = RelativePose()
            self.position_decimals = self.declare_parameter('position_decimals', 3).value
            if not -1 <= self.position_decimals <= 9:
                raise ValueError('position_decimals must be -1 or between 0 and 9')
            self.pose_filter = None
            if self.declare_parameter('pose_filter_enabled', True).value:
                self.pose_filter = PoseFilter(
                    tau_s=self.declare_parameter('pose_filter_tau_s', 0.08).value,
                    max_linear_speed_mps=self.declare_parameter('max_linear_speed_mps', 0.6).value,
                    max_angular_speed_rps=self.declare_parameter('max_angular_speed_rps', 2.0).value,
                    position_margin_m=self.declare_parameter('position_jump_margin_m', 0.025).value,
                    angle_margin_deg=self.declare_parameter('angle_jump_margin_deg', 6.0).value,
                )
            self.clock_stamp_ns = None
            self.last_pose_stamp_ns = 0
            self.pose_publisher = self.create_publisher(PoseStamped, '/localization/pose', 10)
            self.create_subscription(TimeAlignmentStatus, '/time_alignment/status', self.on_clock, 10)
        self.create_subscription(Odometry, '/Odometry', self.on_odometry, qos_profile_sensor_data)
        sim_time = str(self.get_parameter('use_sim_time').value).lower()
        command = [
            str(executable), '--ros-args', '--params-file', str(config),
            '-r', '__node:=laser_mapping', '-p', 'use_sim_time:=' + sim_time,
        ]
        if self.get_parameter('fast_livo2').value:
            command.extend(['-r', '/aft_mapped_to_init:=/Odometry'])
        self.child = subprocess.Popen(command, start_new_session=True)
        self.create_timer(0.2, self._heartbeat)

    def on_clock(self, status):
        if status.sensor == 'mid360_ptp_clock':
            self.clock_stamp_ns = Time.from_msg(status.header.stamp).nanoseconds if status.valid else None

    def on_odometry(self, message):
        self.odom_publisher.publish(message)
        if self.relative_pose is None or self.clock_stamp_ns is None:
            return
        if message.child_frame_id != 'mid360_imu':
            return
        now = self.get_clock().now().nanoseconds
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if stamp <= self.last_pose_stamp_ns:
            return
        if not -FUTURE_TOLERANCE_NS <= now - self.clock_stamp_ns <= MAX_POSE_AGE_NS:
            return
        if not -FUTURE_TOLERANCE_NS <= now - stamp <= MAX_POSE_AGE_NS:
            return

        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        first_pose = self.relative_pose.origin is None
        relative = self.relative_pose.update(
            (position.x, position.y, position.z),
            (orientation.x, orientation.y, orientation.z, orientation.w),
        )
        if relative is None:
            return
        if self.pose_filter is not None:
            relative = self.pose_filter.update(stamp, *relative)
            if relative is None:
                self.get_logger().warning(
                    'Skipping an implausible MID-360 pose jump.', throttle_duration_sec=1.0,
                )
                return
        xyz, xyzw = relative
        if self.position_decimals >= 0:
            xyz = [round(float(coordinate), self.position_decimals) for coordinate in xyz]
        pose = PoseStamped()
        pose.header.stamp = message.header.stamp
        pose.header.frame_id = 'mid360_start'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, xyz)
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(
            float, xyzw,
        )
        self.pose_publisher.publish(pose)
        self.last_pose_stamp_ns = stamp
        if first_pose:
            self.get_logger().info('MID-360 startup origin initialized; publishing /localization/pose.')

    def _heartbeat(self):
        code = self.child.poll()
        if code is not None:
            raise RuntimeError(f'LIO session {self.epoch.data} ended: frontend exit {code}')
        self.publisher.publish(self.epoch)

    def destroy_node(self):
        if self.child.poll() is None:
            os.killpg(self.child.pid, signal.SIGINT)
            try:
                self.child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGTERM)
                try:
                    self.child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    os.killpg(self.child.pid, signal.SIGKILL)
                    self.child.wait()
        return super().destroy_node()


def main(args=None):
    spin_node(LioSessionSupervisor, args)
