#!/usr/bin/env python3
"""将 p3d 真值位姿(/ground_truth_pose) 广播为 tf odom->base_footprint。

用法: python3 ground_truth_tf.py
用途: diff_drive 插件的 odom tf 在仿真中会因轮子打滑积分而漂移,
此处用 gazebo 真值提供与物理一致的"完美里程计"(仿真标准做法)。
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GroundTruthTf(Node):

    def __init__(self):
        super().__init__('ground_truth_tf')
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/ground_truth_pose',
                                 self.on_ground_truth, qos_profile_sensor_data)

    def on_ground_truth(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if msg.header.frame_id not in ('world', 'map'):
            return
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        if abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > 0.01:
            return
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'

        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = GroundTruthTf()
    try:
        rclpy.spin(node)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
