"""Observe the standard odometry and map pose during a ROS 2 verification run."""

import argparse
from collections import defaultdict
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def stamp(msg):
    s = msg.header.stamp
    return s.sec * 10**9 + s.nanosec


def xyz(value):
    return np.array([value.x, value.y, value.z])


def apply_tf(transform, point):
    rotation = transform.rotation
    vector = xyz(rotation)
    return point + xyz(transform.translation) + 2 * np.cross(
        vector, np.cross(vector, point) + rotation.w * point
    )


def stop(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=13)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=65)
    parser.add_argument("--lidar-domain", type=int)
    parser.add_argument("--example", type=Path)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    args.output.mkdir()
    command = args.command[1:] if args.command[0] == "--" else args.command
    rclpy.init(args=[])
    node = rclpy.create_node("verify_localization_topics")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    alias = {}
    legacy = {}
    poses = {}
    edges = defaultdict(list)
    image_headers = []
    publishers = {}

    def on_tf(msg):
        for frame in msg.transforms:
            if frame.header.frame_id == "map" and frame.child_frame_id == "odom":
                edges[stamp(frame)].append(frame.transform)

    node.create_subscription(Odometry, "/Odometry", lambda m: legacy.update({stamp(m): m}), qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", lambda m: alias.update({stamp(m): m}), 10)
    node.create_subscription(PoseStamped, "/localization/pose", lambda m: poses.update({stamp(m): m}), 10)
    node.create_subscription(TFMessage, "/tf", on_tf, qos_profile_sensor_data)

    source_executor = None
    if args.lidar_domain is not None:
        # Subscribe to the running LiDAR driver from the test ROS domain through
        # a read-only participant. The copy is published only inside the test.
        source_context = Context()
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        rclpy.init(args=[], context=source_context, domain_id=args.lidar_domain)
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        source_node = rclpy.create_node("observe_raw_mid360", context=source_context)
        source_executor = SingleThreadedExecutor(context=source_context)
        source_executor.add_node(source_node)
        feeds = (
            (CustomMsg, "/livox/lidar", qos_profile_sensor_data),
            (Imu, "/livox/imu", qos_profile_sensor_data),
            (String, "/livox/clock_packets", 10),
            (String, "/livox/clock_device", 10),
        )
        for kind, topic, qos in feeds:
            relay = node.create_publisher(kind, topic, qos)
            source_node.create_subscription(kind, topic, relay.publish, qos, raw=True)
        from sensor_msgs.msg import Image
        node.create_subscription(Image, "/fusion/input/color_rect",
                                 lambda msg: image_headers.append((msg.width, msg.height, stamp(msg))), 10)

    example_process = None
    child = None
    try:
        if args.example:
            with (args.output / "subscription-example.log").open("w") as log:
                example_process = subprocess.Popen(
                    ["python3", "-B", str(args.example), "--ros-args", "-p", "use_sim_time:=true"],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
        with (args.output / "pipeline.log").open("w") as log:
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + args.seconds
            while child.poll() is None and time.monotonic() < deadline:
                if source_executor is not None:
                    source_executor.spin_once(timeout_sec=0.002)
                executor.spin_once(timeout_sec=0.005 if source_executor else 0.05)
                if poses and not publishers:
                    publishers = {name: node.count_publishers(name)
                                  for name in ("/odom", "/Odometry", "/localization/pose", "/tf")}
        if source_executor is None and child.poll() is None:
            raise TimeoutError("Pure LiDAR replay did not finish")
    finally:
        if source_executor is not None:
            source_executor.shutdown()
            source_node.destroy_node()
            rclpy.try_shutdown(context=source_context)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        if child is not None:
            stop(child)
        if example_process is not None:
            stop(example_process)

    shared = set(legacy) & set(alias)
    mismatches = sum(legacy[t] != alias[t] for t in shared)
    pose_errors = []
    for t, message in poses.items():
        if t not in alias or t not in edges:
            continue
        odom = xyz(alias[t].pose.pose.position)
        actual = xyz(message.pose.position)
        pose_errors.append(min(np.linalg.norm(apply_tf(tf, odom) - actual) for tf in edges[t]))
    report = {
        "exit": child.returncode,
        "graph_publishers": publishers,
        "odom_samples": len(alias),
        "legacy_samples": len(legacy),
        "odom_equal_samples": len(shared) - mismatches,
        "odom_message_mismatches": mismatches,
        "odom_frames": sorted({(m.header.frame_id, m.child_frame_id) for m in alias.values()}),
        "map_pose_frames": sorted({m.header.frame_id for m in poses.values()}),
        "map_pose_samples": len(poses),
        "map_tf_samples": sum(map(len, edges.values())),
        "map_pose_tf_comparison_count": len(pose_errors),
        "max_map_pose_tf_error_m": float(max(pose_errors)) if pose_errors else None,
        "rectified_color_count": len(image_headers),
        "rectified_sizes": sorted({(w, h) for w, h, _ in image_headers}),
        "first_odom_stamp_ns": min(alias) if alias else None,
        "last_odom_stamp_ns": max(alias) if alias else None,
        "first_map_pose_stamp_ns": min(poses) if poses else None,
        "last_map_pose_stamp_ns": max(poses) if poses else None,
    }
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2), flush=True)
    assert child.returncode == 0
    assert len(shared) >= 25 and mismatches == 0
    assert report["odom_frames"] == [("odom", "mid360_imu")]
    assert report["map_pose_frames"] == ["map"] and len(pose_errors) >= 5 and max(pose_errors) < 0.001
    if args.lidar_domain is not None:
        assert report["rectified_sizes"] == [(1920, 1080)] and len(image_headers) >= 30


if __name__ == "__main__":
    main()
