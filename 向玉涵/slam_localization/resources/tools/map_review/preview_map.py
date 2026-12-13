"""Publish saved map data for an offline RViz session."""

import argparse
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from map_data import load_map, load_xyz


def path_message(header, positions, rotations=None):
    path = PathMsg(header=header)
    for i, xyz in enumerate(positions.tolist()):
        pose = PoseStamped(header=header)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = xyz
        if rotations is None:
            pose.pose.orientation.w = 1.0
        else:
            (pose.pose.orientation.x, pose.pose.orientation.y,
             pose.pose.orientation.z, pose.pose.orientation.w) = rotations[i].tolist()
        path.poses.append(pose)
    return path


def marks_message(header, saved):
    def marker(ns, kind, color):
        mark = Marker(header=header, ns=ns, type=kind, action=Marker.ADD)
        mark.pose.orientation.w = 1.0
        mark.color.r, mark.color.g, mark.color.b, mark.color.a = color
        return mark

    def point(xyz):
        x, y, z = xyz.tolist()
        return Point(x=x, y=y, z=z)

    markers = []
    if saved.loop_pairs:
        edges = marker("accepted_loop_pairs", Marker.LINE_LIST, (0.5, 0.71, 1.0, 0.8))
        edges.scale.x = 0.035
        edges.points = [point(saved.positions[index]) for pair in saved.loop_pairs for index in pair]
        markers.append(edges)
    endpoints = [("START", 0, (0.3, 1.0, 0.4, 1.0))]
    if len(saved.times) >= 2:
        span = marker("saved_keyframe_gap", Marker.LINE_LIST, (1.0, 0.22, 0.32, 1.0))
        span.scale.x = 0.06
        span.points = [point(saved.positions[i]) for i in (0, -1)]
        markers.append(span)
        endpoints.append(("END", -1, (1.0, 0.34, 0.3, 1.0)))
    for ns, index, color in endpoints:
        sphere = marker(ns, Marker.SPHERE, color)
        sphere.pose.position = point(saved.positions[index])
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.15
        markers.append(sphere)
        label = marker(ns, Marker.TEXT_VIEW_FACING, color)
        label.id = 1
        label.pose.position = point(saved.positions[index])
        label.pose.position.z += 0.35 if index == 0 else 0.65
        label.scale.z = 0.20
        label.text = ns
        markers.append(label)
    return MarkerArray(markers=markers)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    saved = load_map(parser.parse_args().directory)
    points = load_xyz(saved)
    header = Header(frame_id="map")
    messages = [
        (PointCloud2, "cloud", create_cloud_xyz32(header, points)),
        (PathMsg, "fast_lio_path", path_message(header, saved.lio_positions)),
        (PathMsg, "optimized_path", path_message(header, saved.positions, saved.rotations)),
        (MarkerArray, "loop_geometry", marks_message(header, saved)),
    ]
    rclpy.init()
    node = rclpy.create_node("saved_map_preview")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for message_type, topic, message in messages:
        node.create_publisher(message_type, f"/saved_map/{topic}", qos).publish(message)
    node.get_logger().info(f"{saved.directory}: {len(points)} points, {len(saved.times)} keyframes, "
                           f"{len(saved.loop_pairs)} accepted loop pairs")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
