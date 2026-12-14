"""Geometry and velocity calculation for map-free translational motion."""

from math import cos, sin

import numpy as np


def rotation_from_rpy(roll, pitch, yaw):
    sr, cr = sin(roll), cos(roll)
    sp, cp = sin(pitch), cos(pitch)
    sy, cy = sin(yaw), cos(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def rotation_from_quaternion(quaternion):
    length = np.linalg.norm(quaternion)
    if not np.isfinite(length) or length < 1e-8:
        return None
    x, y, z, w = np.asarray(quaternion) / length
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def base_in_start(position_xy, start_from_imu, base_from_imu, imu_in_base):
    start_from_base = start_from_imu @ base_from_imu.T
    center = position_xy - (start_from_base @ imu_in_base)[:2]
    forward = start_from_base[:2, 0]
    length = np.linalg.norm(forward)
    if length < 1e-6:
        return None
    fx, fy = forward / length
    return center, np.array([[fx, -fy], [fy, fx]])


def plan_translation(goal_in_base, points_xy, *, radius, lookahead, tolerance, max_speed):
    distance = np.linalg.norm(goal_in_base)
    if distance <= tolerance:
        return "arrived", (0.0, 0.0)

    direction = goal_in_base / distance
    # Distance from each obstacle to the segment swept by the chassis center.
    along = np.clip(points_xy @ direction, 0.0, min(distance, lookahead))
    delta = points_xy - along[:, None] * direction
    if np.any(np.einsum("ij,ij->i", delta, delta) <= radius**2):
        return "obstacle", (0.0, 0.0)

    speed = min(max_speed, 0.8 * distance)
    return "moving", direction * speed
