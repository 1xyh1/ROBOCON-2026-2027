"""Causal smoothing and jump rejection for relative lidar poses."""

from math import acos, expm1, isfinite, radians

import numpy as np


class PoseFilter:
    def __init__(self, *, tau_s, max_linear_speed_mps, max_angular_speed_rps,
                 position_margin_m, angle_margin_deg):
        limits = (tau_s, max_linear_speed_mps, max_angular_speed_rps,
                  position_margin_m, angle_margin_deg)
        if not all(isfinite(value) and value >= 0.0 for value in limits):
            raise ValueError("Pose filter settings must be finite and nonnegative")
        self.tau_s = tau_s
        self.max_linear_speed = max_linear_speed_mps
        self.max_angular_speed = max_angular_speed_rps
        self.position_margin = position_margin_m
        self.angle_margin = radians(angle_margin_deg)
        self.last_stamp = None
        self.last_position = self.last_orientation = None
        self.filtered_position = self.filtered_orientation = None

    def update(self, stamp_ns, position, orientation):
        position = np.asarray(position, dtype=float)
        orientation = np.asarray(orientation, dtype=float)
        if self.last_stamp is None:
            self.filtered_position = position
            self.filtered_orientation = orientation
        else:
            dt = (stamp_ns - self.last_stamp) * 1e-9
            if dt <= 0:
                return None
            # Rejected samples must not relax the gate indefinitely.
            gate_dt = min(dt, 0.15)
            distance = np.linalg.norm(position - self.last_position)
            alignment = abs(float(np.dot(orientation, self.last_orientation)))
            angle = 2.0 * acos(min(alignment, 1.0))
            if (distance > self.position_margin + gate_dt * self.max_linear_speed or
                    angle > self.angle_margin + gate_dt * self.max_angular_speed):
                return None

            alpha = -expm1(-dt / self.tau_s) if self.tau_s else 1.0
            self.filtered_position = self.filtered_position + alpha * (position - self.filtered_position)
            # q and -q describe the same rotation. Blend on the shorter arc.
            if np.dot(orientation, self.filtered_orientation) < 0.0:
                orientation = -orientation
            blended = self.filtered_orientation + alpha * (orientation - self.filtered_orientation)
            self.filtered_orientation = blended / np.linalg.norm(blended)

        self.last_stamp = stamp_ns
        self.last_position = position
        self.last_orientation = orientation
        return self.filtered_position, self.filtered_orientation
