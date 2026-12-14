"""Restart standalone fixed-map localization after a MID-360 clock lock."""

import json
import os
import signal
import subprocess
import sys
import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String

from robocon_core.ros_runtime import spin_node


STABLE_CLOCK_SECONDS = 1.0
MAX_STATUS_GAP_SECONDS = 0.3
LAUNCH_EXIT_SECONDS = 12.0


def packet_progress(status, received_utc_ns):
    if not (status["require_ptp"] and status["device_clock_gate"]):
        return None
    tai_ns = received_utc_ns + status["utc_offset_s"] * 10**9
    progress = []
    for name in ("lidar", "imu"):
        stream = status[name]
        stamp = stream["raw_stamp_ns"]
        packets = stream["packets"]
        receive_age = stream["receive_age_s"]
        if (stream["time_type"] != 1 or packets <= 0
                or not 0 <= receive_age <= MAX_STATUS_GAP_SECONDS):
            return None
        # Estimate age at packet ingress from the 10 Hz driver diagnostic.
        # The new driver continues to check actual ingress timestamps.
        age = (tai_ns - stamp) * 1e-9 - receive_age
        if not -0.020 <= age <= 0.200:
            return None
        progress.extend((packets, stamp))
    return progress


class LocalizationSession(Node):
    def __init__(self, command):
        super().__init__("localization_session")
        self.command = command
        self.fault = None
        self.window = None
        self.restarted_session = None
        self.exit_deadline = None
        self.create_subscription(String, "/livox/clock_packets", self.on_packet_clock, 10)
        self.create_timer(0.1, self.watch_launch, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.child = subprocess.Popen(command, start_new_session=True)

    def on_packet_clock(self, message):
        if self.exit_deadline is not None:
            return
        try:
            status = json.loads(message.data)
            session = status["session"]
            if session == self.restarted_session:
                return
            if not status["fusion_reset_required"]:
                self.window = None
                return
            fault = (session, status["epoch"])
            progress = packet_progress(status, time.time_ns())
        except (ValueError, KeyError, TypeError):
            self.window = None
            return

        if fault != self.fault:
            self.get_logger().warning(
                f"MID-360 clock locked ({status.get('last_reset_reason', 'unknown')}). "
                "Waiting for valid LiDAR and IMU packet clocks to recover."
            )
            self.fault, self.window = fault, None
        if progress is None:
            self.window = None
            return

        now = time.monotonic()
        stable_since = now
        if self.window is not None:
            previous_since, previous_at, previous_progress = self.window
            if (now - previous_at <= MAX_STATUS_GAP_SECONDS
                    and all(new > old for new, old in zip(progress, previous_progress))):
                stable_since = previous_since
        self.window = (stable_since, now, progress)
        if now - stable_since >= STABLE_CLOCK_SECONDS and self.child.poll() is None:
            self.get_logger().info("MID-360 clocks recovered. Closing the old localization session.")
            self.restarted_session = session
            self.exit_deadline = now + LAUNCH_EXIT_SECONDS
            self.child.send_signal(signal.SIGINT)

    def watch_launch(self):
        code = self.child.poll()
        if code is None:
            if self.exit_deadline is not None and time.monotonic() >= self.exit_deadline:
                raise TimeoutError("Old localization launch did not shut down")
            return
        if code != 0 or self.exit_deadline is None:
            raise SystemExit(code if code >= 0 else 128 - code)

        self.child = subprocess.Popen(self.command, start_new_session=True)
        self.fault, self.window, self.exit_deadline = None, None, None
        self.get_logger().info("Started a new localization session. Waiting for a new map anchor.")

    def destroy_node(self):
        if self.child.poll() is None:
            if self.exit_deadline is None:
                self.child.send_signal(signal.SIGINT)
                self.exit_deadline = time.monotonic() + LAUNCH_EXIT_SECONDS
            try:
                self.child.wait(timeout=max(0.0, self.exit_deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGKILL)
                self.child.wait()
        return super().destroy_node()


def supervise_localization(command):
    # Route terminal closure through the existing shutdown handler.
    previous_hangup_handler = signal.signal(
        signal.SIGHUP, lambda _signum, _frame: signal.raise_signal(signal.SIGTERM)
    )
    try:
        spin_node(lambda: LocalizationSession(command), args=[])
    finally:
        signal.signal(signal.SIGHUP, previous_hangup_handler)
    return 0


if __name__ == "__main__":
    raise SystemExit(supervise_localization(sys.argv[1:]))
