#!/usr/bin/env python3
"""One-shot IMU acquisition readiness check for the simulated sensor."""
import signal
import sys

if __name__ == "__main__":
    def cancel(signum, frame):
        sys.exit(0)

    signal.signal(signal.SIGINT, cancel)
    signal.signal(signal.SIGTERM, cancel)

import argparse
import math
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu


def imu_error(message):
    if message.header.frame_id != "imu_link":
        return f"unexpected frame {message.header.frame_id!r}"
    orientation = message.orientation
    quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
    if not all(math.isfinite(value) for value in quaternion):
        return "orientation contains non-finite values"
    norm = math.sqrt(sum(value * value for value in quaternion))
    if not 0.9 <= norm <= 1.1:
        return "orientation quaternion is not normalized"
    vectors = (
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z,
        message.linear_acceleration.x, message.linear_acceleration.y,
        message.linear_acceleration.z,
    )
    if not all(math.isfinite(value) for value in vectors):
        return "angular velocity or linear acceleration contains non-finite values"
    covariances = (
        *message.orientation_covariance,
        *message.angular_velocity_covariance,
        *message.linear_acceleration_covariance,
    )
    if not all(math.isfinite(value) for value in covariances):
        return "measurement covariance contains non-finite values"
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=60.0, help="Wall-time readiness deadline, seconds")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("timeout must be finite and positive")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("imu_readiness", parameter_overrides=[Parameter("use_sim_time", value=True)])
    ready = False
    reason = "no IMU message received"

    def receive(message):
        nonlocal ready, reason
        reason = imu_error(message)
        if reason is not None:
            return
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        now = node.get_clock().now().nanoseconds
        if stamp <= 0 or now <= 0 or abs(now - stamp) > 5 * 10**9:
            reason = "waiting for matching simulation clock and acquisition stamp"
            return
        ready = True

    node.create_subscription(Imu, "/imu/data", receive, qos_profile_sensor_data)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not ready and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., deadline - time.monotonic())))
        if ready:
            print("PASS IMU acquisition: finite measurements, imu_link, valid simulation clock", flush=True)
            return 0
        print(f"FAIL IMU acquisition: {reason}", flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
