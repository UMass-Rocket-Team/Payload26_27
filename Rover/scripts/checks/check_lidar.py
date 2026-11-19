#!/usr/bin/env python3
"""One-shot acquisition readiness check; never republishes or filters a cloud."""
import signal
import sys

# Install cancellation before importing ROS, which may still be loading when
# launch is interrupted immediately after spawning the rover.
if __name__ == "__main__":
    def cancel(signum, frame):
        sys.exit(0)

    signal.signal(signal.SIGINT, cancel)
    signal.signal(signal.SIGTERM, cancel)

import argparse
import math
import struct
import time

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2, PointField


def cloud_error(message):
    if message.header.frame_id != "lidar_link":
        return f"unexpected frame {message.header.frame_id!r}"
    if message.width == 0 or message.height < 2:
        return "expected a nonempty multi-row cloud"
    if message.point_step <= 0 or message.row_step < message.width * message.point_step:
        return "invalid point/row stride"
    if len(message.data) != message.row_step * message.height:
        return "payload length does not match dimensions"
    fields = {field.name: field for field in message.fields}
    for name in ("x", "y", "z"):
        field = fields.get(name)
        if field is None or field.datatype != PointField.FLOAT32 or field.count != 1:
            return f"missing or unsupported {name} field"
        if field.offset + 4 > message.point_step:
            return f"{name} field exceeds point stride"
    endian = ">f" if message.is_bigendian else "<f"
    for row in range(message.height):
        for col in range(message.width):
            offset = row * message.row_step + col * message.point_step
            if all(math.isfinite(struct.unpack_from(endian, message.data, offset + fields[k].offset)[0])
                   for k in ("x", "y", "z")):
                return None
    return "no finite XYZ returns observed yet"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=60.0, help="Wall-time readiness deadline, seconds")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("timeout must be finite and positive")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("lidar_readiness", parameter_overrides=[Parameter("use_sim_time", value=True)])
    ready = False
    reason = "no cloud received"

    def receive(message):
        nonlocal ready, reason
        reason = cloud_error(message)
        if reason is not None:
            return
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        now = node.get_clock().now().nanoseconds
        # Broad readiness sanity check, not a latency/performance tolerance.
        if stamp <= 0 or now <= 0 or abs(now - stamp) > 5 * 10**9:
            reason = "waiting for matching simulation clock and acquisition stamp"
            return
        ready = True

    subscription = node.create_subscription(PointCloud2, "/lidar/points", receive, qos_profile_sensor_data)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not ready and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., deadline-time.monotonic())))
        if ready:
            print("PASS LiDAR acquisition: finite XYZ, lidar_link, valid layout and simulation clock", flush=True)
            return 0
        print(f"FAIL LiDAR acquisition: {reason}", flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
