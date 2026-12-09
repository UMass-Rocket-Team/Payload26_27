#!/usr/bin/env python3
"""One-shot sensor/TF or odometry startup check; never publishes motion."""
import signal
import sys

if __name__ == "__main__":
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

import argparse
import importlib.util
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from tf2_ros import Buffer, TransformListener


def _load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(name+".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


imu_error = _load("check_imu").imu_error
cloud_error = _load("check_lidar").cloud_error


def pose_error(message, canonical=False):
    frames = ("odom", "base_link") if canonical else ("camera_init", "aft_mapped")
    if (message.header.frame_id, message.child_frame_id) != frames:
        return "unexpected odometry frames"
    p, q = message.pose.pose.position, message.pose.pose.orientation
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
        return "non-finite pose"
    if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > 1e-5:
        return "quaternion is not normalized"
    if canonical:
        v, w = message.twist.twist.linear, message.twist.twist.angular
        if not all(math.isfinite(x) for x in (v.x, v.y, v.z, w.x, w.y, w.z)):
            return "non-finite canonical twist"
        for values in (message.pose.covariance, message.twist.covariance):
            matrix = np.asarray(values).reshape(6, 6)
            scale = np.max(np.abs(matrix))
            if not np.isfinite(matrix).all() or scale == 0:
                return "missing or non-finite canonical covariance"
            if np.max(np.abs(matrix-matrix.T)) > 1e-8*scale:
                return "asymmetric canonical covariance"
            if np.linalg.eigvalsh(matrix/scale).min() < -1e-10:
                return "indefinite canonical covariance"
    return None


class Stream:
    """Current valid acquisition, with separate ROS-time and wall-time freshness."""
    def __init__(self):
        self.stamp = None
        self.wall = None
        self.count = 0
        self.reason = "no valid messages"

    def receive(self, stamp, error, wall):
        if error or stamp <= 0 or (self.stamp is not None and stamp <= self.stamp):
            self.count = 0
            self.reason = error or "nonpositive or nonincreasing acquisition stamp"
        else:
            self.count += 1
            self.reason = ""
        self.stamp, self.wall = stamp, wall

    def ready(self, now, wall, samples, max_age):
        if self.count < samples:
            return False
        if now <= 0 or abs(now-self.stamp) > max_age*1e9:
            self.reason = "acquisition does not match the current ROS clock"
            self.count = 0
            return False
        if wall-self.wall > max_age:
            self.reason = "no recent message in wall time (sensor stopped or simulation paused)"
            self.count = 0
            return False
        return True


def transform_error(transform, expected):
    t, q = transform.translation, transform.rotation
    if not all(math.isfinite(v) for v in (t.x, t.y, t.z, q.x, q.y, q.z, q.w)):
        return "non-finite sensor TF"
    if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > 1e-5:
        return "sensor TF quaternion is not normalized"
    if expected is None:
        return None
    # Unit-quaternion rotation, in the same row-major convention as calibration.py.
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
    if not np.allclose([t.x, t.y, t.z], expected["mapping.extrinsic_T"], atol=1e-6, rtol=0):
        return "live TF translation differs from the configured model"
    if not np.allclose(rotation, expected["mapping.extrinsic_R"], atol=1e-6, rtol=0):
        return "live TF rotation differs from the configured model"
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("sensors", "estimate"), default="estimate")
    parser.add_argument("--use-sim-time", choices=("true", "false"), default="true")
    parser.add_argument("--imu-topic", default="/imu/data")
    parser.add_argument("--lidar-topic", default="/lidar/points")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--odometry-mode", choices=("canonical", "native"), default="canonical")
    parser.add_argument("--timeout", type=float, default=60)
    parser.add_argument("--max-age", type=float, default=.5)
    parser.add_argument("--samples", type=int, default=8)
    parser.add_argument("--expected-extrinsics", type=json.loads)
    parser.add_argument("--expected-body-transform", type=json.loads)
    args = parser.parse_args()
    if any(not math.isfinite(v) or v <= 0 for v in (args.timeout, args.max_age)) or args.samples < 2:
        parser.error("positive finite timeouts/freshness and at least two samples required")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("localization_startup_check", parameter_overrides=[
        Parameter("use_sim_time", value=args.use_sim_time == "true")])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    streams = {"imu": Stream(), "cloud": Stream()}
    last_odometry = []
    if args.phase == "estimate":
        streams["odom"] = Stream()

    def receiver(name, validate):
        def callback(message):
            stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
            streams[name].receive(stamp, validate(message), time.monotonic())
            if name == "odom":
                last_odometry[:] = [message]
        return callback

    node.create_subscription(Imu, args.imu_topic, receiver("imu", imu_error), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, args.lidar_topic, receiver("cloud", cloud_error), qos_profile_sensor_data)
    if "odom" in streams:
        node.create_subscription(Odometry, args.odom_topic,
                                 receiver("odom", lambda m: pose_error(m, args.odometry_mode == "canonical")),
                                 qos_profile_sensor_data)
    deadline = time.monotonic()+args.timeout
    tf_reason = "waiting for imu_link <- lidar_link TF"
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.025, max(0, deadline-time.monotonic())))
            try:
                transform = buffer.lookup_transform("imu_link", "lidar_link", Time()).transform
                tf_reason = transform_error(transform, args.expected_extrinsics)
                if tf_reason is None:
                    body = buffer.lookup_transform("imu_link", "base_link", Time()).transform
                    expected = args.expected_body_transform
                    expected = ({"mapping.extrinsic_T": expected["imu_to_base_translation"],
                                 "mapping.extrinsic_R": expected["imu_to_base_rotation"]}
                                if expected is not None else None)
                    tf_reason = transform_error(body, expected)
                if (tf_reason is None and args.phase == "estimate" and
                        args.odometry_mode == "canonical" and last_odometry):
                    message = last_odometry[-1]
                    body = buffer.lookup_transform("odom", "base_link", Time.from_msg(message.header.stamp)).transform
                    tf_reason = transform_error(body, None)
                    p, q = message.pose.pose.position, message.pose.pose.orientation
                    if tf_reason is None and not np.allclose(
                            [body.translation.x, body.translation.y, body.translation.z],
                            [p.x, p.y, p.z], atol=1e-6, rtol=0):
                        tf_reason = "canonical odometry and TF position differ"
                    tq = np.array([body.rotation.x, body.rotation.y, body.rotation.z, body.rotation.w])
                    mq = np.array([q.x, q.y, q.z, q.w])
                    if tf_reason is None and min(np.linalg.norm(tq-mq), np.linalg.norm(tq+mq)) > 1e-6:
                        tf_reason = "canonical odometry and TF orientation differ"
            except Exception as exc:
                tf_reason = f"waiting for sensor TF: {exc}"
            now, wall = node.get_clock().now().nanoseconds, time.monotonic()
            healthy = [s.ready(now, wall, args.samples, args.max_age) for s in streams.values()]
            if all(healthy) and tf_reason is None:
                print("PASS localization "+args.phase+": "+json.dumps({
                    "counts": {k: s.count for k, s in streams.items()},
                    "acquisition_ns": {k: s.stamp for k, s in streams.items()},
                    "ros_now_ns": now, "max_age_s": args.max_age,
                    "meaning": "one-shot startup observation; not accuracy, complete ingestion or continuous health assurance"}), flush=True)
                return 0
        print("FAIL localization "+args.phase+": "+json.dumps({
            "streams": {k: {"count": s.count, "reason": s.reason} for k, s in streams.items()},
            "tf": tf_reason, "meaning": "localization unavailable"}), flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
