"""Executable-level body odometry contract and failure checks, without Gazebo."""
import json
import math
import os
import signal
import subprocess
import time

import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy

EXECUTABLE = os.environ.get("BODY_ODOMETRY_EXECUTABLE")
pytestmark = pytest.mark.skipif(not EXECUTABLE, reason="run through rover_localization colcon test")

def rotation(a, b, c):
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return np.array([[cc*cb, cc*sb*sa-sc*ca, cc*sb*ca+sc*sa],
                     [sc*cb, sc*sb*sa+cc*ca, sc*sb*ca-cc*sa], [-sb, cb*sa, cb*ca]])

def quaternion_rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])

def stamp(message, seconds):
    message.header.stamp.sec = int(seconds)
    message.header.stamp.nanosec = round((seconds-int(seconds))*1e9)
    return message

def vector(v): return np.array([v.x, v.y, v.z])

def good(seconds):
    m = Odometry()
    m.header.frame_id, m.child_frame_id = "camera_init", "aft_mapped"
    m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = 1., 2., 3.
    m.pose.pose.orientation.y = math.sin(math.radians(25)/2)
    m.pose.pose.orientation.w = math.cos(math.radians(25)/2)
    m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = .2, -.1, .3
    m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z = .4, -.2, .6
    L = np.eye(6); L[0, 4] = .3; L[5, 1] = -.2
    m.pose.covariance = (L@L.T*.01).ravel().tolist()
    m.twist.covariance = (L.T@L*.02).ravel().tolist()
    return stamp(m, seconds)

@pytest.mark.parametrize("mount", ["identity", "translated_rotated"])
def test_executable_projection_freshness_and_tf(tmp_path, mount):
    domain = 170+os.getpid()%20
    env = {**os.environ, "ROS_DOMAIN_ID": str(domain), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    r = np.eye(3) if mount == "identity" else rotation(.3, -.4, .7)
    t = np.zeros(3) if mount == "identity" else np.array([-.2, .15, -.3])
    args = [EXECUTABLE, "--ros-args", "-p", "use_sim_time:=true", "-p",
            "imu_to_base_translation:="+json.dumps(t.tolist()), "-p",
            "imu_to_base_rotation:="+json.dumps(r.ravel().tolist())]
    ctx = Context(); rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node("odometry_contract_test", context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    pub = node.create_publisher(Odometry, "/localization/imu_odometry", 10)
    clocks = node.create_publisher(Clock, "/clock", 10)
    outputs, transforms, static = [], [], []
    node.create_subscription(Odometry, "/odom", outputs.append, 100)
    node.create_subscription(TFMessage, "/tf", lambda m: transforms.extend(m.transforms), 100)
    node.create_subscription(TFMessage, "/tf_static", lambda m: static.extend(m.transforms),
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    logfile = (tmp_path/"converter.log").open("w")
    process = subprocess.Popen(args, env=env, stdout=logfile, stderr=subprocess.STDOUT)
    now = 10.
    def drive(seconds=.2):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            clock = Clock(); clock.clock.sec = int(now); clock.clock.nanosec = round((now-int(now))*1e9)
            clocks.publish(clock)
            executor.spin_once(timeout_sec=.01)
            assert process.poll() is None, (tmp_path/"converter.log").read_text()
    def until(condition, timeout=10):
        end = time.monotonic()+timeout
        while not condition():
            assert time.monotonic()<end, (len(outputs), len(transforms), (tmp_path/"converter.log").read_text())
            drive(.02)
    try:
        until(lambda: pub.get_subscription_count()>0 and clocks.get_subscription_count()>0 and static)
        drive(.1)
        original = good(now); pub.publish(original)
        until(lambda: len(outputs)==1 and len(transforms)==1)
        actual = outputs[-1]
        assert (actual.header.frame_id, actual.child_frame_id)==("odom", "base_link")
        assert actual.header.stamp == original.header.stamp
        assert transforms[-1].header == actual.header
        assert transforms[-1].child_frame_id == actual.child_frame_id
        assert transforms[-1].transform.rotation == actual.pose.pose.orientation
        np.testing.assert_allclose(vector(transforms[-1].transform.translation), vector(actual.pose.pose.position), atol=1e-14)
        Ri = quaternion_rotation(original.pose.pose.orientation)
        np.testing.assert_allclose(vector(actual.pose.pose.position), np.array([1, 2, 3])+Ri@t, atol=1e-12)
        np.testing.assert_allclose(quaternion_rotation(actual.pose.pose.orientation), Ri@r, atol=1e-12)
        vi = vector(original.twist.twist.linear); wi = vector(original.twist.twist.angular)
        np.testing.assert_allclose(vector(actual.twist.twist.linear), r.T@(vi+np.cross(wi, t)), atol=1e-12)
        np.testing.assert_allclose(vector(actual.twist.twist.angular), r.T@wi, atol=1e-12)
        Jp = np.eye(6); Jp[:3, 3:] = -skew(Ri@t)
        Jt = np.zeros((6, 6)); Jt[:3, :3] = r.T; Jt[:3, 3:] = -r.T@skew(t); Jt[3:, 3:] = r.T
        np.testing.assert_allclose(np.array(actual.pose.covariance).reshape(6, 6), Jp@np.array(original.pose.covariance).reshape(6, 6)@Jp.T, atol=1e-12)
        np.testing.assert_allclose(np.array(actual.twist.covariance).reshape(6, 6), Jt@np.array(original.twist.covariance).reshape(6, 6)@Jt.T, atol=1e-12)
        assert [(v.header.frame_id, v.child_frame_id) for v in static] == [("odom", "camera_init")]
        assert len(node.get_publishers_info_by_topic("/odom"))==1
        # Duplicate and missing input must not create new odometry/TF.
        pub.publish(original); drive(.25); assert len(outputs)==len(transforms)==1
        # Every malformed/freshness case has its own increasing clock; bad inputs
        # never advance the accepted estimate stamp or publish either output.
        cases = ["frame", "child", "nan_pose", "nan_twist", "zero_quaternion", "bad_quaternion",
                 "missing_cov", "nan_cov", "asymmetric_cov", "indefinite_cov", "stale", "future", "regression"]
        now = 20.
        for case in cases:
            now += .1; drive(.05); m = good(now)
            if case == "frame": m.header.frame_id = "wrong"
            if case == "child": m.child_frame_id = "base_link"
            if case == "nan_pose": m.pose.pose.position.z = float("nan")
            if case == "nan_twist": m.twist.twist.angular.z = float("nan")
            if case == "zero_quaternion": m.pose.pose.orientation.w = m.pose.pose.orientation.y = 0.
            if case == "bad_quaternion": m.pose.pose.orientation.w = 2.
            if case == "missing_cov": m.twist.covariance = [0.]*36
            if case == "nan_cov": m.pose.covariance[0] = float("nan")
            if case == "asymmetric_cov": m.pose.covariance[1] = .5
            if case == "indefinite_cov": m.twist.covariance[0] = -1.
            if case == "stale": stamp(m, now-.6)
            if case == "future": stamp(m, now+1.)
            if case == "regression": stamp(m, 9.)
            pub.publish(m); drive(.1)
            assert len(outputs)==len(transforms)==1, case
        now += .2; drive(.1); pub.publish(good(now))
        until(lambda: len(outputs)==len(transforms)==2)
        drive(.3); assert len(outputs)==len(transforms)==2
        # A clock rewind cannot silently establish a new epoch; full restart is required.
        # The reset can occur while input is stopped and recover past the old
        # timestamp before input resumes. Checking time only in receive misses it.
        now = 5.; drive(.2)
        now = 30.; drive(.1); pub.publish(good(now)); drive(.15)
        assert len(outputs)==len(transforms)==2
    finally:
        process.send_signal(signal.SIGINT)
        try: code = process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait(); raise AssertionError("converter did not shut down")
        logfile.close(); executor.shutdown(); node.destroy_node(); rclpy.shutdown(context=ctx)
    assert code == 0

@pytest.mark.parametrize("config", [[], ["imu_to_base_rotation:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,-1.0]"],
                                      ["max_age:=-1.0"], ["base_frame:=camera_init"]])
def test_invalid_configuration_fails_without_output(config, tmp_path):
    parameters = {"imu_to_base_translation": [0., 0., 0.], "imu_to_base_rotation": np.eye(3).ravel().tolist()}
    args = [EXECUTABLE, "--ros-args"]
    if config:
        for key, value in parameters.items(): args += ["-p", key+":="+json.dumps(value)]
    for value in config: args += ["-p", value]
    result = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=10)
    (tmp_path/"invalid.log").write_text(result.stdout)
    assert result.returncode == 1, result.stdout
