"""Startup health checks validate pose/data freshness without constraining pitch."""
import importlib.util
import math
from pathlib import Path

import pytest
from geometry_msgs.msg import Transform
from nav_msgs.msg import Odometry

ROVER = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("check_localization", ROVER/"scripts/checks/check_localization.py")
check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)


def test_actual_pitch_is_allowed():
    message = Odometry()
    message.header.frame_id, message.child_frame_id = "camera_init", "aft_mapped"
    message.pose.pose.orientation.y = math.sin(math.radians(25)/2)
    message.pose.pose.orientation.w = math.cos(math.radians(25)/2)
    assert check.pose_error(message) is None


@pytest.mark.parametrize("case", ["frame", "nan", "zero_quaternion"])
def test_bad_native_pose_is_unavailable(case):
    message = Odometry()
    message.header.frame_id, message.child_frame_id = "camera_init", "aft_mapped"
    message.pose.pose.orientation.w = 1
    if case == "frame": message.child_frame_id = "base_link"
    if case == "nan": message.pose.pose.position.x = float("nan")
    if case == "zero_quaternion": message.pose.pose.orientation.w = 0
    assert check.pose_error(message)


def stream():
    value = check.Stream()
    for i in range(8): value.receive(1_000_000_000+i*10_000_000, None, 10+i*.01)
    return value


def test_freshness_uses_both_clocks():
    s = stream()
    assert s.ready(1_080_000_000, 10.08, 8, .5)
    assert not s.ready(2_000_000_000, 10.08, 8, .5)
    assert not s.ready(1_080_000_000, 11, 8, .5)  # paused simulator / no new acquisition


@pytest.mark.parametrize("stamp,error", [(1_070_000_000, None), (1_000_000, None),
                                         (0, None), (1_080_000_000, "malformed")])
def test_duplicate_regressing_or_invalid_input_breaks_sequence(stamp, error):
    s = stream()
    s.receive(stamp, error, 10.08)
    assert not s.ready(stamp, 10.08, 8, .5)
    assert s.count == 0


def test_changed_mount_must_match_live_tf():
    expected = {"mapping.extrinsic_T": [.1, -.2, .3],
                "mapping.extrinsic_R": [0, -1, 0, 1, 0, 0, 0, 0, 1]}
    transform = Transform()
    transform.translation.x, transform.translation.y, transform.translation.z = .1, -.2, .3
    transform.rotation.z = math.sin(math.pi/4)
    transform.rotation.w = math.cos(math.pi/4)
    assert check.transform_error(transform, expected) is None
    transform.translation.x += .01
    assert check.transform_error(transform, expected)


@pytest.mark.parametrize("case", ["zero_quaternion", "nan"])
def test_invalid_sensor_tf_is_unavailable(case):
    transform = Transform()
    if case == "nan": transform.translation.x = float("nan")
    if case == "zero_quaternion": transform.rotation.w = 0
    assert check.transform_error(transform, None)


def test_canonical_readiness_retains_pitch_and_requires_real_covariance():
    message = Odometry()
    message.header.frame_id, message.child_frame_id = "odom", "base_link"
    message.pose.pose.orientation.y = math.sin(math.radians(35)/2)
    message.pose.pose.orientation.w = math.cos(math.radians(35)/2)
    assert check.pose_error(message, canonical=True)
    for i in range(6):
        message.pose.covariance[7*i] = .01
        message.twist.covariance[7*i] = .02
    assert check.pose_error(message, canonical=True) is None
    message.twist.covariance[0] = -1
    assert check.pose_error(message, canonical=True)
