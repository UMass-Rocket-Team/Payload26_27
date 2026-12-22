"""Real installed Jazzy message serialization; no DDS, actions or drivetrain."""

from pathlib import Path
import math

import pytest
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.serialization import deserialize_message, serialize_message

from rover_navigation.reference import Pose2, ReferenceError, ReferenceSession
from rover_navigation.reference_ros import load_config, observe_odometry, stamp_ns, to_ros_path


CONFIG = Path(__file__).resolve().parents[2] / 'config/navigation/reference.yaml'
BASE = 10_000_000_000


def messages(t, yaw=math.pi/2):
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
    odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(t, 1_000_000_000)
    odom.pose.pose.position.x, odom.pose.pose.position.y = 4.0, -2.0
    odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    tf = TransformStamped()
    tf.header = odom.header
    tf.child_frame_id = odom.child_frame_id
    tf.transform.translation.x, tf.transform.translation.y = 4.0, -2.0
    tf.transform.rotation = odom.pose.pose.orientation
    return odom, tf


def observe(session, t, odom=None, tf=None):
    if odom is None:
        odom, tf = messages(t)
    observe_odometry(session, odom, tf, receipt_ns=t, localization_epoch='localization-1',
                     ros_ns=t, monotonic_ns=t)


def started():
    session = ReferenceSession(load_config(CONFIG))
    for dt in (0, 100_000_000, 200_000_000):
        observe(session, BASE + dt)
    t = BASE + 200_000_000
    ref = session.start('ros-message-fixture', ros_ns=t, monotonic_ns=t)
    return session, ref, t


def test_jazzy_path_serialization_exact_frames_stamps_and_normalized_yaw():
    session, ref, t = started()
    source = [Pose2(0, 0, 0), Pose2(1, 0, 0), Pose2(1, 1, math.pi)]
    path = session.bind_path(source, ros_ns=t, monotonic_ns=t)
    # Mutating the supplied list cannot mutate either immutable reference path.
    source.clear()
    message = to_ros_path(session, path, ros_ns=t, monotonic_ns=t)
    result = deserialize_message(serialize_message(message), RosPath)
    assert result.header.frame_id == 'odom'
    assert stamp_ns(result.header.stamp) == ref.stamp_ns
    assert len(result.poses) == 3
    for pose, expected in zip(result.poses, [(4.0, -2.0), (4.0, -1.0), (3.0, -1.0)]):
        assert (pose.pose.position.x, pose.pose.position.y) == pytest.approx(expected, abs=1e-12)
    for pose, point in zip(result.poses, path.odom_points):
        assert pose.header == result.header
        assert pose.pose.position.z == 0
        q = pose.pose.orientation
        assert math.hypot(q.x, q.y, q.z, q.w) == pytest.approx(1, abs=1e-15)
        assert math.sin(2*math.atan2(q.z, q.w)) == pytest.approx(math.sin(point.yaw), abs=1e-12)


@pytest.mark.parametrize('kind', ['zero_stamp', 'malformed_stamp', 'nan_covariance',
                                 'frame', 'tf_time', 'tf_position', 'velocity', 'missing_tf'])
def test_ros_invalid_messages_revoke_existing_reference(kind):
    session, _, t = started()
    t += 100_000_000
    odom, tf = messages(t)
    if kind == 'zero_stamp':
        odom.header.stamp.sec, odom.header.stamp.nanosec = 0, 0
    elif kind == 'malformed_stamp':
        odom.header.stamp.nanosec = 1_000_000_000
    elif kind == 'nan_covariance':
        odom.pose.covariance[0] = float('nan')
    elif kind == 'frame':
        odom.child_frame_id = 'imu_link'
    elif kind == 'tf_time':
        tf.header.stamp.sec -= 1
        # ROS messages use reference assignment; give odom a separate header.
        odom = deserialize_message(serialize_message(messages(t)[0]), Odometry)
    elif kind == 'tf_position':
        tf.transform.translation.x += 0.01
    elif kind == 'velocity':
        odom.twist.twist.angular.x = float('inf')
    elif kind == 'missing_tf':
        tf = None
    with pytest.raises(ReferenceError):
        observe(session, t, odom, tf)
    with pytest.raises(ReferenceError):
        session.current(ros_ns=t, monotonic_ns=t)


def test_old_path_cannot_be_exported_after_invalidation():
    session, _, t = started()
    path = session.bind_path([Pose2(0, 0, 0)], ros_ns=t, monotonic_ns=t)
    session.invalidate('reset')
    with pytest.raises(ReferenceError):
        to_ros_path(session, path, ros_ns=t, monotonic_ns=t)


@pytest.mark.parametrize('text', ['[]', 'odom_frame: odom', 'unexpected: 1'])
def test_config_rejects_nonmapping_missing_or_extra_keys(tmp_path, text):
    path = tmp_path / 'config.yaml'
    path.write_text(text)
    with pytest.raises(ReferenceError):
        load_config(path)
