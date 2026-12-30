"""Message conversion only: no node, TF publisher, subscriptions or services."""

import math
from pathlib import Path

import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path as RosPath

from .reference import Evidence, ReferenceConfig, ReferenceError, RigidPose, finite


def load_config(path):
    values = yaml.safe_load(Path(path).read_text())
    if not isinstance(values, dict):
        raise ReferenceError("reference configuration must be a mapping")
    try:
        return ReferenceConfig(**values)
    except TypeError as exc:
        raise ReferenceError("missing or unexpected reference configuration key") from exc


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ReferenceError("malformed ROS stamp")
    value = stamp.sec * 1_000_000_000 + stamp.nanosec
    if value <= 0:
        raise ReferenceError("zero ROS stamp")
    return value


def rigid(position, orientation):
    return RigidPose((position.x, position.y, position.z),
                     (orientation.x, orientation.y, orientation.z, orientation.w))


def observe_odometry(session, odom, transform, *, receipt_ns, localization_epoch,
                     ros_ns, monotonic_ns):
    """Supply the exact-stamp odom->base_link TF; never latest TF or truth.

    Conversion failures invalidate an existing reference just like core validation
    failures. The upstream canonical converter owns covariance modelling; here
    only nonfinite covariance is rejected, with no physical accuracy threshold.
    """
    try:
        if not isinstance(odom, Odometry) or not isinstance(transform, TransformStamped):
            raise ReferenceError("missing or incorrect odometry/TF message type")
        finite(tuple(odom.pose.covariance) + tuple(odom.twist.covariance))
        v, w = odom.twist.twist.linear, odom.twist.twist.angular
        evidence = Evidence(stamp_ns(odom.header.stamp), receipt_ns, localization_epoch,
                            odom.header.frame_id, odom.child_frame_id,
                            rigid(odom.pose.pose.position, odom.pose.pose.orientation),
                            (v.x, v.y, v.z), (w.x, w.y, w.z),
                            stamp_ns(transform.header.stamp), transform.header.frame_id,
                            transform.child_frame_id,
                            rigid(transform.transform.translation, transform.transform.rotation))
    except (ValueError, TypeError, OverflowError) as exc:
        session.invalidate(str(exc))
        raise ReferenceError(str(exc)) from exc
    session.observe(evidence, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
    return evidence


def to_ros_path(session, path, *, ros_ns, monotonic_ns):
    session.validate_path(path, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
    result = RosPath()
    result.header.frame_id = path.reference.frame
    # Static geometry carries its original capture stamp, not per-pose timing.
    result.header.stamp.sec, result.header.stamp.nanosec = divmod(
        path.reference.stamp_ns, 1_000_000_000)
    for point in path.odom_points:
        pose = PoseStamped()
        pose.header.frame_id = result.header.frame_id
        pose.header.stamp.sec = result.header.stamp.sec
        pose.header.stamp.nanosec = result.header.stamp.nanosec
        pose.pose.position.x, pose.pose.position.y = float(point.x), float(point.y)
        pose.pose.orientation.z = math.sin(point.yaw / 2)
        pose.pose.orientation.w = math.cos(point.yaw / 2)
        result.poses.append(pose)
    return result
