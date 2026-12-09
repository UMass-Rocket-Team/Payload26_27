"""Derive Point-LIO's fixed extrinsics from the expanded rover URDF."""

from math import cos, sin
from xml.etree import ElementTree as ET

import numpy as np


def _base_to_sensor(joints, sensor):
    transform = np.eye(4)
    link = sensor
    visited = set()
    while link != "base_link":
        joint = joints.get(link)
        if link in visited or joint is None or joint.get("type") != "fixed":
            raise ValueError(f"Expected a fixed joint chain from base_link to {sensor} at {link}")
        visited.add(link)
        origin = joint.find("origin")
        xyz = origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
        rpy = origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
        translation = np.array([float(value) for value in xyz.split()])
        roll, pitch, yaw = map(float, rpy.split())
        if translation.shape != (3,) or not np.isfinite([*translation, roll, pitch, yaw]).all():
            raise ValueError(f"Invalid origin on {joint.get('name')}")
        cr, sr = cos(roll), sin(roll)
        cp, sp = cos(pitch), sin(pitch)
        cy, sy = cos(yaw), sin(yaw)
        # URDF fixed-axis roll, pitch, yaw gives Rz(yaw) @ Ry(pitch) @ Rx(roll).
        parent_to_child = np.eye(4)
        parent_to_child[:3, :3] = [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
        parent_to_child[:3, 3] = translation
        transform = parent_to_child @ transform
        link = joint.find("parent").attrib["link"]
    return transform


def point_lio_extrinsic_parameters(robot_description):
    """Return the parameters for p_imu = R @ p_lidar + T (row-major R, meters T)."""
    robot = ET.fromstring(robot_description)
    joints = {joint.find("child").attrib["link"]: joint for joint in robot.findall("joint")}
    base_to_imu = _base_to_sensor(joints, "imu_link")
    base_to_lidar = _base_to_sensor(joints, "lidar_link")
    imu_to_lidar = np.linalg.solve(base_to_imu, base_to_lidar)
    return {
        "mapping.extrinsic_est_en": False,
        "mapping.extrinsic_T": imu_to_lidar[:3, 3].tolist(),
        "mapping.extrinsic_R": imu_to_lidar[:3, :3].ravel(order="C").tolist(),
    }


def body_odometry_parameters(robot_description):
    """Fixed I_T_B, from the same expanded URDF as estimator calibration."""
    robot = ET.fromstring(robot_description)
    joints = {joint.find("child").attrib["link"]: joint for joint in robot.findall("joint")}
    imu_to_base = np.linalg.inv(_base_to_sensor(joints, "imu_link"))
    return {"imu_to_base_translation": imu_to_base[:3, 3].tolist(),
            "imu_to_base_rotation": imu_to_base[:3, :3].ravel(order="C").tolist()}
