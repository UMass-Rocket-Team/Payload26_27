"""Shared authoritative sensor configuration and rover model expansion."""
import copy
import importlib.util
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import xacro
import yaml

_drive_spec = importlib.util.spec_from_file_location('rover_drivetrain_geometry', Path(__file__).with_name('drivetrain_geometry.py'))
_drive = importlib.util.module_from_spec(_drive_spec)
_drive_spec.loader.exec_module(_drive)
distributed_description = _drive.distributed_description


def drive_mappings(symmetric_drive, motor_response="off", distributed_drive="false"):
    """Reject incompatible experiments before any simulation actors are started."""
    if symmetric_drive not in ("true", "false"):
        raise ValueError("experimental_symmetric_drive must be true or false")
    if distributed_drive not in ("true", "false"):
        raise ValueError("experimental_distributed_drive must be true or false")
    if symmetric_drive == distributed_drive == "true":
        raise ValueError("Drive experiments are mutually exclusive")
    if distributed_drive == "true" and motor_response != "off":
        raise ValueError("Distributed drive requires motor response off: the response plugin only handles front joints")
    if symmetric_drive == "true" and motor_response != "off":
        raise ValueError("Symmetric drive requires motor response off: the response plugin only handles front joints")
    return {"experimental_symmetric_drive": symmetric_drive}


def controller_parameters(description, source, *, symmetric_drive, localization_odometry, distributed_drive=False):
    """Derive a launch-local profile; never change authoritative limits/defaults."""
    config = copy.deepcopy(source)
    params = config["/**/diff_drive_controller"]["ros__parameters"]
    if symmetric_drive and distributed_drive:
        raise ValueError("Drive experiments are mutually exclusive")
    if distributed_drive:
        groups = _drive.contact_groups(description)
        if groups is None:
            raise ValueError("Distributed controller requires declared model contacts")
        for side, names in groups.items():
            if len(params[side+'_wheel_names']) != 1 or params[side+'_wheel_names'][0] not in names:
                raise ValueError("Declared contacts do not contain the original side joint")
            params[side+'_wheel_names'] = names
    if symmetric_drive:
        control = ET.fromstring(description).find("ros2_control")
        commanded = {j.get("name") for j in control.findall("joint")
                     if j.find("command_interface[@name='velocity']") is not None}
        selected = []
        for side in ("left", "right"):
            key = side + "_wheel_names"
            if len(params[key]) != 1 or not params[key][0].endswith("_wheel_joint"):
                raise ValueError("Symmetric candidate requires the original one-front-joint side lists")
            front = params[key][0]
            rear = front.removesuffix("_wheel_joint") + "_rear_wheel_joint"
            params[key] = [front, rear]
            selected.extend(params[key])
        if set(selected) != commanded:
            raise ValueError("Symmetric controller lists do not match the model's velocity interfaces")
    if localization_odometry:
        params.update(enable_odom_tf=False, odom_frame_id="wheel_odom")
    return config


def lidar_mount_mappings(config_path, enabled="config"):
    """Read the authoritative SI configuration and reject invalid geometry or scan settings."""
    with open(config_path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    expected = {
        "mount": ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad"),
        "stand": ("radius_m", "height_m", "mass_kg"),
        "housing": ("radius_m", "height_m", "mass_kg"),
        "scan": ("horizontal_samples", "horizontal_min_rad", "horizontal_max_rad",
                 "vertical_samples", "vertical_min_rad", "vertical_max_rad",
                 "range_min_m", "range_max_m", "update_rate_hz", "noise_stddev_m"),
    }
    if not isinstance(config, dict) or set(config) != {"enabled", *expected}:
        raise ValueError("LiDAR configuration requires enabled, mount, stand, housing, scan")
    if type(config["enabled"]) is not bool:
        raise ValueError("LiDAR enabled must be a YAML boolean")
    if enabled not in ("config", "true", "false"):
        raise ValueError("lidar_enabled must be config, true, or false")
    active = config["enabled"] if enabled == "config" else enabled == "true"
    mappings = {"lidar_enabled": str(active).lower()}
    for section, keys in expected.items():
        values = config[section]
        if not isinstance(values, dict) or set(values) != set(keys):
            raise ValueError(f"Invalid LiDAR {section} keys; expected {keys}")
        for key in keys:
            value = values[key]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"LiDAR {section}.{key} must be a finite number")
            if section in ("stand", "housing") and value <= 0:
                raise ValueError(f"LiDAR {section}.{key} must be positive")
            if key.endswith("samples"):
                if type(value) is not int or value < 2:
                    raise ValueError(f"LiDAR {key} must be an integer >= 2 for a 3D grid")
                mappings[f"lidar_{section}_{key}"] = str(value)
            else:
                mappings[f"lidar_{section}_{key}"] = str(float(value))
    scan = config["scan"]
    for axis, limit in (("horizontal", math.pi), ("vertical", math.pi / 2)):
        low, high = scan[f"{axis}_min_rad"], scan[f"{axis}_max_rad"]
        if not -limit <= low < high <= limit:
            raise ValueError(f"LiDAR {axis} angles must be ordered within +/- {limit} radians")
    if not 0 < scan["range_min_m"] < scan["range_max_m"]:
        raise ValueError("LiDAR requires 0 < range_min_m < range_max_m")
    if scan["update_rate_hz"] <= 0 or scan["noise_stddev_m"] < 0:
        raise ValueError("LiDAR update rate must be positive and noise nonnegative")
    return mappings


def imu_sensor_mappings(config_path, enabled="config"):
    """Read the authoritative IMU mount and sensor settings."""
    with open(config_path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    expected = {
        "mount": ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad"),
        "sensor": ("update_rate_hz", "angular_velocity_noise_stddev_rad_s",
                   "linear_acceleration_noise_stddev_m_s2"),
    }
    if not isinstance(config, dict) or set(config) != {"enabled", *expected}:
        raise ValueError("IMU configuration requires enabled, mount, and sensor")
    if type(config["enabled"]) is not bool:
        raise ValueError("IMU enabled must be a YAML boolean")
    if enabled not in ("config", "true", "false"):
        raise ValueError("imu_enabled must be config, true, or false")
    active = config["enabled"] if enabled == "config" else enabled == "true"
    mappings = {"imu_enabled": str(active).lower()}
    for section, keys in expected.items():
        values = config[section]
        if not isinstance(values, dict) or set(values) != set(keys):
            raise ValueError(f"Invalid IMU {section} keys; expected {keys}")
        for key in keys:
            value = values[key]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"IMU {section}.{key} must be a finite number")
            if section == "sensor" and key == "update_rate_hz" and value <= 0:
                raise ValueError("IMU update rate must be positive")
            if section == "sensor" and key != "update_rate_hz" and value < 0:
                raise ValueError(f"IMU {key} must be nonnegative")
            mappings[f"imu_{section}_{key}"] = str(float(value))
    return mappings



def robot_description(imu_config, lidar_config):
    """Expand the same configured sensor geometry used by simulation bringup."""
    rover = Path(__file__).resolve().parents[1]
    mappings = {**lidar_mount_mappings(lidar_config, "true"),
                **imu_sensor_mappings(imu_config, "true")}
    return xacro.process_file(str(rover/"models/test_diff_drive_xacro.urdf"), mappings=mappings).toxml()


def nominal_spawn_height(robot_description, drop_m=0.0025):
    """Place nominal, zero-angle collision geometry just above a flat floor.

    This is a launch placement calculation, not a runtime ground estimator.
    Continuous joints use angle zero; fixed joints retain their model origins.
    Refuse unsupported shapes/joints instead of silently spawning through ground.
    """
    if not math.isfinite(drop_m) or drop_m < 0:
        raise ValueError("Spawn drop must be finite and nonnegative")
    robot = ET.fromstring(robot_description)

    def origin(element):
        node = element.find("origin")
        xyz = np.array(list(map(float, node.get("xyz", "0 0 0").split())) if node is not None else [0., 0., 0.])
        rpy = list(map(float, node.get("rpy", "0 0 0").split())) if node is not None else [0., 0., 0.]
        if xyz.shape != (3,) or len(rpy) != 3 or not np.isfinite([*xyz, *rpy]).all():
            raise ValueError("Invalid model origin")
        roll, pitch, yaw = rpy
        cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                                 math.sin(pitch), math.cos(yaw), math.sin(yaw))
        result = np.eye(4)
        result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                         [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
        result[:3, 3] = xyz
        return result

    transforms = {"base_link": np.eye(4)}
    pending = list(robot.findall("joint"))
    while pending:
        progressed = []
        for joint in pending:
            parent, child = joint.find("parent").get("link"), joint.find("child").get("link")
            if parent not in transforms:
                continue
            if joint.get("type") not in ("fixed", "continuous") or child in transforms:
                raise ValueError("Unsupported or ambiguous nominal joint geometry")
            transforms[child] = transforms[parent] @ origin(joint)
            progressed.append(joint)
        if not progressed:
            raise ValueError("Model links must connect to base_link")
        pending = [joint for joint in pending if joint not in progressed]

    lowest = math.inf
    for link in robot.findall("link"):
        for collision in link.findall("collision"):
            transform = transforms[link.get("name")] @ origin(collision)
            shape, = list(collision.find("geometry"))
            axis_z = transform[2, :3]
            if shape.tag == "box":
                dimensions = list(map(float, shape.get("size").split()))
                if len(dimensions) != 3:
                    raise ValueError("Invalid box size")
                extent = np.abs(axis_z) @ np.array(dimensions) / 2
            elif shape.tag == "cylinder":
                radius, length = float(shape.get("radius")), float(shape.get("length"))
                dimensions = [radius, length]
                extent = radius*np.linalg.norm(axis_z[:2]) + length*abs(axis_z[2])/2
            elif shape.tag == "sphere":
                dimensions = [float(shape.get("radius"))]
                extent = dimensions[0]
            else:
                raise ValueError(f"Unsupported collision shape: {shape.tag}")
            if not np.isfinite(dimensions).all() or min(dimensions) <= 0:
                raise ValueError("Collision dimensions must be finite and positive")
            lowest = min(lowest, transform[2, 3]-extent)
    if not math.isfinite(lowest):
        raise ValueError("Model requires collision geometry for floor placement")
    return float(-lowest+drop_m)
