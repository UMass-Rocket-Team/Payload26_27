"""Shared Point-LIO/body odometry startup; drivers and Gazebo stay separate."""
import importlib.util
import json
from pathlib import Path
import sys

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROVER = Path(__file__).resolve().parents[2]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


model = load("localization_robot_model", ROVER/"launch/robot_model.py")
calibration = load("localization_calibration", Path(__file__).with_name("calibration.py"))


def arguments(simulation=False):
    return [
        DeclareLaunchArgument("use_sim_time", default_value="true" if simulation else "false",
                              choices=["true"] if simulation else ["true", "false"]),
        DeclareLaunchArgument("imu_topic", default_value="/imu/data"),
        DeclareLaunchArgument("lidar_topic", default_value="/lidar/points"),
        DeclareLaunchArgument("params_file", default_value=str(ROVER/"config/localization/point_lio.yaml")),
        DeclareLaunchArgument("sim_params_file", default_value=str(ROVER/"config/localization/point_lio_sim.yaml")),
        DeclareLaunchArgument("imu_config", default_value=str(ROVER/"config/sensors/imu.yaml")),
        DeclareLaunchArgument("lidar_config", default_value=str(ROVER/"config/sensors/lidar.yaml")),
        DeclareLaunchArgument("startup_timeout", default_value="60.0"),
        DeclareLaunchArgument("max_sensor_age", default_value="0.5"),
        DeclareLaunchArgument("debug_clouds", default_value="false", choices=["true", "false"]),
    ]


def launch_localization(context, on_ready=()):
    value = lambda name: LaunchConfiguration(name).perform(context)
    simulation = value("use_sim_time") == "true"
    imu_config, lidar_config = value("imu_config"), value("lidar_config")
    description = model.robot_description(imu_config, lidar_config)
    extrinsics = calibration.point_lio_extrinsic_parameters(description)
    imu = yaml.safe_load(Path(imu_config).read_text())
    lidar = yaml.safe_load(Path(lidar_config).read_text())
    overrides = {**extrinsics, "use_sim_time": simulation,
                 "common.imu_topic": value("imu_topic"), "common.lid_topic": value("lidar_topic"),
                 "mapping.imu_time_inte": 1.0/imu["sensor"]["update_rate_hz"],
                 "preprocess.scan_line": lidar["scan"]["vertical_samples"],
                 "publish.scan_publish_en": value("debug_clouds") == "true",
                 "publish.scan_bodyframe_pub_en": False,
                 "publish.rover_odometry_en": True,
                 "odom_header_frame_id": "camera_init", "odom_child_frame_id": "aft_mapped"}
    files = [value("params_file")]
    if simulation:
        files.append(value("sim_params_file"))
    estimator = Node(package="point_lio", executable="pointlio_mapping", name="rover_point_lio",
                     parameters=[*files, overrides],
                     remappings=[("/tf", "/localization/native_tf")], output="screen")
    converter = Node(package="rover_localization", executable="body_odometry", name="rover_body_odometry",
                     parameters=[{"use_sim_time": simulation, "max_age": float(value("max_sensor_age")),
                                  **calibration.body_odometry_parameters(description)}], output="screen")
    check = [sys.executable, str(ROVER/"scripts/checks/check_localization.py"),
             "--use-sim-time", value("use_sim_time"), "--imu-topic", value("imu_topic"),
             "--lidar-topic", value("lidar_topic"), "--timeout", value("startup_timeout"),
             "--max-age", value("max_sensor_age"), "--expected-extrinsics", json.dumps(extrinsics),
             "--expected-body-transform", json.dumps(calibration.body_odometry_parameters(description))]
    sensors = ExecuteProcess(cmd=[*check, "--phase", "sensors"], output="screen")
    estimates = ExecuteProcess(cmd=[*check, "--phase", "estimate"], output="screen")
    state = {"estimator_exited": False, "converter_exited": False}

    def sensors_checked(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg="Localization unavailable: input/TF startup check failed; estimator not started.")]
        return [LogInfo(msg="Localization inputs ready; hold rover stationary during native initialization."),
                converter, estimator, estimates]

    def estimates_checked(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0 or state["estimator_exited"] or state["converter_exited"]:
            return [LogInfo(msg="Localization unavailable: native-estimate startup check failed; command source remains gated.")]
        return [LogInfo(msg="Localization startup ready: fresh sensors, matching TF and increasing canonical body odometry."),
                *on_ready]

    def estimator_exited(event, context):
        state["estimator_exited"] = True
        if context.is_shutdown:
            return []
        return [LogInfo(msg="Localization estimator exited; localization output unavailable. Drivers remain independent.")]

    def converter_exited(event, context):
        state["converter_exited"] = True
        if context.is_shutdown:
            return []
        return [LogInfo(msg="Body odometry converter exited; localization output unavailable. Drivers remain independent.")]

    return [
        RegisterEventHandler(OnProcessExit(target_action=sensors, on_exit=sensors_checked)),
        RegisterEventHandler(OnProcessExit(target_action=estimates, on_exit=estimates_checked)),
        RegisterEventHandler(OnProcessExit(target_action=estimator, on_exit=estimator_exited)),
        RegisterEventHandler(OnProcessExit(target_action=converter, on_exit=converter_exited)),
        sensors,
    ]


def generate_launch_description():
    return LaunchDescription([*arguments(), OpaqueFunction(function=launch_localization)])
