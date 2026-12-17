"""Opt-in preprocessing and nominal ground reference alongside sensor/TF bringup."""
import importlib.util
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROVER = Path(__file__).resolve().parents[2]


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def start(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    model = module("perception_robot_model", ROVER/"launch/robot_model.py")
    geometry = module("perception_model_geometry", Path(__file__).with_name("model_geometry.py"))
    ground = module("perception_ground_geometry", Path(__file__).with_name("ground_geometry.py"))
    description = model.robot_description(value("imu_config"), value("lidar_config"))
    sensor = yaml.safe_load(Path(value("lidar_config")).read_text())
    config = yaml.safe_load(Path(value("perception_config")).read_text())["rover_perception"]["ros__parameters"]
    # A can narrow processing range but cannot manufacture observations beyond sensor limits.
    if not sensor["scan"]["range_min_m"] < config["range_max_m"] <= sensor["scan"]["range_max_m"]:
        raise ValueError("Processing cap must be above sensor minimum and no greater than sensor maximum")
    return [Node(package="rover_perception", executable="perception_node", output="screen",
                 parameters=[config, geometry.geometry_parameters(description), ground.ground_parameters(description),
                             {"range_min_m": float(sensor["scan"]["range_min_m"]),
                              "use_sim_time": value("use_sim_time") == "true",
                              "publish_filtered": value("publish_filtered") == "true",
                              "publish_categories": value("publish_categories") == "true",
                              "publish_stats": value("publish_stats") == "true"}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lidar_config", default_value=str(ROVER/"config/sensors/lidar.yaml")),
        DeclareLaunchArgument("imu_config", default_value=str(ROVER/"config/sensors/imu.yaml")),
        DeclareLaunchArgument("perception_config", default_value=str(ROVER/"config/perception/perception.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("publish_filtered", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("publish_stats", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("publish_categories", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=start),
    ])
