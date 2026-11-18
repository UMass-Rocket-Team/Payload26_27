"""Open a flat world and spawn the current rover, without activating motion."""

import math
import os
from pathlib import Path

import yaml
import xacro
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
    OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def lidar_mount_mappings(config_path, enabled="config"):
    """Read the authoritative SI configuration and reject invalid geometry."""
    with open(config_path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    expected = {
        "mount": ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad"),
        "stand": ("radius_m", "height_m", "mass_kg"),
        "housing": ("radius_m", "height_m", "mass_kg"),
    }
    if not isinstance(config, dict) or set(config) != {"enabled", *expected}:
        raise ValueError("LiDAR configuration requires enabled, mount, stand, housing")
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
            if section != "mount" and value <= 0:
                raise ValueError(f"LiDAR {section}.{key} must be positive")
            mappings[f"lidar_{section}_{key}"] = str(float(value))
    return mappings


def launch_rover(context):
    rover_dir = Path(__file__).resolve().parents[2]
    description = xacro.process_file(
        str(rover_dir / "models/test_diff_drive_xacro.urdf"),
        mappings=lidar_mount_mappings(
            LaunchConfiguration("lidar_config").perform(context),
            LaunchConfiguration("lidar_enabled").perform(context),
        ),
    ).toxml()

    gazebo = ExecuteProcess(
        cmd=[
            "gz", "sim", "-r", "-v", "2",
            str(rover_dir / "worlds/rover_flat.sdf"),
            "--render-engine", os.environ.get("GZ_RENDER_ENGINE", "ogre"),
        ],
        output="screen",
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{
            "robot_description": ParameterValue(description, value_type=str),
            "use_sim_time": True,
        }],
        output="screen",
    )
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="rover_clock_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    # create waits for the latched description and Gazebo's creation service.
    # No generated URDF is shared between runs, and no fixed startup sleep is needed.
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_rover",
        arguments=[
            "-world", "rover_flat", "-topic", "/robot_description",
            "-name", "tracked_rover", "-z", "0.030",
        ],
        output="screen",
    )

    def after_spawn(event, context):
        if event.returncode != 0:
            return [
                LogInfo(msg="Rover spawn failed; stopping startup."),
                EmitEvent(event=Shutdown(reason="Rover spawn failed")),
            ]
        return [LogInfo(msg=(
            "Rover spawned. Select tracked_rover in Gazebo's Entity Tree and "
            "use Move To to focus the camera. Press Ctrl+C here to stop."
        ))]

    handlers = [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn))]
    for process, name in [
        (gazebo, "Gazebo"),
        (state_publisher, "Robot state publisher"),
        (clock_bridge, "Clock bridge"),
    ]:
        handlers.append(RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason=f"{name} exited"))],
        )))

    return [
        *handlers,
        LogInfo(msg="Starting Gazebo and the rover. Press Ctrl+C to stop everything."),
        state_publisher,
        clock_bridge,
        gazebo,
        spawn,
    ]


def generate_launch_description():
    rover_dir = Path(__file__).resolve().parents[2]
    return LaunchDescription([
        DeclareLaunchArgument(
            "lidar_enabled", default_value="config", choices=["config", "true", "false"],
            description="Component 4B: enable the LiDAR mount only; no point cloud yet.",
        ),
        DeclareLaunchArgument(
            "lidar_config", default_value=str(rover_dir / "config/sensors/lidar.yaml"),
            description="Central LiDAR configuration in SI units.",
        ),
        OpaqueFunction(function=launch_rover),
    ])
