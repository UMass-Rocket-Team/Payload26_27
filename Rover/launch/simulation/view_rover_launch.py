"""Open a flat world and spawn the current rover, without activating motion."""

import importlib.util
import math
import os
import shlex
import signal
import sys
import tempfile
from pathlib import Path

import yaml
import xacro
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
    OpaqueFunction, RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown, matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class GazeboGui(ExecuteProcess):
    """Retry graceful termination while Qt finishes loading its event loop."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._stop_retry = None
        self._exited = False

    def exited(self, event, context):
        self._exited = True
        if self._stop_retry is not None:
            self._stop_retry.cancel()
        return []

    def _request_stop(self, context):
        if self._exited:
            return []
        self._stop_retry = TimerAction(
            period=0.25, cancel_on_shutdown=False,
            actions=[OpaqueFunction(function=self._request_stop)],
        )
        return [EmitEvent(event=SignalProcess(
            signal_number=signal.SIGTERM, process_matcher=matches_action(self),
        )), self._stop_retry]

    def _shutdown_process(self, context, *, send_sigint):
        actions = super()._shutdown_process(context, send_sigint=False)
        if actions is not None and self.process_details is not None:
            actions.extend(self._request_stop(context))
        return actions


class ShutdownAfterExit:
    """Defer shutdown until a prerequisite exits, with a bounded fallback."""

    def __init__(self, *, shutdown_wait, **kwargs):
        super().__init__(**kwargs)
        self._wait_seconds = shutdown_wait
        self._dependency_stopped = False
        self._shutdown_wait = None

    def _release(self, context):
        self._dependency_stopped = True
        if self._shutdown_wait is not None:
            self._shutdown_wait.cancel()
        return super()._shutdown_process(context, send_sigint=True)

    def dependency_exited(self, event, context):
        self._dependency_stopped = True
        if self._shutdown_wait is not None:
            return self._release(context)
        return []

    def _shutdown_process(self, context, *, send_sigint):
        if self._dependency_stopped or self.process_details is None:
            return super()._shutdown_process(context, send_sigint=True)
        if self._shutdown_wait is None:
            self._shutdown_wait = TimerAction(
                period=self._wait_seconds, cancel_on_shutdown=False,
                actions=[OpaqueFunction(function=self._release)],
            )
            return [self._shutdown_wait]
        return []


class DescriptionPublisher(ShutdownAfterExit, Node):
    """Preserve the robot description until the server exits."""


class GazeboServer(ShutdownAfterExit, ExecuteProcess):
    """Preserve Gazebo services until the GUI finishes loading and exits."""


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


def launch_rover(context):
    rover_dir = Path(__file__).resolve().parents[2]
    lidar_mappings = lidar_mount_mappings(
        LaunchConfiguration("lidar_config").perform(context),
        LaunchConfiguration("lidar_enabled").perform(context),
    )
    imu_mappings = imu_sensor_mappings(
        LaunchConfiguration("imu_config").perform(context),
        LaunchConfiguration("imu_enabled").perform(context),
    )
    mappings = {**lidar_mappings, **imu_mappings}
    lidar_enabled = mappings["lidar_enabled"] == "true"
    imu_enabled = mappings["imu_enabled"] == "true"
    description = xacro.process_file(
        str(rover_dir / "models/test_diff_drive_xacro.urdf"), mappings=mappings,
    ).toxml()
    world = rover_dir / "worlds/rover_flat.sdf"
    temporary_world = None
    renderer = os.environ.get("GZ_RENDER_ENGINE", "ogre")
    render_args = ["--render-engine", renderer]
    if lidar_enabled or imu_enabled:
        spec = importlib.util.spec_from_file_location(
            "lidar_world", Path(__file__).with_name("lidar_world.py")
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        temporary_world = tempfile.TemporaryDirectory(prefix="rover-sensors-")
        output = Path(temporary_world.name) / "rover_flat.sdf"
        module.write_sensor_world(
            world, output, lidar_enabled=lidar_enabled, imu_enabled=imu_enabled,
        )
        world = output
    if lidar_enabled:
        render_args = ["--render-engine-gui", renderer, "--render-engine-server", "ogre2"]
    gazebo = GazeboServer(
        shutdown_wait=18.0,
        prefix=shlex.join([
            sys.executable, str(rover_dir / "scripts/environment/isolate_process_group.py"),
        ]),
        cmd=["gz", "sim", "-s", "-r", "-v", "2", str(world), *render_args],
        output="screen",
    )
    gui = GazeboGui(
        cmd=["gz", "sim", "-g", "-v", "2", "--render-engine-gui", renderer],
        prefix=shlex.join([
            sys.executable, str(rover_dir / "scripts/environment/isolate_process_group.py"),
        ]),
        output="screen",
    )
    state_publisher = DescriptionPublisher(
        shutdown_wait=35.0,
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        # Terminal Ctrl+C must also respect dependency-driven shutdown order.
        prefix=shlex.join([
            sys.executable, str(rover_dir / "scripts/environment/isolate_process_group.py"),
        ]),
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
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [
                LogInfo(msg="Rover spawn failed; stopping startup."),
                EmitEvent(event=Shutdown(reason="Rover spawn failed")),
            ]
        return [LogInfo(msg=(
            "Rover spawned. Select tracked_rover in Gazebo's Entity Tree and "
            "use Move To to focus the camera. Press Ctrl+C here to stop."
        ))]

    lidar_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="rover_lidar_bridge",
        parameters=[{"config_file": str(rover_dir / "config/sensors/lidar_bridge.yaml"),
                     "use_sim_time": True}], output="screen",
    )
    imu_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="rover_imu_bridge",
        parameters=[{"config_file": str(rover_dir / "config/sensors/imu_bridge.yaml"),
                     "use_sim_time": True}], output="screen",
    )
    readiness = ExecuteProcess(
        cmd=[sys.executable, str(rover_dir / "scripts/checks/check_lidar.py")],
        output="screen",
    )
    imu_readiness = ExecuteProcess(
        cmd=[sys.executable, str(rover_dir / "scripts/checks/check_imu.py")],
        output="screen",
    )

    def after_readiness(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg="LiDAR readiness failed; stopping simulation."),
                    EmitEvent(event=Shutdown(reason="LiDAR readiness failed"))]
        return [LogInfo(msg="LiDAR ready: /lidar/points (PointCloud2, lidar_link, simulation time).")]

    def after_imu_readiness(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg="IMU readiness failed; stopping simulation."),
                    EmitEvent(event=Shutdown(reason="IMU readiness failed"))]
        return [LogInfo(msg="IMU ready: /imu/data (Imu, imu_link, simulation time).")]

    def cleanup_world(event, context):
        if temporary_world is not None:
            temporary_world.cleanup()
        return []

    handlers = [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn))]
    handlers.append(RegisterEventHandler(OnProcessExit(target_action=gui, on_exit=gui.exited)))
    handlers.append(RegisterEventHandler(OnProcessExit(
        target_action=gui, on_exit=gazebo.dependency_exited)))
    handlers.append(RegisterEventHandler(OnProcessExit(
        target_action=gazebo, on_exit=state_publisher.dependency_exited)))
    handlers.append(RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=cleanup_world)))
    if lidar_enabled:
        handlers.extend([
            RegisterEventHandler(OnProcessExit(target_action=readiness, on_exit=after_readiness)),
            RegisterEventHandler(OnProcessExit(target_action=lidar_bridge,
                on_exit=[EmitEvent(event=Shutdown(reason="LiDAR bridge exited"))])),
        ])
    if imu_enabled:
        handlers.extend([
            RegisterEventHandler(OnProcessExit(target_action=imu_readiness, on_exit=after_imu_readiness)),
            RegisterEventHandler(OnProcessExit(target_action=imu_bridge,
                on_exit=[EmitEvent(event=Shutdown(reason="IMU bridge exited"))])),
        ])
    for process, name in [
        (gazebo, "Gazebo"),
        (gui, "Gazebo GUI"),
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
        *([lidar_bridge, readiness] if lidar_enabled else []),
        *([imu_bridge, imu_readiness] if imu_enabled else []),
        gazebo,
        gui,
        spawn,
    ]


def generate_launch_description():
    rover_dir = Path(__file__).resolve().parents[2]
    return LaunchDescription([
        DeclareLaunchArgument(
            "lidar_enabled", default_value="config", choices=["config", "true", "false"],
            description="Enable the LiDAR mount and simulated PointCloud2 acquisition.",
        ),
        DeclareLaunchArgument(
            "lidar_config", default_value=str(rover_dir / "config/sensors/lidar.yaml"),
            description="Central LiDAR configuration in SI units.",
        ),
        DeclareLaunchArgument(
            "imu_enabled", default_value="config", choices=["config", "true", "false"],
            description="Enable the IMU mount and simulated sensor acquisition.",
        ),
        DeclareLaunchArgument(
            "imu_config", default_value=str(rover_dir / "config/sensors/imu.yaml"),
            description="Central IMU configuration in SI units.",
        ),
        OpaqueFunction(function=launch_rover),
    ])
