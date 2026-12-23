"""Open a flat world and spawn the current rover, without activating motion."""

import importlib.util
import math
import os
import shlex
import signal
import sys
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_prefix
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


# Keep these public names available to existing sensor callers/tests.
_model_spec = importlib.util.spec_from_file_location(
    "rover_model", Path(__file__).resolve().parents[1]/"robot_model.py")
_model = importlib.util.module_from_spec(_model_spec)
_model_spec.loader.exec_module(_model)
lidar_mount_mappings = _model.lidar_mount_mappings
imu_sensor_mappings = _model.imu_sensor_mappings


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
    symmetric_drive = LaunchConfiguration("experimental_symmetric_drive").perform(context)
    distributed_drive = LaunchConfiguration("experimental_distributed_drive").perform(context)
    response = LaunchConfiguration("experimental_motor_response_tau_s").perform(context)
    mappings = {**lidar_mappings, **imu_mappings,
                **_model.drive_mappings(symmetric_drive, response, distributed_drive)}
    lidar_enabled = mappings["lidar_enabled"] == "true"
    imu_enabled = mappings["imu_enabled"] == "true"
    stop_on_sensor_exit = LaunchConfiguration("shutdown_on_sensor_exit").perform(context) == "true"
    description = xacro.process_file(
        str(rover_dir / "models/test_diff_drive_xacro.urdf"), mappings=mappings,
    ).toxml()
    if distributed_drive == "true":
        source = rover_dir / "config/drivetrain/tracked_rover_controllers.yaml"
        description = _model.distributed_description(description, yaml.safe_load(source.read_text()))
    if response != "off":
        tau = float(response)
        if not math.isfinite(tau) or tau < 0:
            raise ValueError("Experimental motor response tau must be finite and >= 0")
        robot = ET.fromstring(description)
        gazebo = ET.SubElement(robot, "gazebo")
        library = Path(get_package_prefix("rover_sim_response"))/"lib/librover_sim_response.so"
        if not library.is_file():
            raise ValueError("Build rover_sim_response before enabling the experiment")
        plugin = ET.SubElement(gazebo, "plugin", filename=str(library),
                               name="rover_sim_response::FirstOrderVelocity")
        ET.SubElement(plugin, "response_tau_s").text = str(tau)
        order = int(LaunchConfiguration("experimental_motor_response_order").perform(context))
        ET.SubElement(plugin, "response_order").text = str(order)
        description = ET.tostring(robot, encoding="unicode")
    temporary_controllers = None
    localization_odometry = LaunchConfiguration("localization_odometry").perform(context) == "true"
    if localization_odometry or symmetric_drive == "true" or distributed_drive == "true":
        # Derive a launch-local override from the authoritative drivetrain file.
        # Standalone control keeps the original file, frame and TF behavior.
        source = rover_dir / "config/drivetrain/tracked_rover_controllers.yaml"
        config = _model.controller_parameters(description, yaml.safe_load(source.read_text()),
            symmetric_drive=symmetric_drive == "true", localization_odometry=localization_odometry,
            distributed_drive=distributed_drive == "true")
        temporary_controllers = tempfile.TemporaryDirectory(prefix="rover-controllers-")
        target = Path(temporary_controllers.name) / "controllers.yaml"
        target.write_text(yaml.safe_dump(config))
        robot = ET.fromstring(description)
        parameters = robot.findall(".//plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters")
        if len(parameters) != 1:
            temporary_controllers.cleanup()
            raise ValueError("Expected one Gazebo controller parameter file in the model")
        parameters[0].text = str(target)
        description = ET.tostring(robot, encoding="unicode")
    world = Path(LaunchConfiguration("world").perform(context)).expanduser().resolve()
    scene_worlds = ET.parse(world).getroot().findall("world")
    if len(scene_worlds) != 1 or scene_worlds[0].get("name") != "rover_flat":
        raise ValueError("World must retain rover_flat for the existing spawn/sensor contract")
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
            # Match joint updates; keep acquisition-time wheel TF within the
            # perception node's 50 ms wall-time wait under normal simulation load.
            "publish_frequency": 100.0,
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
            "-name", "tracked_rover", "-z", str(_model.nominal_spawn_height(description)),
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
            if not stop_on_sensor_exit:
                return [LogInfo(msg="LiDAR readiness failed; localization unavailable; simulation continues.")]
            return [LogInfo(msg="LiDAR readiness failed; stopping simulation."),
                    EmitEvent(event=Shutdown(reason="LiDAR readiness failed"))]
        return [LogInfo(msg="LiDAR ready: /lidar/points (PointCloud2, lidar_link, simulation time).")]

    def after_imu_readiness(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            if not stop_on_sensor_exit:
                return [LogInfo(msg="IMU readiness failed; localization unavailable; simulation continues.")]
            return [LogInfo(msg="IMU readiness failed; stopping simulation."),
                    EmitEvent(event=Shutdown(reason="IMU readiness failed"))]
        return [LogInfo(msg="IMU ready: /imu/data (Imu, imu_link, simulation time).")]

    def cleanup_world(event, context):
        if temporary_world is not None:
            temporary_world.cleanup()
        if temporary_controllers is not None:
            temporary_controllers.cleanup()
        return []

    def sensor_exited(label):
        def exited(event, context):
            if context.is_shutdown:
                return []
            if stop_on_sensor_exit:
                return [EmitEvent(event=Shutdown(reason=f"{label} bridge exited"))]
            return [LogInfo(msg=f"{label} bridge exited; localization unavailable; simulation continues.")]
        return exited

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
                on_exit=sensor_exited("LiDAR"))),
        ])
    if imu_enabled:
        handlers.extend([
            RegisterEventHandler(OnProcessExit(target_action=imu_readiness, on_exit=after_imu_readiness)),
            RegisterEventHandler(OnProcessExit(target_action=imu_bridge,
                on_exit=sensor_exited("IMU"))),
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
        DeclareLaunchArgument("experimental_distributed_drive", default_value="false", choices=["true", "false"],
                              description="TEST ONLY six contact rollers per side; other drive/response experiments must be off."),
        DeclareLaunchArgument("experimental_symmetric_drive", default_value="false", choices=["true", "false"],
                              description="TEST ONLY command front/rear rollers together on each side; response must be off."),
        DeclareLaunchArgument("experimental_motor_response_order", default_value="1", choices=["1", "2"],
                              description="TEST ONLY response poles; tau is seconds per pole."),
        DeclareLaunchArgument(
            "experimental_motor_response_tau_s", default_value="off",
            description="TEST ONLY uncalibrated actuator lag in seconds; off=stock, 0=instrumented stock.",
        ),
        DeclareLaunchArgument("world", default_value=str(rover_dir / "worlds/rover_flat.sdf"),
                              description="Additive scene override; world name must remain rover_flat."),
        DeclareLaunchArgument(
            "localization_odometry", default_value="false", choices=["true", "false"],
            description="Localization owns canonical TF; keep independent wheel_odom messages without wheel TF.",
        ),
        DeclareLaunchArgument(
            "shutdown_on_sensor_exit", default_value="true", choices=["true", "false"],
            description="Standalone view stops on sensor failure; localization wrapper opts into independent sensors.",
        ),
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
