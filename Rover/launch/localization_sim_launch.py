"""Opt-in 100 Hz localization simulation; standalone viewing/C&C stay separate."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROVER = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("shared_point_lio_launch", ROVER/"launch/localization/point_lio.launch.py")
shared = importlib.util.module_from_spec(spec)
spec.loader.exec_module(shared)


def generate_launch_description():
    share = Path(get_package_share_directory("rover_control"))
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ROVER/"launch/simulation/view_rover_launch.py")),
        launch_arguments={"imu_enabled": "true", "lidar_enabled": "true", "shutdown_on_sensor_exit": "false",
                          "localization_odometry": "true", "world": LaunchConfiguration("world"),
                          "imu_config": LaunchConfiguration("imu_config"),
                          "experimental_symmetric_drive": LaunchConfiguration("experimental_symmetric_drive"),
                          "experimental_distributed_drive": LaunchConfiguration("experimental_distributed_drive"),
                          "experimental_motor_response_tau_s": LaunchConfiguration("experimental_motor_response_tau_s"),
                          "experimental_motor_response_order": LaunchConfiguration("experimental_motor_response_order"),
                          "lidar_config": LaunchConfiguration("lidar_config")}.items())
    controllers = Node(package="controller_manager", executable="spawner",
                       arguments=["joint_state_broadcaster", "diff_drive_controller", "--controller-manager",
                                  "/controller_manager", "--controller-manager-timeout", "60"], output="screen")
    cnc = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/"launch/cnc_launch.py")),
        launch_arguments={**{name: LaunchConfiguration(name) for name in ("input_mode", "script_path", "config", "log_level")},
                          "use_sim_time": "true"}.items())
    state = {"controllers": False, "estimator": False, "commands_started": False, "inputs_failed": False}

    def maybe_start(context):
        if (not context.is_shutdown and not state["inputs_failed"] and state["controllers"]
                and state["estimator"] and not state["commands_started"]):
            state["commands_started"] = True
            return [LogInfo(msg="Localization and controllers ready; starting existing C&C."), cnc]
        return []

    def activated(event, context):
        if event.returncode != 0:
            return [LogInfo(msg="Controller activation failed; command source remains gated.")]
        state["controllers"] = True
        return maybe_start(context)

    def initialized(context):
        state["estimator"] = True
        return maybe_start(context)

    def required_process_exited(event, context):
        if context.is_shutdown:
            return []
        if any(v in event.cmd for v in ("__node:=rover_imu_bridge", "__node:=rover_lidar_bridge")):
            state["inputs_failed"] = True
        if any(v in event.cmd for v in ("__node:=rover_point_lio", "__node:=rover_body_odometry")):
            state["estimator"] = False
        return []

    return LaunchDescription([
        *shared.arguments(simulation=True),
        DeclareLaunchArgument("experimental_symmetric_drive", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("experimental_distributed_drive", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("experimental_motor_response_order", default_value="1", choices=["1", "2"]),
        DeclareLaunchArgument("experimental_motor_response_tau_s", default_value="off",
                              description="Opt-in uncalibrated simulation actuator response; seconds or off."),
        DeclareLaunchArgument("world", default_value=str(ROVER/"worlds/rover_flat.sdf")),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("input_mode", default_value="keyboard", choices=["keyboard", "scripted"]),
        DeclareLaunchArgument("script_path", default_value=str(share/"config/example_script.yaml")),
        DeclareLaunchArgument("config", default_value=str(share/"config/cnc.yaml")),
        RegisterEventHandler(OnProcessExit(on_exit=required_process_exited)),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=activated)),
        simulator, controllers,
        OpaqueFunction(function=shared.launch_localization,
                       kwargs={"on_ready": [OpaqueFunction(function=initialized)]}),
    ])
