"""Start two C&C nodes against an already active drivetrain."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rover_control"))
    # LaunchConfiguration reads a launch argument when startup runs. The shared
    # YAML settings apply to both nodes; the following dictionary overrides time.
    common = [LaunchConfiguration("config"), {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config/cnc.yaml")),
        DeclareLaunchArgument("input_mode", default_value="keyboard", choices=["keyboard", "scripted"]),
        DeclareLaunchArgument("script_path", default_value=str(share / "config/example_script.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        # The source requests motion; the gateway limits it before the drivetrain.
        Node(package="rover_control", executable="command_gateway", name="command_gateway",
             parameters=common, output="screen"),
        Node(package="rover_control", executable="command_source", name="command_source",
             parameters=[*common, {"input_mode": LaunchConfiguration("input_mode"),
                                   "script_path": LaunchConfiguration("script_path")}], output="screen"),
    ])
