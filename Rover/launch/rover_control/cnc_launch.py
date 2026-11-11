"""C&C launch description; use cnc_console for a standalone run without log files."""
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
    # The nodes also enforce console-only sinks when run directly. Keep these
    # explicit here so the launch's logging policy is visible to readers.
    console_args = ["--disable-external-lib-logs", "--disable-rosout-logs",
                    "--log-level", LaunchConfiguration("log_level")]
    return LaunchDescription([
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("config", default_value=str(share / "config/cnc.yaml")),
        DeclareLaunchArgument("input_mode", default_value="keyboard", choices=["keyboard", "scripted"]),
        DeclareLaunchArgument("script_path", default_value=str(share / "config/example_script.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        # The source requests motion; the gateway limits it before the drivetrain.
        Node(package="rover_control", executable="command_gateway", name="command_gateway",
             parameters=common, ros_arguments=console_args, output="screen"),
        Node(package="rover_control", executable="command_source", name="command_source",
             ros_arguments=console_args,
             parameters=[*common, {"input_mode": LaunchConfiguration("input_mode"),
                                   "script_path": LaunchConfiguration("script_path")}], output="screen"),
    ])
