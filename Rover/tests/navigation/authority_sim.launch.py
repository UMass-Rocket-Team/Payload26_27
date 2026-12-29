"""D-only controlled validation: canonical localization and disarmed authority.

No standalone command_source, perception, planner, F executive or truth bridge.
"""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('d_localization', ROOT / 'launch/localization/point_lio.launch.py')
localization = importlib.util.module_from_spec(spec)
spec.loader.exec_module(localization)


def generate_launch_description():
    simulator = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(ROOT / 'launch/simulation/view_rover_launch.py')),
        launch_arguments={'imu_enabled': 'true', 'lidar_enabled': 'true',
                          'world': LaunchConfiguration('world'),
                          'experimental_symmetric_drive': LaunchConfiguration('experimental_symmetric_drive'),
                          'experimental_distributed_drive': LaunchConfiguration('experimental_distributed_drive'),
                          'localization_odometry': 'true', 'shutdown_on_sensor_exit': 'false'}.items())
    controllers = Node(package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'diff_drive_controller', '--controller-manager',
                   '/controller_manager', '--controller-manager-timeout', '60'], output='screen')
    authority = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory('rover_navigation')) / 'launch/authority.launch.py')),
        launch_arguments={'experimental_two_tick_wait': LaunchConfiguration('experimental_two_tick_wait'),
                          'experimental_track_clock_wait':
                          LaunchConfiguration('experimental_track_clock_wait')}.items())
    return LaunchDescription([
        *localization.arguments(simulation=True),
        DeclareLaunchArgument('world', default_value=str(ROOT/'worlds/rover_flat.sdf')),
        DeclareLaunchArgument('experimental_track_clock_wait', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('experimental_two_tick_wait', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('experimental_symmetric_drive', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('experimental_distributed_drive', default_value='false', choices=['true', 'false']),
        RegisterEventHandler(OnProcessExit(target_action=controllers,
            on_exit=lambda event, context: [authority] if event.returncode == 0 and not context.is_shutdown else [])),
        simulator, controllers, OpaqueFunction(function=localization.launch_localization),
    ])
