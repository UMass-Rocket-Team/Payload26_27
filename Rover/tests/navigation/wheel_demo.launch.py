"""Test only. Flat, distributed wheel feedback with no localization stack."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[2]


def generate_launch_description():
    simulator = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(ROOT/'tests/navigation/wheel_demo/simulation.launch.py')), launch_arguments={
            'imu_enabled': 'false', 'lidar_enabled': 'false', 'localization_odometry': 'false',
            'experimental_distributed_drive': 'true'}.items())
    controllers = Node(package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'diff_drive_controller',
                   '--controller-manager', '/controller_manager', '--controller-manager-timeout', '60'])
    authority = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory('rover_navigation'))/'launch/authority.launch.py')),
        launch_arguments={'experimental_track_clock_wait': 'true',
                          'experimental_two_tick_wait': 'true'}.items())
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=controllers,
            on_exit=lambda event, context: [authority] if event.returncode == 0 and not context.is_shutdown else [])),
        simulator, controllers])
