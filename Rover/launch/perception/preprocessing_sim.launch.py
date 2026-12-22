"""Add A to the existing localization/C&C simulation without changing defaults."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ROVER = Path(__file__).resolve().parents[2]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=str(ROVER/"worlds/rover_flat.sdf")),
        DeclareLaunchArgument("lidar_config", default_value=str(ROVER/"config/sensors/lidar.yaml")),
        DeclareLaunchArgument("imu_config", default_value=str(ROVER/"config/sensors/imu.yaml")),
        DeclareLaunchArgument("publish_filtered", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("publish_stats", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("publish_categories", default_value="false", choices=["true", "false"]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ROVER/"launch/localization_sim_launch.py")),
            launch_arguments={k: LaunchConfiguration(k) for k in ("lidar_config", "imu_config", "world")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(__file__).with_name("preprocessing.launch.py"))),
            launch_arguments={k: LaunchConfiguration(k) for k in
                              ("lidar_config", "imu_config", "publish_filtered", "publish_stats", "publish_categories")}.items()),
    ])
