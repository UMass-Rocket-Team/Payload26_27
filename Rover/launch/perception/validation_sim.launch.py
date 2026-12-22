"""F controlled world and optional debug visualization; manual C&C by default."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import importlib.util

ROVER=Path(__file__).resolve().parents[2]


def marker(context):
    def load(name,path):
        spec=importlib.util.spec_from_file_location(name,path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module
    model=load('f_robot_model',ROVER/'launch/robot_model.py')
    ground=load('f_ground_geometry',ROVER/'launch/perception/ground_geometry.py')
    description=model.robot_description(LaunchConfiguration('imu_config').perform(context),
                                        LaunchConfiguration('lidar_config').perform(context))
    height=ground.ground_parameters(description)['ground.support_height_m']
    return [Node(package='rover_perception',executable='ground_reference_marker',
                 condition=IfCondition(LaunchConfiguration('publish_ground_reference')),
                 parameters=[{'use_sim_time':True,'support_height_m':height}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world',default_value=str(ROVER/'worlds/perception_validation.sdf')),
        DeclareLaunchArgument('rviz',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('publish_ground_reference',default_value='false',choices=['true','false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(__file__).with_name('terrain_sim.launch.py')))),
        OpaqueFunction(function=marker),
        Node(package='rviz2',executable='rviz2',condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d',str(ROVER/'config/perception/validation.rviz')],
             parameters=[{'use_sim_time':True}]),
    ])
