"""Opt-in D command boundary. Does not start actions or automatically arm."""

import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control = Path(get_package_share_directory('rover_control'))
    common = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('experimental_track_clock_wait', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('experimental_two_tick_wait', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=str(control / 'config/cnc.yaml')),
        DeclareLaunchArgument('start_source', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('input_mode', default_value='keyboard', choices=['keyboard', 'scripted']),
        DeclareLaunchArgument('script_path', default_value=str(control / 'config/example_script.yaml')),
        Node(package='rover_control', executable='command_gateway', name='command_gateway',
             parameters=[LaunchConfiguration('config'), common], output='screen'),
        Node(package='rover_navigation', executable='command_selector', name='command_selector',
             **({'prefix': '/usr/bin/taskset -c 2'} if os.getenv('D_SELECTOR_TIMING_ROOT')
                and os.getenv('D_SELECTOR_WITH_CLOCK') == '1' else {}),
             parameters=[common, {'cnc_config': LaunchConfiguration('config'),
                'experimental_two_tick_wait': ParameterValue(
                    LaunchConfiguration('experimental_two_tick_wait'), value_type=bool),
                'experimental_track_clock_wait': ParameterValue(
                    LaunchConfiguration('experimental_track_clock_wait'), value_type=bool)}], output='screen'),
        Node(package='rover_control', executable='command_source', name='command_source',
             condition=IfCondition(LaunchConfiguration('start_source')),
             parameters=[LaunchConfiguration('config'), common,
                         {'input_mode': LaunchConfiguration('input_mode'),
                          'script_path': LaunchConfiguration('script_path')}],
             remappings=[('/rover/cmd_vel', ['/navigation/input/', PythonExpression([
                 "'manual' if '", LaunchConfiguration('input_mode'), "' == 'keyboard' else 'scripted'"])])], output='screen'),
    ])
