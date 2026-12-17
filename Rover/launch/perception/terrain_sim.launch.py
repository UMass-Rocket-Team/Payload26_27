"""Opt-in A–E simulation, retaining the existing C&C/localization launchers."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    here=Path(__file__).resolve().parent
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(here/name)))
                              for name in ['preprocessing_sim.launch.py','costmap.launch.py']])
