"""Open a flat world and spawn the current rover, without activating motion."""

import os
from pathlib import Path

import xacro
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rover_dir = Path(__file__).resolve().parents[1]
    description = xacro.process_file(
        str(rover_dir / "models/test_diff_drive.xacro.urdf")
    ).toxml()

    gazebo = ExecuteProcess(
        cmd=[
            "gz", "sim", "-r", "-v", "2",
            str(rover_dir / "worlds/rover_flat.sdf"),
            "--render-engine", os.environ.get("GZ_RENDER_ENGINE", "ogre"),
        ],
        output="screen",
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{
            "robot_description": ParameterValue(description, value_type=str),
            "use_sim_time": True,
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
            "-name", "tracked_rover", "-z", "0.030",
        ],
        output="screen",
    )

    def after_spawn(event, context):
        if event.returncode != 0:
            return [
                LogInfo(msg="Rover spawn failed; stopping startup."),
                EmitEvent(event=Shutdown(reason="Rover spawn failed")),
            ]
        return [LogInfo(msg=(
            "Rover spawned. Select tracked_rover in Gazebo's Entity Tree and "
            "use Move To to focus the camera. Press Ctrl+C here to stop."
        ))]

    handlers = [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn))]
    for process, name in [
        (gazebo, "Gazebo"),
        (state_publisher, "Robot state publisher"),
        (clock_bridge, "Clock bridge"),
    ]:
        handlers.append(RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason=f"{name} exited"))],
        )))

    return LaunchDescription([
        *handlers,
        LogInfo(msg="Starting Gazebo and the rover. Press Ctrl+C to stop everything."),
        state_publisher,
        clock_bridge,
        gazebo,
        spawn,
    ])
