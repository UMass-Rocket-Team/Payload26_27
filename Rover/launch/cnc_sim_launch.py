"""Opt-in motion bringup; the existing view-only launch remains unchanged."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import launch
from launch import action, actions, event_handlers, events, launch_description_sources, substitutions
from launch.events.process import ProcessExited
from launch_ros import actions as ros_actions


def generate_launch_description() -> launch.LaunchDescription:
    # ROS calls this function to collect startup instructions. Creating these
    # action objects prepares them; launch executes them after this returns.
    share = Path(get_package_share_directory("rover_control"))
    simulator = actions.IncludeLaunchDescription(
        launch_description_sources.PythonLaunchDescriptionSource(
            str(Path(__file__).parent / "simulation/view_rover_launch.py")
        )
    )
    # Spawner waits for the plugin's manager; no fixed startup sleep.
    controllers = ros_actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster", "diff_drive_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
        output="screen",
    )
    # Prepare C&C now, but start it only when the controller spawner succeeds.
    cnc = actions.IncludeLaunchDescription(
        launch_description_sources.PythonLaunchDescriptionSource(str(share / "launch/cnc_launch.py")),
        launch_arguments={
            # Forward the user's top-level choices into the included launch.
            name: substitutions.LaunchConfiguration(name)
            for name in ("input_mode", "script_path", "config", "log_level")
        }.items(),
    )

    def activated(event: ProcessExited, context: launch.LaunchContext) -> list[action.Action]:
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [
                actions.LogInfo(msg="Controller activation failed; stopping C&C bringup."),
                actions.EmitEvent(event=events.Shutdown(reason="Controller activation failed")),
            ]
        return [cnc]

    return launch.LaunchDescription([
        actions.DeclareLaunchArgument("log_level", default_value="info"),
        actions.DeclareLaunchArgument(
            "input_mode", default_value="keyboard", choices=["keyboard", "scripted"]
        ),
        actions.DeclareLaunchArgument(
            "script_path", default_value=str(share / "config/example_script.yaml")
        ),
        actions.DeclareLaunchArgument("config", default_value=str(share / "config/cnc.yaml")),
        actions.RegisterEventHandler(
            # This callback runs when the spawner exits; a zero exit code means
            # it successfully loaded and activated the requested controllers.
            event_handlers.OnProcessExit(target_action=controllers, on_exit=activated)
        ),
        simulator, controllers,
    ])
