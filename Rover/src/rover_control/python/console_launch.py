"""C&C-only entry point: configure console logging before ROS launch starts."""
from __future__ import annotations

import logging
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import launch
import launch.logging
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def main(args: list[str] | None = None) -> int:
    # ros2 launch creates launch.log before reading a launch file. This dedicated
    # process configures launch first, using its handler-factory hook. NullHandler
    # never opens a file; an existing directory also avoids creating log folders.
    # These settings affect only this process, not other ROS applications.
    launch.logging.launch_config.log_dir = str(Path.cwd())
    launch.logging.launch_config.log_handler_factory = lambda *args, **kwargs: logging.NullHandler()
    # Launch's startup notice calls even NullHandlers "log files". Suppress only
    # that misleading notice; all operational launch messages remain visible.
    logger = launch.logging.get_logger("launch")
    logger.addFilter(lambda record: not record.getMessage().startswith(
        "All log files can be found below "))
    arguments = sys.argv[1:] if args is None else args
    overrides: dict[str, str] = {}
    for argument in arguments:
        name, separator, value = argument.partition(":=")
        if not separator or not name:
            logger.error(f"Expected name:=value, got {argument!r}")
            return 2
        overrides[name] = value
    share = Path(get_package_share_directory("rover_control"))
    service = launch.LaunchService(argv=arguments)
    service.include_launch_description(launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/cnc_launch.py")),
            launch_arguments=overrides.items())
    ]))
    return service.run()
