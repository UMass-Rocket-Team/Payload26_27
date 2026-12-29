"""Opt-in, isolated single-lane controller identity and configuration checks."""
import math
import os
from pathlib import Path

import yaml

from nav2_fixture_config import NAMESPACE, profile

PLUGIN = 'lane_goal_entry::Controller'
SERVER = NAMESPACE + '/controller_server'
ROOT = Path(__file__).resolve().parents[2]


def prefix():
    return Path(os.environ['D_GOAL_ENTRY_PREFIX']).resolve()


def prepare_parameters(out):
    assert prefix() == out/'entry-install'
    params = profile(ROOT)[3]
    server = params[SERVER]['ros__parameters']
    server['odom_topic'] = '/odom'
    server['FollowPath'].update(plugin=PLUGIN, approach_velocity_scaling_dist=.18)
    assert server['stopped'] == dict(plugin='nav2_controller::StoppedGoalChecker',
        xy_goal_tolerance=.05, yaw_goal_tolerance=math.radians(5), stateful=False,
        trans_stopped_velocity=.01, rot_stopped_velocity=.03)
    with (out/'goal-entry.yaml').open('x') as f:
        yaml.safe_dump(params, f, sort_keys=False)


def identity(navigation_prefix):
    from ament_index_python.packages import get_package_prefix
    from clock_bridge_trial import digest
    install = prefix()
    assert install == navigation_prefix.parent.parent/'entry-install'
    assert Path(get_package_prefix('lane_goal_entry')) == install
    src = Path(__file__).with_name('goal_entry')
    xml = install/'share/lane_goal_entry/controller.xml'
    assert digest(xml) == digest(src/'controller.xml')
    library = install/'lib/liblane_goal_entry.so'
    params = install.parent/'goal-entry.yaml'
    files = [Path(__file__), xml, library, params,
             install/'share/ament_index/resource_index/nav2_core__pluginlib__plugin/lane_goal_entry',
             install.parent/'entry-build/test_goal_entry', install.parent/'entry-tests.log',
             Path('/opt/ros/jazzy/lib/libnav2_regulated_pure_pursuit_controller.so'),
             Path('/opt/ros/jazzy/lib/nav2_controller/controller_server')]
    files.extend(src/name for name in ('package.xml', 'CMakeLists.txt', 'controller.cpp',
                                       'controller.xml', 'entry.hpp', 'test_goal_entry.cpp'))
    return dict(plugin=PLUGIN, library=str(library), parameters=digest(params),
                files={str(p):digest(p) for p in files})


def verify_live(process, expected, parameters):
    maps = Path('/proc', str(process.pid), 'maps').read_text().splitlines()
    assert any(line.endswith(' ' + expected['library']) for line in maps)
    live = parameters(SERVER, 'goal-entry-live')
    server = yaml.safe_load((prefix().parent/'goal-entry.yaml').read_text())[SERVER]['ros__parameters']
    for group in ('FollowPath', 'stopped', 'progress'):
        for key, value in server[group].items():
            assert live[group+'.'+key] == value, (group, key)
    for key in ('controller_plugins', 'goal_checker_plugins', 'progress_checker_plugins', 'odom_topic'):
        assert live[key] == server[key], key
