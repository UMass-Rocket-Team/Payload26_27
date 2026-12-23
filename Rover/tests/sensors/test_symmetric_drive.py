"""Opt-in actuation must match its controller without moving any physical frames."""

import copy
import importlib.util
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import xacro
import yaml

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('symmetric_rover_model', ROOT/'launch/robot_model.py')
model = importlib.util.module_from_spec(spec)
spec.loader.exec_module(model)


def description(enabled):
    mappings = {**model.imu_sensor_mappings(ROOT/'config/sensors/imu.yaml', 'true'),
                **model.lidar_mount_mappings(ROOT/'config/sensors/lidar.yaml', 'true'),
                **model.drive_mappings(enabled)}
    return xacro.process_file(str(ROOT/'models/test_diff_drive_xacro.urdf'), mappings=mappings).toxml()


def test_opt_in_adds_commands_only_and_preserves_geometry_sensors_and_states():
    baseline, candidate = map(ET.fromstring, (description('false'), description('true')))
    commanded = lambda robot: {j.get('name') for j in robot.findall('ros2_control/joint')
                               if j.find('command_interface') is not None}
    assert commanded(baseline) == {'left_wheel_joint', 'right_wheel_joint'}
    assert commanded(candidate) == {j.get('name') for j in candidate.findall('ros2_control/joint')}
    assert len(commanded(candidate)) == 4
    for joint in candidate.findall('ros2_control/joint'):
        if joint.get('name') not in commanded(baseline):
            joint.remove(joint.find('command_interface'))
    # Normalizing XML whitespace makes this a complete parsed-model comparison.
    assert ET.canonicalize(ET.tostring(candidate, encoding='unicode'), strip_text=True) == ET.canonicalize(
        ET.tostring(baseline, encoding='unicode'), strip_text=True)


@pytest.mark.parametrize('localization', [False, True])
def test_derived_controller_has_all_interfaces_and_preserves_limits_and_source(localization):
    source = yaml.safe_load((ROOT/'config/drivetrain/tracked_rover_controllers.yaml').read_text())
    before = copy.deepcopy(source)
    result = model.controller_parameters(description('true'), source,
                                         symmetric_drive=True, localization_odometry=localization)
    assert source == before
    params = result['/**/diff_drive_controller']['ros__parameters']
    assert params['left_wheel_names'] == ['left_wheel_joint', 'left_rear_wheel_joint']
    assert params['right_wheel_names'] == ['right_wheel_joint', 'right_rear_wheel_joint']
    params['left_wheel_names'] = source['/**/diff_drive_controller']['ros__parameters']['left_wheel_names']
    params['right_wheel_names'] = source['/**/diff_drive_controller']['ros__parameters']['right_wheel_names']
    if localization:
        assert params['enable_odom_tf'] is False and params['odom_frame_id'] == 'wheel_odom'
        params['enable_odom_tf'] = True
        params['odom_frame_id'] = 'odom'
    assert result == source


def test_mismatched_model_and_controller_rejected():
    source = yaml.safe_load((ROOT/'config/drivetrain/tracked_rover_controllers.yaml').read_text())
    with pytest.raises(ValueError, match='do not match'):
        model.controller_parameters(description('false'), source,
                                    symmetric_drive=True, localization_odometry=True)


@pytest.mark.parametrize('response', ['0', '0.05', 'nan'])
def test_front_only_response_cannot_be_enabled_with_symmetric_drive(response):
    with pytest.raises(ValueError, match='only handles front joints'):
        model.drive_mappings('true', response)
    assert model.drive_mappings('false', response) == {'experimental_symmetric_drive': 'false'}


def test_invalid_drive_flag_rejected():
    with pytest.raises(ValueError, match='true or false'):
        model.drive_mappings('enabled')
