"""Approved distributed-contact proxy: mass/inertia/frame and control contracts."""

import copy
import importlib.util
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, ROOT/path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


model = load('launch/robot_model.py', 'distributed_model')
drive = load('launch/drivetrain_geometry.py', 'distributed_geometry')
ground = load('launch/perception/ground_geometry.py', 'distributed_ground')
footprint = load('launch/perception/footprint_geometry.py', 'distributed_footprint')
calibration = load('launch/localization/calibration.py', 'distributed_calibration')


def inputs():
    source = yaml.safe_load((ROOT/'config/drivetrain/tracked_rover_controllers.yaml').read_text())
    original = model.robot_description(ROOT/'config/sensors/imu.yaml', ROOT/'config/sensors/lidar.yaml')
    return original, model.distributed_description(original, source), source


def aggregate(description):
    robot = ET.fromstring(description)
    for joint in robot.findall('joint'):
        joint.set('type', 'fixed')
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    mass, moment, tensor = 0., np.zeros(3), np.zeros((3, 3))
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        m = float(inertial.find('mass').get('value'))
        raw = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        local = np.array([[raw['ixx'], raw['ixy'], raw['ixz']],
                          [raw['ixy'], raw['iyy'], raw['iyz']],
                          [raw['ixz'], raw['iyz'], raw['izz']]])
        eigen = np.linalg.eigvalsh(local)
        assert min(eigen) > 0 and max(eigen) <= sum(eigen)-max(eigen)+1e-12
        pose = calibration._base_to_sensor(joints, link.get('name')) @ ground.origin(inertial)
        r, p = pose[:3, :3], pose[:3, 3]
        mass += m
        moment += m*p
        tensor += r @ local @ r.T + m*((p @ p)*np.eye(3)-np.outer(p, p))
    return mass, moment/mass, tensor


def test_twelve_positions_velocities_and_disabled_self_collision():
    original, candidate, source = inputs()
    robot = ET.fromstring(candidate)
    groups = drive.contact_groups(candidate)
    assert set(groups) == {'left', 'right'}
    assert all(len(names) == 6 for names in groups.values())
    for side, names in groups.items():
        positions = []
        for name in names:
            joint = robot.find(f"joint[@name='{name}']")
            positions.append(float(joint.find('origin').get('xyz').split()[0]))
            child = joint.find('child').get('link')
            assert robot.find(f"gazebo[@reference='{child}']/selfCollide").text == 'false'
            assert robot.find(f"ros2_control/joint[@name='{name}']/command_interface").get('name') == 'velocity'
        assert sorted(positions) == pytest.approx([-.075, -.045, -.015, .015, .045, .075])
        assert source['/**/diff_drive_controller']['ros__parameters'][side+'_wheel_names'][0] in names
    assert not robot.findall('joint/mimic')


def test_redistribution_preserves_total_mass_center_and_locked_aggregate_inertia():
    original, candidate, _ = inputs()
    before, after = aggregate(original), aggregate(candidate)
    assert after[0] == pytest.approx(before[0], abs=1e-12)
    np.testing.assert_allclose(after[1], before[1], atol=1e-12, rtol=0)
    np.testing.assert_allclose(after[2], before[2], atol=1e-12, rtol=0)
    robot = ET.fromstring(candidate)
    masses = [float(robot.find(f"link[@name='{j.find('child').get('link')}']/inertial/mass").get('value'))
              for j in robot.findall('joint') if j.get('type') == 'continuous']
    assert len(masses) == 12 and sum(masses) == pytest.approx(.100)
    assert masses == pytest.approx([.100/12]*12)
    a, b = ET.fromstring(original), ET.fromstring(candidate)
    for key in ('iyy', 'izz'):
        value = lambda tree: float(tree.find("link[@name='chassis']/inertial/inertia").get(key))
        assert value(b)-value(a) == pytest.approx(.000300)


def test_sensor_transforms_footprint_ground_and_spawn_preserved():
    original, candidate, _ = inputs()
    assert calibration.body_odometry_parameters(candidate) == calibration.body_odometry_parameters(original)
    assert calibration.point_lio_extrinsic_parameters(candidate) == calibration.point_lio_extrinsic_parameters(original)
    np.testing.assert_allclose(footprint.footprint(candidate), footprint.footprint(original), atol=1e-12, rtol=0)
    assert ground.ground_parameters(candidate) == ground.ground_parameters(original)
    assert model.nominal_spawn_height(candidate) == pytest.approx(model.nominal_spawn_height(original))


@pytest.mark.parametrize('localization', [False, True])
def test_controller_groups_derived_without_mutating_or_changing_other_parameters(localization):
    _, candidate, source = inputs()
    saved = copy.deepcopy(source)
    config = model.controller_parameters(candidate, source, symmetric_drive=False,
        localization_odometry=localization, distributed_drive=True)
    assert source == saved
    params = config['/**/diff_drive_controller']['ros__parameters']
    for side, names in drive.contact_groups(candidate).items():
        assert params[side+'_wheel_names'] == names
        params[side+'_wheel_names'] = saved['/**/diff_drive_controller']['ros__parameters'][side+'_wheel_names']
    if localization:
        assert params['enable_odom_tf'] is False and params['odom_frame_id'] == 'wheel_odom'
        params.update(enable_odom_tf=True, odom_frame_id='odom')
    assert config == saved


@pytest.mark.parametrize('fault', ['count', 'side', 'missing_marker', 'missing_collision', 'unequal_radius'])
def test_invalid_contact_model_cannot_supply_support(fault):
    _, candidate, _ = inputs()
    robot = ET.fromstring(candidate)
    control = robot.find("ros2_control/joint[@name='left_support_1_wheel_joint']")
    link = robot.find("link[@name='left_support_1_wheel']")
    if fault == 'count': robot.find(f"ros2_control/hardware/param[@name='{drive.COUNT_PARAMETER}']").text = '5'
    if fault == 'side': control.find(f"param[@name='{drive.SIDE_PARAMETER}']").text = 'unknown'
    if fault == 'missing_marker': control.remove(control.find(f"param[@name='{drive.SIDE_PARAMETER}']"))
    if fault == 'missing_collision': link.remove(link.find('collision'))
    if fault == 'unequal_radius': link.find('collision/geometry/cylinder').set('radius', '.030')
    with pytest.raises(ValueError):
        ground.ground_parameters(ET.tostring(robot))


@pytest.mark.parametrize('response', ['0', '0.05', 'nan'])
def test_front_only_response_rejected_for_distributed_profile(response):
    with pytest.raises(ValueError, match='only handles front joints'):
        model.drive_mappings('false', response, 'true')


def test_profiles_mutually_exclusive_and_input_cannot_be_distributed_twice():
    original, candidate, source = inputs()
    with pytest.raises(ValueError, match='mutually exclusive'):
        model.drive_mappings('true', 'off', 'true')
    with pytest.raises(ValueError, match='original four-roller'):
        model.distributed_description(candidate, source)
    with pytest.raises(ValueError, match='declared model contacts'):
        model.controller_parameters(original, source, symmetric_drive=False,
            localization_odometry=False, distributed_drive=True)
