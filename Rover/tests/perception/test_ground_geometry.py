"""Support extraction has no independent dimension/offset configuration."""
import xml.etree.ElementTree as ET

import pytest
import yaml

from test_model_geometry import ROVER, load, model

ground = load(ROVER/'launch/perception/ground_geometry.py', 'tested_ground')


def description():
    return model.robot_description(ROVER/'config/sensors/imu.yaml', ROVER/'config/sensors/lidar.yaml')


def test_current_support_matches_collision_spawn_not_lidar_height():
    text = description()
    result = ground.ground_parameters(text)
    assert result == {'ground.frame': 'base_link', 'ground.support_height_m': pytest.approx(.0525)}
    assert result['ground.support_height_m'] == pytest.approx(model.nominal_spawn_height(text, drop_m=0))


def test_mount_only_change_preserves_ground_reference(tmp_path):
    sensor = yaml.safe_load((ROVER/'config/sensors/lidar.yaml').read_text())
    sensor['mount'].update(x_m=.060, y_m=-.010, z_m=.0525, roll_rad=.1, pitch_rad=-.15, yaw_rad=.5)
    path = tmp_path/'lidar.yaml'; path.write_text(yaml.safe_dump(sensor))
    changed = model.robot_description(ROVER/'config/sensors/imu.yaml', path)
    assert ground.ground_parameters(changed) == ground.ground_parameters(description())


@pytest.mark.parametrize('change', ['radius', 'joint_origin', 'collision_origin', 'body_transform'])
def test_support_changes_follow_model_transforms(change):
    robot = ET.fromstring(description())
    before = ground.ground_parameters(ET.tostring(robot))['ground.support_height_m']
    for frame in ground.CONTACT_LINKS:
        link = robot.find(f"link[@name='{frame}']")
        joint = robot.find(f"joint/child[@link='{frame}']/..")
        if change == 'radius': link.find('collision/geometry/cylinder').set('radius', '.0305')
        if change == 'joint_origin':
            node = joint.find('origin'); xyz = node.get('xyz').split(); xyz[2] = str(float(xyz[2])-.003)
            node.set('xyz', ' '.join(xyz))
        if change == 'collision_origin': link.find('collision/origin').set('xyz', '0 .002 0')  # Along spin axis: no height change.
    if change == 'body_transform':
        joint = robot.find("joint/child[@link='chassis']/..")
        node = joint.find('origin')
        if node is None: node = ET.SubElement(joint, 'origin')
        node.set('xyz', '0 0 -.003')
    text = ET.tostring(robot)
    result = ground.ground_parameters(text)['ground.support_height_m']
    assert result == pytest.approx(before+(0 if change == 'collision_origin' else .003))
    assert result == pytest.approx(model.nominal_spawn_height(text, drop_m=0))


@pytest.mark.parametrize('fault', ['missing', 'extra', 'unequal', 'tilted', 'eccentric', 'axis',
                                    'lower_body', 'bad_dimension', 'disconnected', 'moving_ancestor', 'collinear'])
def test_ambiguous_support_fails_instead_of_guessing(fault):
    robot = ET.fromstring(description())
    link = robot.find("link[@name='left_wheel']")
    joint = robot.find("joint/child[@link='left_wheel']/..")
    if fault == 'missing': link.remove(link.find('collision'))
    if fault == 'extra': link.append(ET.fromstring(ET.tostring(link.find('collision'))))
    if fault == 'unequal': link.find('collision/geometry/cylinder').set('radius', '.028')
    if fault == 'tilted': link.find('collision/origin').set('rpy', '1.4 0 0')
    if fault == 'eccentric': link.find('collision/origin').set('xyz', '0 0 .001')
    if fault == 'axis': joint.find('axis').set('xyz', '1 0 0')
    if fault == 'lower_body': robot.find("link[@name='chassis']/collision/geometry/box").set('size', '.225 .085 .2')
    if fault == 'bad_dimension': link.find('collision/geometry/cylinder').set('radius', 'nan')
    if fault == 'disconnected': robot.remove(joint)
    if fault == 'moving_ancestor': robot.find("joint/child[@link='chassis']/..").set('type', 'continuous')
    if fault == 'collinear':
        for frame in ground.CONTACT_LINKS:
            node = robot.find(f"joint/child[@link='{frame}']/../origin")
            xyz = node.get('xyz').split(); xyz[1] = '0'; node.set('xyz', ' '.join(xyz))
    with pytest.raises(ValueError): ground.ground_parameters(ET.tostring(robot))
