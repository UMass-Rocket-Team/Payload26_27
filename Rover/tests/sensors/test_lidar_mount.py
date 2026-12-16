"""Run inside the devcontainer: python3 -m pytest Rover/tests/sensors -q."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml

ROVER = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("view_rover", ROVER / "launch/simulation/view_rover_launch.py")
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)
CONFIG = ROVER / "config/sensors/lidar.yaml"
MODEL = ROVER / "models/test_diff_drive_xacro.urdf"


def expand(config=CONFIG, enabled="config"):
    return ET.fromstring(xacro.process_file(str(MODEL), mappings=launch.lidar_mount_mappings(config, enabled)).toxml())


def changed_config(tmp_path, section, key, value):
    config = yaml.safe_load(CONFIG.read_text())
    config[section][key] = value
    path = tmp_path / "lidar.yaml"
    path.write_text(yaml.safe_dump(config))
    return path


def test_disabled_by_default_and_override():
    assert expand().find("link[@name='lidar_link']") is None
    assert expand(enabled="true").find("link[@name='lidar_link']") is not None


def test_fixed_transform_and_collision_clearance():
    robot = expand(enabled="true")
    stand_joint = robot.find("joint[@name='lidar_stand_joint']")
    sensor_joint = robot.find("joint[@name='lidar_joint']")
    assert stand_joint.attrib['type'] == sensor_joint.attrib['type'] == 'fixed'
    assert stand_joint.find('parent').attrib['link'] == 'base_link'
    assert sensor_joint.find('parent').attrib['link'] == 'lidar_stand'
    stand_xyz = [float(v) for v in stand_joint.find('origin').attrib['xyz'].split()]
    sensor_xyz = [float(v) for v in sensor_joint.find('origin').attrib['xyz'].split()]
    assert [a+b for a,b in zip(stand_xyz,sensor_xyz)] == pytest.approx([.075,0,.0825])
    body = [float(v) for v in robot.find("link[@name='chassis']/collision/geometry/box").get('size').split()]
    assert stand_xyz[2] - .030/2 == pytest.approx(body[2]/2)
    assert stand_xyz[2] + .030/2 == pytest.approx(.0825 - .020/2)
    assert .075 + .015 < body[0]/2
    assert .015 < body[1]/2
    for link in ['lidar_stand', 'lidar_link']:
        node = robot.find(f"link[@name='{link}']")
        assert node.find('visual/geometry/cylinder').attrib == node.find('collision/geometry/cylinder').attrib
        inertia = node.find('inertial/inertia').attrib
        assert all(float(inertia[k]) > 0 for k in ['ixx','iyy','izz'])
        assert float(inertia['izz']) <= float(inertia['ixx'])+float(inertia['iyy'])


def test_yaml_changes_propagate_to_model(tmp_path):
    path = changed_config(tmp_path, 'mount', 'x_m', .060)
    robot = expand(path, 'true')
    xyz = robot.find("joint[@name='lidar_stand_joint']/origin").attrib['xyz']
    assert float(xyz.split()[0]) == .060
    path = changed_config(tmp_path, 'housing', 'mass_kg', .060)
    original = expand(enabled='true').find("link[@name='lidar_link']/inertial/inertia")
    modified = expand(path,'true').find("link[@name='lidar_link']/inertial/inertia")
    assert float(modified.attrib['ixx']) == pytest.approx(2*float(original.attrib['ixx']))


def test_existing_description_unchanged_when_mount_added():
    baseline = expand()
    mounted = expand(enabled='true')
    for child in list(mounted):
        if child.attrib.get('reference') == 'lidar_link' or child.attrib.get('name') in {'lidar_stand','lidar_link','lidar_stand_joint','lidar_joint'}:
            mounted.remove(child)
    def canonical(node):
        return (node.tag, sorted(node.attrib.items()), (node.text or '').strip(), [canonical(c) for c in node])
    assert canonical(baseline) == canonical(mounted)


@pytest.mark.parametrize('section,key,value', [
    ('stand','radius_m',0), ('stand','height_m',-.1), ('housing','mass_kg',0),
    ('mount','x_m',float('nan')), ('mount','pitch_rad',float('inf')),
    ('housing','radius_m',True), ('mount','z_m','0.0175'),
])
def test_invalid_configuration_rejected(tmp_path, section, key, value):
    with pytest.raises(ValueError):
        launch.lidar_mount_mappings(changed_config(tmp_path,section,key,value),'true')


@pytest.mark.parametrize('change', ['boolean', 'unknown', 'missing'])
def test_config_structure_errors(tmp_path, change):
    config = yaml.safe_load(CONFIG.read_text())
    if change == 'boolean':
        config['enabled'] = 'false'
    elif change == 'unknown':
        config['stand']['diameter_m'] = .008
    else:
        del config['housing']['mass_kg']
    path = tmp_path / 'lidar.yaml'
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        launch.lidar_mount_mappings(path)


def test_yaml_enabled_and_explicit_disable(tmp_path):
    config = yaml.safe_load(CONFIG.read_text())
    config['enabled'] = True
    path = tmp_path / 'lidar.yaml'
    path.write_text(yaml.safe_dump(config))
    assert expand(path).find("link[@name='lidar_link']") is not None
    assert expand(path, 'false').find("link[@name='lidar_link']") is None
