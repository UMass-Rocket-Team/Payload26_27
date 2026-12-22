import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

ROVER=Path(__file__).resolve().parents[2]


def load(path, name):
    spec=importlib.util.spec_from_file_location(name,path)
    result=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


geometry=load(ROVER/'launch/perception/model_geometry.py','tested_geometry')
model=load(ROVER/'launch/robot_model.py','tested_model')


def test_full_model_includes_visual_belts_rotating_markers_and_mounts():
    description=model.robot_description(ROVER/'config/sensors/imu.yaml',ROVER/'config/sensors/lidar.yaml')
    result=geometry.geometry_parameters(description)
    assert len(result['geometry.ids'])==21
    frames=[result[f'geometry.{key}.frame'] for key in result['geometry.ids']]
    assert set(frames)=={'chassis','left_track','right_track','left_wheel','right_wheel',
                         'left_rear_wheel','right_rear_wheel','lidar_stand','lidar_link'}
    assert frames.count('chassis')==1  # Duplicate visual/collision are deduplicated.
    assert frames.count('left_track')==3
    assert frames.count('left_wheel')==3
    for key in result['geometry.ids']:
        assert len(result[f'geometry.{key}.rotation'])==9


@pytest.mark.parametrize('fault',['mesh','negative','nan','disconnected','moving_type'])
def test_unsupported_geometry_is_not_silently_omitted(fault):
    robot=ET.fromstring('<robot><link name="base_link"/><link name="body"><visual><geometry><box size="1 1 1"/></geometry></visual></link><joint name="j" type="fixed"><parent link="base_link"/><child link="body"/></joint></robot>')
    if fault=='mesh':
        shape=robot.find('link/visual/geometry/box'); shape.tag='mesh'
    if fault=='negative': robot.find('link/visual/geometry/box').set('size','1 -1 1')
    if fault=='nan': robot.find('link/visual/geometry/box').set('size','nan 1 1')
    if fault=='disconnected': robot.remove(robot.find('joint'))
    if fault=='moving_type': robot.find('joint').set('type','prismatic')
    with pytest.raises(ValueError): geometry.geometry_parameters(ET.tostring(robot))
