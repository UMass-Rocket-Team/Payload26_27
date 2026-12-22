"""Design-team dimensions and dependent simulation geometry/placement contracts."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

ROVER = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("geometry_rover_model", ROVER/"launch/robot_model.py")
model = importlib.util.module_from_spec(spec)
spec.loader.exec_module(model)


def expanded():
    return xacro.process_file(str(ROVER/"models/test_diff_drive_xacro.urdf")).toxml()


def test_design_body_contact_span_clearance_and_controller_agree():
    robot = ET.fromstring(expanded())
    body = list(map(float, robot.find("link[@name='chassis']/collision/geometry/box").get("size").split()))
    assert body == pytest.approx([.225, .085, .085])
    controller = yaml.safe_load((ROVER/"config/drivetrain/tracked_rover_controllers.yaml").read_text())["/**/diff_drive_controller"]["ros__parameters"]
    positions = {}
    for side in ("left", "right"):
        for suffix in ("", "_rear"):
            name = side+suffix+"_wheel"
            positions[name] = list(map(float, robot.find(f"joint[@name='{name}_joint']/origin").get("xyz").split()))
            radius = float(robot.find(f"link[@name='{name}']/collision/geometry/cylinder").get("radius"))
            assert radius == pytest.approx(controller["wheel_radius"])
            assert -body[2]/2 - (positions[name][2]-radius) == pytest.approx(.010)
        assert positions[side+"_wheel"][0]-positions[side+"_rear_wheel"][0] == pytest.approx(.150)
        track_box = robot.find(f"link[@name='{side}_track']/visual/geometry/box")
        assert list(map(float, track_box.get("size").split())) == pytest.approx([.150, .020, .055])
        track_origin = robot.find(f"joint[@name='{side}_track_joint']/origin")
        assert float(track_origin.get("xyz").split()[2]) == pytest.approx(positions[side+"_wheel"][2])
    assert positions["left_wheel"][1]-positions["right_wheel"][1] == pytest.approx(.109)
    assert controller["wheel_separation"] == pytest.approx(.109)
    assert model.nominal_spawn_height(expanded()) == pytest.approx(.055)


def test_two_driven_two_passive_rollers_and_valid_inertia():
    robot = ET.fromstring(expanded())
    control = robot.find("ros2_control")
    assert {j.get("name") for j in control.findall("joint") if j.find("command_interface") is not None} == {
        "left_wheel_joint", "right_wheel_joint"}
    assert len(control.findall("joint")) == 4
    assert not robot.findall("joint/mimic")
    assert not robot.findall("link[@name='left_track']/collision")
    assert not robot.findall("link[@name='right_track']/collision")
    masses = []
    for inertial in robot.findall("link/inertial"):
        masses.append(float(inertial.find("mass").get("value")))
        i = {k: float(v) for k, v in inertial.find("inertia").attrib.items()}
        eigenvalues = np.linalg.eigvalsh([[i["ixx"], i["ixy"], i["ixz"]],
                                        [i["ixy"], i["iyy"], i["iyz"]],
                                        [i["ixz"], i["iyz"], i["izz"]]])
        assert np.isfinite(eigenvalues).all() and min(eigenvalues) > 0
        assert max(eigenvalues) <= sum(eigenvalues)-max(eigenvalues)+1e-12
    assert sum(masses) == pytest.approx(.700)


def test_changed_support_geometry_changes_spawn_without_launch_edits():
    robot = ET.fromstring(expanded())
    robot.find("link[@name='left_wheel']/collision/geometry/cylinder").set("radius", ".035")
    assert model.nominal_spawn_height(ET.tostring(robot)) == pytest.approx(.0625)


@pytest.mark.parametrize("shape,origin,expected", [
    ('<box size="2 4 6"/>', 'xyz="0 0 -1"', 4.0025),
    ('<box size="2 4 6"/>', 'rpy="0 1.5707963267948966 0"', 1.0025),
    ('<cylinder radius="2" length="6"/>', '', 3.0025),
    ('<cylinder radius="2" length="6"/>', 'rpy="1.5707963267948966 0 0"', 2.0025),
    ('<sphere radius="2"/>', 'xyz="0 0 -1"', 3.0025),
])
def test_spawn_respects_primitive_collision_origins(shape, origin, expected):
    description = f'<robot name="fixture"><link name="base_link"><collision><origin {origin}/><geometry>{shape}</geometry></collision></link></robot>'
    assert model.nominal_spawn_height(description) == pytest.approx(expected)


def test_spawn_respects_joint_chain_translation_and_rotation():
    description = '''<robot name="fixture"><link name="base_link"/>
      <joint name="mount" type="fixed"><parent link="base_link"/><child link="support"/>
        <origin xyz="0 0 -1" rpy="0 1.5707963267948966 0"/></joint>
      <link name="support"><collision><geometry><box size="2 4 6"/></geometry></collision></link>
      </robot>'''
    assert model.nominal_spawn_height(description) == pytest.approx(2.0025)


@pytest.mark.parametrize("geometry", ['<mesh filename="unknown.stl"/>', '<box size="1 -1 1"/>',
                                      '<sphere radius="nan"/>', '<box size="1 1"/>'])
def test_spawn_rejects_unsupported_or_invalid_shapes(geometry):
    description = f'<robot name="fixture"><link name="base_link"><collision><geometry>{geometry}</geometry></collision></link></robot>'
    with pytest.raises(ValueError):
        model.nominal_spawn_height(description)


def test_spawn_rejects_missing_collision_and_invalid_drop():
    with pytest.raises(ValueError, match="collision geometry"):
        model.nominal_spawn_height('<robot name="fixture"><link name="base_link"/></robot>')
    for drop in (-1, float("nan")):
        with pytest.raises(ValueError, match="Spawn drop"):
            model.nominal_spawn_height(expanded(), drop)
