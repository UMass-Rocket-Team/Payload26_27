#!/usr/bin/env python3
"""Offline D baseline audit; expands/validates geometry without launching actors.

The reference alternatives are analytic calculations, not candidate simulations.
Run inside the sourced Jazzy container, using a new --output directory.
"""

import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]


def module(relative, name):
    spec = importlib.util.spec_from_file_location(name, ROOT / relative)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def audit(output):
    output.mkdir(parents=True, exist_ok=False)
    model = module('launch/robot_model.py', 'd_geometry_model')
    calibration = module('launch/localization/calibration.py', 'd_geometry_calibration')
    footprint = module('launch/perception/footprint_geometry.py', 'd_geometry_footprint')
    ground = module('launch/perception/ground_geometry.py', 'd_geometry_ground')
    description = model.robot_description(ROOT / 'config/sensors/imu.yaml',
                                          ROOT / 'config/sensors/lidar.yaml')
    urdf = output / 'model.urdf'
    urdf.write_text(description)
    commands = []

    def run(argv, stem):
        result = subprocess.run(argv, capture_output=True, text=True)
        (output / (stem + '.stdout')).write_text(result.stdout)
        (output / (stem + '.stderr')).write_text(result.stderr)
        commands.append(dict(argv=argv, returncode=result.returncode))
        (output / 'commands.json').write_text(json.dumps(commands, indent=2) + '\n')
        result.check_returncode()
        return result.stdout

    sdf_path = output / 'model.sdf'
    sdf_path.write_text(run(['gz', 'sdf', '-p', str(urdf)], 'sdf-expand'))
    validation = run(['gz', 'sdf', '-k', str(sdf_path)], 'sdf-check')
    if 'valid' not in validation.lower() or 'error' in validation.lower():
        raise ValueError('Inspect SDF check output; no unambiguous validation result')
    robot = ET.fromstring(description)
    sdf = ET.parse(sdf_path).find('model')
    canonical = sdf.get('canonical_link') or sdf.find('link').get('name')
    if canonical != 'base_link':
        raise ValueError('Native model origin is not the expected base_link')
    base_pose = sdf.find("link[@name='base_link']/pose")
    if base_pose is not None and (base_pose.get('relative_to', '__model__') != '__model__'
                                 or any(map(float, base_pose.text.split()))):
        raise ValueError('Nonidentity model/base transform requires another audit')
    # Zero-angle transforms include continuous roller joints for geometry only.
    fixed = ET.fromstring(description)
    for joint in fixed.findall('joint'):
        if joint.get('type') == 'continuous':
            joint.set('type', 'fixed')
    joints = {j.find('child').get('link'): j for j in fixed.findall('joint')}
    params = yaml.safe_load((ROOT / 'config/drivetrain/tracked_rover_controllers.yaml').read_text())
    drive = params['/**/diff_drive_controller']['ros__parameters']
    tracking = yaml.safe_load((ROOT / 'config/navigation/tracking.yaml').read_text())
    selected = drive['left_wheel_names'] + drive['right_wheel_names']
    controls = robot.findall('ros2_control/joint')
    commanded = [j.get('name') for j in controls if j.findall('command_interface')]
    if set(commanded) != set(selected):
        raise ValueError('Controller joint list does not match exposed commands')
    rollers = []
    for control in controls:
        name = control.get('name')
        joint = robot.find(f"joint[@name='{name}']")
        child = joint.find('child').get('link')
        position = calibration._base_to_sensor(joints, child)[:3, 3]
        sdf_joint = sdf.find(f"joint[@name='{name}']")
        pose = sdf_joint.find('pose')
        if pose.get('relative_to') != 'base_link':
            raise ValueError('SDF joint pose needs explicit frame resolution')
        sdf_pose = np.array(list(map(float, pose.text.split())))
        np.testing.assert_allclose(sdf_pose[:3], position, atol=1e-12, rtol=0)
        collision = robot.find(f"link[@name='{child}']/collision/geometry/cylinder")
        radius = float(collision.get('radius'))
        if not math.isclose(radius, drive['wheel_radius'], abs_tol=1e-12):
            raise ValueError('Controller/model radius mismatch')
        surface = sdf.find(f"link[@name='{child}']/collision/surface/friction/ode")
        rollers.append(dict(joint=name, position_m=position.tolist(), radius_m=radius,
                            commands=[c.get('name') for c in control.findall('command_interface')],
                            states=[s.get('name') for s in control.findall('state_interface')],
                            sdf_friction={c.tag: c.text for c in surface}))
    left, right = [next(r for r in rollers if r['joint'] == drive[key][0])
                   for key in ('left_wheel_names', 'right_wheel_names')]
    separation = abs(left['position_m'][1] - right['position_m'][1])
    if not math.isclose(separation, drive['wheel_separation'], abs_tol=1e-12):
        raise ValueError('Controller/model separation mismatch')
    axle = np.mean([r['position_m'] for r in rollers if r['commands']], axis=0)
    a = float(np.linalg.norm(axle[:2]))
    polygon = np.array(footprint.footprint(description))
    shifted = polygon - axle[:2]
    sensors = {sensor: calibration._base_to_sensor(joints, sensor).tolist()
               for sensor in ('imu_link', 'lidar_link')}
    result = dict(
        status='BASELINE_AUDIT_ONLY', runtime_changed=False, simulated_candidate=False,
        sdf_validation=validation.strip(), canonical_link=canonical,
        rollers=rollers, drive_axle_in_base_m=axle.tolist(),
        wheel_separation_m=separation, sensor_transforms=sensors,
        body_projection=calibration.body_odometry_parameters(description),
        lidar_imu_extrinsics=calibration.point_lio_extrinsic_parameters(description),
        ground=ground.ground_parameters(description), spawn_height_m=model.nominal_spawn_height(description),
        footprint_xy_m=polygon.tolist(),
        centered_spin_radius_m=float(np.linalg.norm(polygon, axis=1).max()),
        axle_referenced_footprint_bounds_m=[shifted.min(axis=0).tolist(), shifted.max(axis=0).tolist()],
        axle_spin_radius_m=float(np.linalg.norm(shifted, axis=1).max()),
        analytic_fixed_axle=dict(
            assumptions='Planar rigid body, fixed front axle, zero initial endpoint error; no slip model',
            body_chord_for_90deg_m=2*a*math.sin(math.pi/4),
            position_tolerance_m=tracking['position_tolerance_m'],
            max_offset_for_90deg_chord_one_position_tolerance_m=(
                tracking['position_tolerance_m']/(2*math.sin(math.pi/4))),
            configured_spin_radps=tracking['spin_radps'],
            body_lateral_mps_at_configured_positive_spin=-float(axle[0])*tracking['spin_radps']),
    )
    sources = [Path(__file__), *sorted((ROOT / 'models').rglob('*.urdf')),
               *sorted((ROOT / 'models').rglob('*.xacro')),
               ROOT / 'config/drivetrain/tracked_rover_controllers.yaml',
               ROOT / 'config/sensors/imu.yaml', ROOT / 'config/sensors/lidar.yaml',
               ROOT / 'config/navigation/tracking.yaml',
               ROOT / 'src/rover_sim_response/response.cpp',
               ROOT / 'src/rover_localization/include/rover_localization/odometry.hpp',
               *[ROOT / p for p in ('launch/robot_model.py', 'launch/localization/calibration.py',
                  'launch/perception/footprint_geometry.py', 'launch/perception/model_geometry.py',
                  'launch/perception/ground_geometry.py')]]
    result['source_sha256'] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                               for p in sources}
    (output / 'audit.json').write_text(json.dumps(result, indent=2) + '\n')
    (output / 'invocation.json').write_text(json.dumps(dict(argv=sys.argv, cwd=str(Path.cwd())), indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    audit(parser.parse_args().output.resolve())
