#!/usr/bin/env python3
"""Static three-profile SDF/inertia audit. Starts no ROS or simulation actors."""

import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tests/sensors'))
from test_distributed_drive import aggregate, model, ground, footprint, calibration


def normalized(description):
    robot = ET.fromstring(description)
    for node in robot.findall("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters"):
        node.text = 'CONTROLLER_PATH'
    return ET.canonicalize(ET.tostring(robot, encoding='unicode'), strip_text=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--original-model', type=Path, help='optional retained original-profile model to compare')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    source = yaml.safe_load((ROOT/'config/drivetrain/tracked_rover_controllers.yaml').read_text())
    baseline = model.robot_description(ROOT/'config/sensors/imu.yaml', ROOT/'config/sensors/lidar.yaml')
    documents = {'original': baseline, 'distributed': model.distributed_description(baseline, source)}
    symmetric = ET.fromstring(baseline)
    for side in ('left', 'right'):
        front = symmetric.find(f"ros2_control/joint[@name='{side}_wheel_joint']/command_interface")
        symmetric.find(f"ros2_control/joint[@name='{side}_rear_wheel_joint']").insert(0, copy.deepcopy(front))
    documents['symmetric'] = ET.tostring(symmetric, encoding='unicode')
    results = {}
    if args.original_model:
        assert normalized(baseline) == normalized(args.original_model.read_text())
        results['original_matches_retained_model'] = True
    reference = aggregate(baseline)
    for label, text in documents.items():
        folder = args.output/label
        folder.mkdir()
        config = model.controller_parameters(text, source, symmetric_drive=label=='symmetric',
            distributed_drive=label=='distributed', localization_odometry=True)
        path = folder/'controllers.yaml'
        path.write_text(yaml.safe_dump(config))
        robot = ET.fromstring(text)
        robot.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters").text = str(path.resolve())
        urdf = folder/'model.urdf'
        urdf.write_text(ET.tostring(robot, encoding='unicode'))
        expanded = subprocess.run(['gz', 'sdf', '-p', str(urdf)], capture_output=True, text=True)
        (folder/'expand.stderr').write_text(expanded.stderr)
        expanded.check_returncode()
        sdf = folder/'model.sdf'
        sdf.write_text(expanded.stdout)
        checked = subprocess.run(['gz', 'sdf', '-k', str(sdf)], capture_output=True, text=True)
        (folder/'check.log').write_text(checked.stdout+checked.stderr)
        checked.check_returncode()
        assert checked.stdout.strip() == 'Valid.'
        stats = subprocess.run(['gz', 'sdf', '--inertial-stats', str(sdf)], capture_output=True, text=True)
        (folder/'inertial-stats.log').write_text(stats.stdout+stats.stderr)
        stats.check_returncode()
        native = ET.fromstring(expanded.stdout).find('model')
        assert native.find('link').get('name') == 'base_link'
        if label == 'distributed':
            wheels = [link for link in native.findall('link') if link.get('name').endswith('_wheel')]
            assert len(wheels) == 12
            for link in wheels:
                assert link.find('self_collide').text in ('0', 'false')
        quantities = aggregate(text)
        assert abs(quantities[0]-reference[0]) < 1e-12
        np.testing.assert_allclose(quantities[1], reference[1], atol=1e-12, rtol=0)
        np.testing.assert_allclose(quantities[2], reference[2], atol=1e-12, rtol=0)
        params = config['/**/diff_drive_controller']['ros__parameters']
        results[label] = dict(sdf_valid=True, mass_kg=quantities[0], com_m=quantities[1].tolist(),
            locked_inertia_about_base_kg_m2=quantities[2].tolist(), ground=ground.ground_parameters(text),
            footprint=footprint.footprint(text), body_mount=calibration.body_odometry_parameters(text),
            sides={s:params[s+'_wheel_names'] for s in ('left', 'right')},
            urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest())
    (args.output/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
    print('PASS: three profiles SDF-valid, aggregate inertial quantities equal; twelve explicit self-collision exclusions')


if __name__ == '__main__':
    main()
