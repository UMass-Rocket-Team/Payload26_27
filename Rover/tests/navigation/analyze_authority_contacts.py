#!/usr/bin/env python3
"""Offline contact positions and force balance from a completed pivot recording."""

import argparse
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import re
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from google.protobuf import text_format
from gz.msgs10.contacts_pb2 import Contacts

ROOT = Path(__file__).resolve().parents[2]


def analyze(folder):
    summary = json.loads((folder/'pivot-summary.json').read_text())  # Written after shutdown.
    assert (folder/'cleanup.json').is_file()
    start, end = summary['origin']['stamp_ns']/1e9, summary['final_ros_ns']/1e9
    records = {}
    with (folder/'physics-contacts.csv').open() as stream:
        for row in csv.DictReader(stream):
            if start <= float(row['stamp']) <= end:
                records.setdefault(row['link'], []).append(row)
    body = {float(r['stamp']): r for r in records['base_link']}
    spec = importlib.util.spec_from_file_location('contact_calibration', ROOT/'launch/localization/calibration.py')
    calibration = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(calibration)
    robot = ET.parse(folder/'model.urdf').getroot()
    for joint in robot.findall('joint'):
        if joint.get('type') == 'continuous':
            joint.set('type', 'fixed')
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    position = lambda row: np.array([float(row[k]) for k in ('x', 'y', 'z')])
    orientation = lambda row: Rotation.from_quat([float(row[k]) for k in ('qx', 'qy', 'qz', 'qw')])
    result = dict(status='OFFLINE_MEASURED', contact_window_s=[start, end], links={}, force_snapshots=[])
    groups = {'front': [], 'rear': []}
    for link, rows in records.items():
        if link == 'base_link':
            continue
        expected = calibration._base_to_sensor(joints, link)[:3, 3]
        groups['front' if expected[0] > 0 else 'rear'].append(link)
        local = np.array([orientation(body[float(r['stamp'])]).inv().apply(
            position(r)-position(body[float(r['stamp'])])) for r in rows])
        result['links'][link] = dict(rows=len(rows), contact_rows=sum(int(r['contacts']) > 0 for r in rows),
            max_contact_points=max(int(r['points']) for r in rows),
            max_contact_depth_m=max(float(r['max_depth']) for r in rows),
            expected_in_body_m=expected.tolist(),
            max_body_relative_position_error_m=float(np.linalg.norm(local-expected, axis=1).max()))
    result['force_group_definition'] = 'positive/negative body-X contact half, including interior rollers'
    result['force_group_members'] = groups
    raw = folder/'physics-contacts.csv.pbtxt'
    if raw.is_file():
        parts = re.split(r'^stamp: (\S+) link: (\S+)\n', raw.read_text(), flags=re.M)
        by_stamp = {}
        for i in range(1, len(parts), 3):
            stamp, link = float(parts[i]), parts[i+1]
            if stamp not in body or link == 'base_link':
                continue
            message = Contacts()
            text_format.Parse(parts[i+2], message)
            force = np.zeros(3)
            for contact in message.contact:
                for wrench in contact.wrench:
                    v = wrench.body_1_wrench.force
                    force += np.array([v.x, v.y, v.z])
            by_stamp.setdefault(stamp, {})[link] = orientation(body[stamp]).inv().apply(force)
        for stamp, forces in by_stamp.items():
            front = sum((forces[name] for name in groups['front']), np.zeros(3))
            rear = sum((forces[name] for name in groups['rear']), np.zeros(3))
            result['force_snapshots'].append(dict(stamp_s=stamp,
                front_body_force_N=front.tolist(), rear_body_force_N=rear.tolist(),
                front_abs_lateral_per_normal=None if front[2] == 0 else abs(float(front[1]/front[2])),
                rear_abs_lateral_per_normal=None if rear[2] == 0 else abs(float(rear[1]/rear[2]))))
    inputs = [folder/'pivot-summary.json', folder/'model.urdf', folder/'physics-contacts.csv', Path(__file__)]
    if raw.is_file():
        inputs.append(raw)
    result['sha256'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = analyze(args.folder)
    with args.output.open('x') as output:
        output.write(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
