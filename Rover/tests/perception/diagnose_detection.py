#!/usr/bin/env python3
"""Separate observed height/support failures in a preserved movement recording.

Native poses label known target regions offline only. Counts are observations,
not independent detection trials. Geometric labels use the existing 5 mm band.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scipy.spatial import cKDTree

from classification_sim_audit import xyz
from score_validation import interpolator
from test_model_geometry import ROVER, load, model
from validation_metrics import matches, distribution


def support_failure(points, candidate_mask, target_mask, radius=.04, minimum=2):
    """Use all distinct candidates as neighbors, as the production classifier does."""
    unique = np.unique(points[candidate_mask], axis=0)
    target = points[candidate_mask & target_mask]
    if not len(target):
        return 'no_point_above_15mm', None
    counts = cKDTree(unique).query_ball_point(target, radius, return_length=True)
    if np.any(counts >= minimum):
        return 'supported_candidate', None
    if len(unique) < minimum:
        return 'isolated_candidate', None
    distance = cKDTree(unique).query(target, k=minimum)[0][:, -1]
    return 'neighbors_beyond_40mm', float(distance.min())


def analyze(folder):
    read = lambda name: json.loads((folder/name).read_text())
    scene = read('scene.json')
    truth, bounds = interpolator(read('native-scene-poses.json'))
    imu = folder/'imu.yaml'
    description = model.robot_description(imu if imu.exists() else ROVER/'config/sensors/imu.yaml', folder/'lidar.yaml')
    joints = {j.find('child').get('link'): j for j in ET.fromstring(description).findall('joint')}
    sensor = load(ROVER/'launch/localization/calibration.py', 'detection_calibration')._base_to_sensor(joints, 'lidar_link')
    height = load(ROVER/'launch/perception/ground_geometry.py', 'detection_ground').ground_parameters(description)['ground.support_height_m']
    events = read('lawnmower-events.json')
    events = [e for e in events if e['geometrically_visible'] and e['near_field']]
    by_stamp = {}
    for event in events:
        by_stamp.setdefault(event['stamp_ns'], []).append(event)
    targets = {o['name']: o for o in scene['objects'] if o['role'] == 'target'}
    rows = []
    for ns, selected in sorted(by_stamp.items()):
        if not bounds[0] <= ns <= bounds[1]:
            continue
        path = folder/'filtered'/f'{ns}.cdr'
        if not path.exists():
            for event in selected:
                rows.append(dict(stamp_ns=ns, target=event['target'], reason='processing_or_observer_incomplete'))
            continue
        cloud = deserialize_message(path.read_bytes(), PointCloud2)
        points = xyz(cloud) @ sensor[:3, :3].T + sensor[:3, 3]
        p, r = truth(ns)
        world = r.apply(points) + p
        candidates = points[:, 2] + height > .015
        for event in selected:
            name = event['target']
            mask = matches(world, targets[name])
            if event['outcome'] == 'observer_incomplete' or event['outcome'].startswith('processing_rejected:'):
                reason, distance = 'processing_or_observer_incomplete', None
            elif event['hits']['obstacle']:
                reason, distance = 'confirmed', None
            elif not event['hits']['raw']:
                reason, distance = 'no_raw_measurement', None
            elif not mask.any():
                reason, distance = 'removed_by_A', None
            else:
                reason, distance = support_failure(points, candidates, mask)
            rows.append(dict(stamp_ns=ns, target=name, reason=reason,
                             nearest_required_neighbor_m=distance,
                             above_15mm_points=int((mask & candidates).sum()),
                             max_measured_height_m=float((points[mask, 2]+height).max()) if mask.any() else None))
    report = dict(scope='Visible scans with padded footprint clearance <=1m, same full recording; no truth supplied to runtime.', targets=[])
    for name in targets:
        selected = [r for r in rows if r['target'] == name]
        report['targets'].append(dict(name=name, scans=len(selected), reasons=dict(Counter(r['reason'] for r in selected)),
            nearest_required_neighbor_m=distribution([r['nearest_required_neighbor_m'] for r in selected if r.get('nearest_required_neighbor_m') is not None])))
    (folder/'detection-diagnosis.json').write_text(json.dumps(report, indent=2)+'\n')
    (folder/'detection-diagnosis-rows.json').write_text(json.dumps(rows)+'\n')
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.folder.resolve()), indent=2))
