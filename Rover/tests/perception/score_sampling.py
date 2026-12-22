#!/usr/bin/env python3
"""Score all observed sampling-study raw stamps, including processing/observer gaps.

Supports debug-off trials. Uses native truth offline, never for runtime control.
Region matches are not simulator object IDs or per-cloud costmap admission.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from classification_sim_audit import xyz
from lawnmower_scenario import visible
from score_validation import interpolator
from test_model_geometry import ROVER, load, model
from validation_metrics import matches, distribution
import yaml


def analyze(folder):
    read=lambda name:json.loads((folder/name).read_text())
    measurements=read('measurements.json');window=measurements['window']
    start,end=window['start_sim_ns'],window['end_sim_ns']
    scene=read('scene.json');assert scene['stage']=='sampling'
    truth,bounds=interpolator(read('native-scene-poses.json'))
    config=yaml.safe_load((folder/'lidar.yaml').read_text())
    imu=folder/'imu.yaml'
    description=model.robot_description(imu if imu.exists() else ROVER/'config/sensors/imu.yaml',folder/'lidar.yaml')
    joints={j.find('child').get('link'):j for j in ET.fromstring(description).findall('joint')}
    sensor=load(ROVER/'launch/localization/calibration.py','sampling_calibration')._base_to_sensor(joints,'lidar_link')
    stats=read('scan-results.json');targets=[o for o in scene['objects'] if o['role']=='target']
    rows=[];unmatched=[]
    for path in sorted((folder/'raw').glob('*.cdr'),key=lambda p:int(p.stem)):
        ns=int(path.stem)
        if not start<=ns<=end or not bounds[0]<=ns<=bounds[1]:continue
        p,r=truth(ns)
        def decode(path):
            cloud=deserialize_message(path.read_bytes(),PointCloud2)
            return r.apply(xyz(cloud)@sensor[:3,:3].T+sensor[:3,3])+p
        raw=decode(path);out=folder/'obstacle'/path.name
        obstacle=decode(out) if out.exists() else None
        stat=stats.get(str(ns))
        valid=stat is not None and bool(stat['values']['valid'])
        world_from_sensor=r.as_matrix()@sensor[:3,:3]
        origin=r.apply(sensor[:3,3])+p
        if obstacle is not None:
            assigned=np.zeros(len(obstacle),dtype=bool)
            for obj in scene['objects']:assigned |= matches(obstacle,obj)
            body=r.inv().apply(obstacle-p)
            near=np.linalg.norm(body[:,:2],axis=1)<=1.2
            unmatched.append(dict(stamp_ns=ns,total=int((~assigned).sum()),near=int((~assigned&near).sum())))
        for target in targets:
            nhits=int(matches(raw,target).sum())
            confirmed=int(matches(obstacle,target).sum()) if obstacle is not None else None
            reason=('processing_or_observer_incomplete' if not valid or confirmed is None else
                    'confirmed' if confirmed else 'no_raw_measurement' if not nhits else 'height_or_support_rejected')
            rows.append(dict(stamp_ns=ns,target=target['name'],raw=nhits,confirmed=confirmed,outcome=reason,
                geometrically_visible=visible(origin,world_from_sensor,target,scene['objects'],config['scan'])))
    report=dict(collection=measurements['result'],debug_clouds=measurements['debug_clouds'],
        phase_deg=scene['phase_deg'],scan=config['scan'],observed_raw_stamps=len({r['stamp_ns'] for r in rows}),
        scan_reasons=measurements['scan_reasons'],rates=measurements['rates'],
        timing_ms=measurements['timing_ms'],real_time_factor=measurements['real_time_factor'],targets=[],
        unpaired_raw_observer_stamps=measurements['unpaired_raw_observer_stamps'],
        unmatched_confirmed_points=distribution([r['total'] for r in unmatched]),
        unmatched_confirmed_within_1p2m_body_radius=distribution([r['near'] for r in unmatched]),
        limitation='Two static placements, repeated scans; not universal detection/safety acceptance. Incomplete processing/observers remain in denominators. Near unmatched means body radius <=1.2m, not padded footprint clearance.')
    for target in targets:
        selected=[r for r in rows if r['target']==target['name']]
        report['targets'].append(dict(**target,scans=len(selected),outcomes=dict(Counter(r['outcome'] for r in selected)),
            geometrically_visible_scans=sum(r['geometrically_visible'] for r in selected),
            confirmed_scans=sum(r['outcome']=='confirmed' for r in selected),
            never_confirmed=not any(r['outcome']=='confirmed' for r in selected)))
    health=read('health-diagnostics.json')
    report['health_states']={name:dict(Counter(r['values']['state'] for r in health if r['name']==name and start<=r['stamp_ns']<=end))
                             for name in ['perception/pipeline','perception/costmap']}
    (folder/'sampling-summary.json').write_text(json.dumps(report,indent=2)+'\n')
    (folder/'sampling-events.json').write_text(json.dumps(rows)+'\n')
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('folder',type=Path)
    args=parser.parse_args();print(json.dumps(analyze(args.folder.resolve()),indent=2))
