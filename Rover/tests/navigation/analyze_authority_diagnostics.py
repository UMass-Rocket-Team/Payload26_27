#!/usr/bin/env python3
"""Offline analyses for D clock callback order, upstream twist and pivot frame."""

import argparse
import bisect
import importlib.util
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]


def read(folder,name):
    return json.loads((folder/(name+'.json')).read_text())


def clock(folder):
    receipts,clocks=read(folder,'selector-receipts'),read(folder,'selector-clock')
    publications=read(folder,'source_publications')
    times=[r['monotonic_ns'] for r in clocks]
    faults=[]
    for row in receipts:
        if row['armed_before'] and not row['armed_after']:
            i=bisect.bisect_right(times,row['monotonic_ns'])
            next_clock=next((c for c in clocks[i:] if c['stamp_ns']>=row['stamp_ns']),None)
            faults.append(dict(receipt=row,following_clock=next_clock,
                source_publication=next((p for p in publications if p['ros_ns']==row['stamp_ns']),None),
                clock_catchup_wall_ms=None if next_clock is None else (next_clock['monotonic_ns']-row['monotonic_ns'])/1e6))
    return dict(status='OBSERVED',source_messages=len(receipts),clock_callbacks=len(clocks),faults=faults)


def route(folder):
    poses,upstream,states=read(folder,'poses'),read(folder,'upstream'),read(folder,'states')
    spec=importlib.util.spec_from_file_location('d_diagnostic_calibration',ROOT/'launch/localization/calibration.py')
    calibration=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(calibration)
    description=(folder/'model.urdf').read_text()
    mounting=calibration.body_odometry_parameters(description)
    rotation=np.array(mounting['imu_to_base_rotation']).reshape(3,3).T
    translation=np.array(mounting['imu_to_base_translation'])
    inputs={row['stamp_ns']:row for row in upstream}
    projection_errors=[]
    for row in poses:
        if row['ros_ns'] not in inputs:
            continue
        enriched=inputs[row['ros_ns']]
        expected=rotation@(np.array(enriched['linear'])+np.cross(enriched['angular'],translation))
        projection_errors.append(float(np.linalg.norm(expected-row['linear'])))
    robot=ET.fromstring(description)
    joints={j.find('child').get('link'):j for j in robot.findall('joint')}
    drive=[]
    for side in ('left','right'):
        joint=robot.find(f"joint[@name='{side}_wheel_joint']")
        transform=calibration._base_to_sensor(joints,joint.find('parent').get('link'))
        point=np.array([float(v) for v in joint.find('origin').get('xyz').split()])
        drive.append(transform[:3,:3]@point+transform[:3,3])
    axle=np.mean(drive,axis=0)[:2]
    native=np.array(read(folder,'native_poses'))
    native=native[np.r_[True,np.diff(native[:,0])>0]]
    yaw=np.unwrap(Rotation.from_quat(native[:,4:]).as_euler('xyz')[:,2])
    start=next(s for s in states if s['phase']=='SPIN')
    finish=next(s for s in states if s['phase']=='FAULT')
    use=(native[:,0]>=start['ros_ns']) & (native[:,0]<=finish['ros_ns'])
    points=native[use,1:3];angles=yaw[use]
    axle_positions=points+np.c_[np.cos(angles)*axle[0]-np.sin(angles)*axle[1],
                                np.sin(angles)*axle[0]+np.cos(angles)*axle[1]]
    position_at=lambda stamp:np.array([np.interp(stamp,native[:,0],native[:,i]) for i in (1,2)])
    p0,p1=position_at(start['ros_ns']),position_at(finish['ros_ns'])
    angle0,angle1=(float(np.interp(s['ros_ns'],native[:,0],yaw)) for s in (start,finish))
    predicted=(p0+np.array([[np.cos(angle0),-np.sin(angle0)],[np.sin(angle0),np.cos(angle0)]])@axle-
        np.array([[np.cos(angle1),-np.sin(angle1)],[np.sin(angle1),np.cos(angle1)]])@axle)
    origin=read(folder,'route-origin')
    fault_pose=min(poses,key=lambda p:abs(p['ros_ns']-finish['ros_ns']))
    # First lane endpoint, from the unchanged approved fixture.
    from rover_navigation.route_config import load_route_config
    config=load_route_config(ROOT/'config/navigation/lawnmower_fixture.yaml')
    length=config.parameters.lane_length_m
    expected=np.array([origin['x']+length*np.cos(origin['yaw']),origin['y']+length*np.sin(origin['yaw'])])
    return dict(status='OBSERVED',upstream_projection_samples=len(projection_errors),
        max_body_projection_error_mps=max(projection_errors),drive_axle_xy_in_base_link_m=axle.tolist(),
        pivot_body_displacement_m=float(np.linalg.norm(p1-p0)),pivot_angle_rad=angle1-angle0,
        max_drive_axle_displacement_m=float(np.linalg.norm(axle_positions-axle_positions[0],axis=1).max()),
        fixed_drive_axle_prediction_error_m=float(np.linalg.norm(predicted-p1)),
        estimated_position_error_at_fault_m=float(np.linalg.norm([fault_pose['x']-expected[0],fault_pose['y']-expected[1]])),
        outcome=read(folder,'diagnostic-summary'))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['clock','route'])
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    assert not args.output.exists()
    result=clock(args.folder) if args.mode=='clock' else route(args.folder)
    args.output.write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
