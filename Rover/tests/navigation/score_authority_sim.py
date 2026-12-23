#!/usr/bin/env python3
"""Offline-only D truth/request scoring. Never imports or starts a ROS node."""

import argparse
import json
import math
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def distribution(values):
    values = np.asarray(values)
    if not len(values):
        return None
    return dict(samples=len(values), p50=float(np.percentile(values,50)), p95=float(np.percentile(values,95)),
                p99=float(np.percentile(values,99)), max=float(values.max()), rms=float(np.sqrt(np.mean(values**2))))


def score(folder):
    def read(name):
        return json.loads((folder/(name+'.json')).read_text())
    report = read('summary')
    values = np.array(read('native_poses'))
    assert len(values)>20 and np.isfinite(values).all()
    assert np.all(np.diff(values[:,0])>=0), 'clock epochs must be scored separately'
    values = values[np.r_[True,np.diff(values[:,0])>0]]
    angles = np.unwrap(Rotation.from_quat(values[:,4:]).as_euler('xyz')[:,2])
    sdf = subprocess.run(['gz','sdf','-p',str(folder/'model.urdf')],capture_output=True,text=True,check=True).stdout
    (folder/'model-expanded.sdf').write_text(sdf)
    model = ET.fromstring(sdf).find('model')
    assert (model.get('canonical_link') or model.find('link').get('name'))=='base_link'
    body_pose=model.find("link[@name='base_link']/pose")
    assert body_pose is None or (body_pose.get('relative_to','__model__') in ('','__model__')
                                 and all(float(v)==0 for v in body_pose.text.split()))
    result = dict(runtime_status=report['status'], truth_model_body_audit='base_link is identity model canonical link',
                  native_samples=len(values), native_max_gap_s=float(np.diff(values[:,0]).max()/1e9))
    # Actual zero-target transitions and downstream commanded zero are distinct.
    selected, downstream, statuses = read('selected'),read('downstream'),read('statuses')
    result['commands'] = {}
    for name,rows in [('selected',selected),('downstream',downstream)]:
        nonzero=[r for r in rows if r['v'] or r['w']]
        result['commands'][name] = dict(samples=len(rows), nonzero_samples=len(nonzero),
            max_abs_v=max((abs(r['v']) for r in rows),default=0),
            max_abs_w=max((abs(r['w']) for r in rows),default=0))
    result['authority_faults']=[r for r in statuses if not r['armed'] and
        r['reason'] not in ('explicit source transition','explicit revoke','startup disarmed','invalid clock',
                            'action terminal acknowledged')]
    result['stop_events']=report.get('offline',{}).get('events',{})
    for event in result['stop_events'].values():
        details=event.get('estimated_at_event',{})
        wall=details.get('wall')
        if wall is None:
            continue
        for key,rows in [('zero_target_wall_s',selected),('commanded_zero_wall_s',downstream)]:
            zero=next((r for r in rows if r['wall']>=wall and r['v']==r['w']==0),None)
            event[key]=None if zero is None else zero['wall']-wall
    # Align one initial canonical pose to truth, then compare later estimates.
    poses=read('poses')
    valid=[]
    for pose in poses:
        stamp=pose['ros_ns']
        i=np.searchsorted(values[:,0],stamp)
        if i==0 or i==len(values) or values[i,0]-values[i-1,0]>.1e9:
            continue
        x=np.interp(stamp,values[:,0],values[:,1])
        y=np.interp(stamp,values[:,0],values[:,2])
        yaw=np.interp(stamp,values[:,0],angles)
        valid.append((pose,x,y,yaw))
    if valid:
        first,tx,ty,heading=valid[0]
        delta=heading-first['yaw']
        c,s=math.cos(delta),math.sin(delta)
        offset=np.array([tx-c*first['x']+s*first['y'],ty-s*first['x']-c*first['y']])
        errors=[]
        for pose,x,y,yaw in valid:
            estimate=offset+np.array([c*pose['x']-s*pose['y'],s*pose['x']+c*pose['y']])
            errors.append(np.linalg.norm(estimate-[x,y]))
        result['localization_xy_disagreement_m']=distribution(errors)
        result['alignment']='one initial SE(2) alignment; interpolated truth only across <=100 ms gaps'
    origin_file=folder/'route-origin.json'
    if origin_file.exists():
        from rover_navigation.route import generate_route
        from rover_navigation.route_config import load_route_config
        config=load_route_config(Path(__file__).resolve().parents[2]/'config/navigation/lawnmower_fixture.yaml')
        route=generate_route('offline-d-route',config.parameters,config.limits)
        origin=json.loads(origin_file.read_text())
        initial_stamp=origin['stamp_ns']
        assert values[0,0]<=initial_stamp<=values[-1,0]
        x0,y0,yaw0=(float(np.interp(initial_stamp,values[:,0],column)) for column in
                    (values[:,1],values[:,2],angles))
        c,s=math.cos(yaw0),math.sin(yaw0)
        body=values[:,1:3]-[x0,y0]
        mission=np.c_[c*body[:,0]+s*body[:,1],-s*body[:,0]+c*body[:,1]]
        states=read('states')
        cross=[]
        for start,end in zip(states,states[1:]):
            if start['phase']!='TRACK':
                continue
            use=mission[(values[:,0]>=start['ros_ns']) & (values[:,0]<end['ros_ns'])]
            segment=route.segments[start['segment']]
            a,b=segment.points[0],segment.points[-1]
            direction=np.array([b.x-a.x,b.y-a.y]); direction/=np.linalg.norm(direction)
            cross.extend(np.abs((use-[a.x,a.y])@np.array([-direction[1],direction[0]])))
        result['tracked_straight_cross_track_m']=distribution(cross)
        complete=report.get('route',{}).get('outcome')=='COMPLETE'
        result['physical_route_objectives'] = dict(route_complete=complete,
            cross_track_p95_le_0_10_m=(None if not cross else bool(np.percentile(cross,95)<=.1)),
            endpoint='NOT_EVALUATED_INCOMPLETE_ROUTE')
        if complete:
            finish=next(state for state in states if state['phase']=='COMPLETE')
            i=np.searchsorted(values[:,0],finish['ros_ns'])
            assert i<len(values)
            end=route.segments[-1].points[-1]
            xy=float(np.linalg.norm(mission[i]-[end.x,end.y]))
            heading=abs((angles[i]-yaw0-end.yaw+math.pi)%(2*math.pi)-math.pi)
            result['physical_route_objectives'].update(endpoint_xy_m=xy,endpoint_heading_rad=heading,
                endpoint=bool(xy<=.1 and heading<=math.radians(10)))
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',type=Path,help='new output file; preserves previous scoring')
    args=parser.parse_args()
    output=args.output or args.folder/'offline-score.json'
    assert not output.exists(), 'retain previous scoring; use a new artifact copy for rescoring'
    result=score(args.folder)
    output.write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
