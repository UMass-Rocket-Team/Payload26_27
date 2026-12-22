"""Offline moving-target-region audit; native truth never enters perception.

Retains every scan outcome, including rejected scans and missing observations.
The rock is the same 80 mm box used to expose C's stationary sampling gap.
"""
import json
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

from classification_sim_audit import xyz
from perception_scenarios import approach_target
from test_model_geometry import ROVER, load, model


def miss_runs(rows, key, period_s):
    result=[]; current=[]
    def finish():
        if not current: return
        first,last=current[0],current[-1]
        result.append(dict(ticks=len(current),
            duration_s=(last['stamp_ns']-first['stamp_ns'])/1e9+period_s,
            start_gap_m=first['gap_m'],end_gap_m=last['gap_m'],
            start_stamp_ns=first['stamp_ns'],end_stamp_ns=last['stamp_ns']))
        current.clear()
    for row in rows:
        if row[key]: finish()
        else: current.append(row)
    finish()
    return result


def score_approach(folder,lidar,raw,scans,streams,poses,commands,*,output_name='approach-summary.json'):
    description=model.robot_description(ROVER/'config/sensors/imu.yaml',lidar)
    robot=ET.fromstring(description)
    chassis=robot.find("link[@name='chassis']/collision/geometry/box")
    assert chassis.get('size').split()==['0.225','0.085','0.085'], 'update fixture clearance geometry'
    chassis_joint=robot.find("joint/child[@link='chassis']/..")
    origin=chassis_joint.find('origin')
    assert origin is None or all(float(x)==0 for x in origin.get('xyz','0 0 0').split())
    calibration=load(ROVER/'launch/localization/calibration.py','approach_calibration')
    joints={j.find('child').get('link'):j for j in robot.findall('joint')}
    sensor=calibration._base_to_sensor(joints,'lidar_link')
    target=approach_target(); center=np.array(target['center'])
    half=np.array([target['width_m']/2]*2+[target['height_m']/2])
    world=list((folder/'tmp').glob('rover-sensors-*/rover_flat.sdf'))
    if not world:
        world=[p for p in [folder/'approach-world.sdf',folder/'ground-world.sdf'] if p.exists()][:1]
    assert len(world)==1
    entity=ET.parse(world[0]).find("world/model[@name='c_approach_rock']")
    assert np.allclose(np.array(entity.findtext('pose').split(),float)[:3],center)
    assert np.allclose(np.array(entity.findtext('link/collision/geometry/box/size').split(),float),2*half)
    native=np.array(poses); native=native[np.argsort(native[:,0])]
    _,indices=np.unique(native[:,0],return_index=True); native=native[indices]
    assert len(native)>20
    times=native[:,0]/1e9; rotations=Rotation.from_quat(native[:,4:])
    interpolate=Slerp(times,rotations)
    assert np.max(np.abs(native[:,2]))<.002,'rover did not drive straight toward target'
    assert np.max(np.abs(rotations.as_euler('xyz',degrees=True)))<.2,'unexpected level/heading change'
    def pose_at(ns):
        t=ns/1e9
        assert times[0]<=t<=times[-1], 'native pose does not bracket scan'
        position=np.array([np.interp(t,times,native[:,i]) for i in range(1,4)])
        return position,interpolate(t)
    moving=[m for m in commands if m.twist.linear.x>0]
    assert moving and all(m.twist.angular.z==0 for m in commands)
    def stamp(m): return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    start=stamp(moving[0]); last=stamp(moving[-1])
    stop=min(stamp(m) for m in commands if stamp(m)>last and m.twist.linear.x==0)
    start_position,_=pose_at(start); end_position,_=pose_at(stop+500_000_000)
    start_gap=center[0]-half[0]-(start_position[0]+.225/2)
    end_gap=center[0]-half[0]-(end_position[0]+.225/2)
    assert abs(start_gap-1.5)<.02 and abs(end_gap-.5)<.02, (
        f'requested approach bounds not achieved: {start_gap:.4f} -> {end_gap:.4f} m')
    hz=yaml.safe_load(lidar.read_text())['scan']['update_rate_hz']
    observed=sorted(ns for ns in raw if start<=ns<stop)
    assert len(observed)>50
    period_ns=int(np.median(np.diff(observed)))
    assert abs(period_ns/1e9-1/hz)<.02
    # A QoS/recorder gap must not silently disappear from a continuity score.
    timeline=[]
    for i,ns in enumerate(observed):
        if i:
            previous=observed[i-1]
            for j in range(1,int(round((ns-previous)/period_ns))):
                timeline.append(previous+j*period_ns)
        timeline.append(ns)
    rows=[]
    for ns in timeline:
        position,rotation=pose_at(ns)
        extent=float(np.abs(rotation.as_matrix()[0])@np.array([.225,.085,.085])/2)
        gap=float(center[0]-half[0]-position[0]-extent)
        counts={}
        for name,store in [('raw',raw),('obstacle',streams['obstacle']),
                           ('unconfirmed',streams['unconfirmed']),('traversable',streams['traversable'])]:
            if ns not in store: counts[name]=None; continue
            points=xyz(store[ns]); points=points[np.isfinite(points).all(axis=1)]
            points=points@sensor[:3,:3].T+sensor[:3,3]
            points=rotation.apply(points)+position
            hits=(np.abs(points-center)<=half+.005).all(axis=1)&(points[:,2]>.005)
            counts[name]=int(hits.sum())
        rows.append(dict(stamp_ns=int(ns),gap_m=gap,raw_observed=ns in raw,
                         processing_reason=scans.get(ns,{}).get('reason','not_observed'),
                         obstacle_output_observed=ns in streams['obstacle'],counts=counts,
                         raw_hit=bool(counts['raw']),confirmed=bool(counts['obstacle'])))
    (folder/'approach-timeline.json').write_text(json.dumps(rows,indent=2)+'\n')
    def summarize(selected):
        result=dict(ticks=len(selected),raw_hits=sum(r['raw_hit'] for r in selected),
                    confirmed_ticks=sum(r['confirmed'] for r in selected),
                    raw_not_observed=sum(not r['raw_observed'] for r in selected),
                    obstacle_output_not_observed=sum(not r['obstacle_output_observed'] for r in selected))
        for key in ['raw_hit','confirmed']:
            runs=miss_runs(selected,key,period_ns/1e9)
            result[key+'_miss_runs']=runs
            result[key+'_longest_miss']=max(runs,key=lambda r:r['ticks'],default=None)
        detected=[i for i,r in enumerate(selected) if r['confirmed']]
        raw_detected=[r for r in selected if r['raw_hit']]
        result['first_raw_hit_gap_m']=raw_detected[0]['gap_m'] if raw_detected else None
        result['first_confirmed_gap_m']=selected[detected[0]]['gap_m'] if detected else None
        result['last_confirmed_gap_m']=selected[detected[-1]]['gap_m'] if detected else None
        tail=selected[detected[0]+1:] if detected else []
        result['post_first_detection_missed_ticks']=sum(not r['confirmed'] for r in tail) if detected else None
        result['post_first_detection_longest_miss']=max(miss_runs(tail,'confirmed',period_ns/1e9),
                                                       key=lambda r:r['ticks'],default=None)
        return result
    report=dict(target=target,distance_reference='chassis-front to block-near-face along approach axis',
        requested_speed_mps=.1,start_gap_m=float(start_gap),settled_end_gap_m=float(end_gap),
        actual_travel_m=float(end_position[0]-start_position[0]),
        nominal_scan_hz=hz,observed_scan_period_s=period_ns/1e9,
        all_approach=summarize(rows),within_1m=summarize([r for r in rows if r['gap_m']<=1]),
        bins=[dict(gap_min_m=lo,gap_max_m=hi,**summarize([r for r in rows if lo<=r['gap_m']<hi]))
              for lo,hi in [(.5,.6),(.6,.7),(.7,.8),(.8,.9),(.9,1.),(1.,1.25),(1.25,1.51)]],
        matching='Original points transformed with interpolated native acquisition pose; box expanded 5 mm, world Z >5 mm.',
        limitations='Stationary 80 mm box on level ground, fixed scan pattern and one approach bearing; no obstacle memory or stopping policy. Missing observer data is separately flagged, conservatively a miss. Duration is tick span including one observed scan period.')
    (folder/output_name).write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    import argparse
    from pathlib import Path
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from geometry_msgs.msg import TwistStamped
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    folder=parser.parse_args().folder.resolve()
    def read(name):
        return {int(p.stem):deserialize_message(p.read_bytes(),PointCloud2) for p in (folder/name).glob('*.cdr')}
    commands=[]
    for row in json.loads((folder/'motion-commands.json').read_text()):
        message=TwistStamped(); message.header.stamp.sec=row['stamp_ns']//10**9
        message.header.stamp.nanosec=row['stamp_ns']%10**9
        message.twist.linear.x=row['linear_mps']; message.twist.angular.z=row['angular_radps']
        commands.append(message)
    report=score_approach(folder,folder/'lidar.yaml',read('raw'),
        {int(k):v for k,v in json.loads((folder/'scan-results.json').read_text()).items()},
        {name:read(name) for name in ['obstacle','unconfirmed','traversable']},
        json.loads((folder/'native-scene-poses.json').read_text()),commands,output_name='approach-reanalysis.json')
    print(json.dumps(report,indent=2))
