#!/usr/bin/env python3
"""Offline F geometry, support, localization and bounded map representation audit.

The historical latest-cloud/map gate remains separate and unchanged. Future-map
checks here characterize delivery ordering; they do not turn that gate into a pass.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation,Slerp
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid

from classification_sim_audit import xyz
from test_model_geometry import ROVER,load,model
from validation_metrics import distribution,matches,SUPPORT_VARIANTS


def interpolator(rows):
    # Gazebo may report a pose more than once at the same physics timestamp.
    rows=np.array(sorted({r[0]:r for r in rows}.values(),key=lambda r:r[0]))
    times=rows[:,0]/1e9
    rotation=Slerp(times,Rotation.from_quat(rows[:,4:8]))
    def pose(ns):
        t=ns/1e9
        return np.array([np.interp(t,times,rows[:,i]) for i in range(1,4)]),rotation(t)
    return pose,times[[0,-1]]*1e9


def score(folder):
    read=lambda name:json.loads((folder/name).read_text())
    experiment=read('measurements.json');window=experiment['window'];start,end=window['start_sim_ns'],window['end_sim_ns']
    manifest=read('scene.json');objects=manifest['objects'];targets=[o for o in objects if o['role']=='target']
    scans={int(k):v for k,v in read('scan-results.json').items()}
    truth,bounds=interpolator(read('native-scene-poses.json'))
    canonical,odom_bounds=interpolator(read('odometry.json'))
    imu=folder/'imu.yaml'
    description=model.robot_description(imu if imu.exists() else ROVER/'config/sensors/imu.yaml',folder/'lidar.yaml')
    joints={j.find('child').get('link'):j for j in ET.fromstring(description).findall('joint')}
    calibration=load(ROVER/'launch/localization/calibration.py','f_scoring_calibration')
    sensor=calibration._base_to_sensor(joints,'lidar_link')
    height=load(ROVER/'launch/perception/ground_geometry.py','f_scoring_ground').ground_parameters(description)['ground.support_height_m']
    def transform(points,ns,pose):
        p,r=pose(ns);return r.apply(points)+p
    def body(cloud):return xyz(cloud)@sensor[:3,:3].T+sensor[:3,3]
    streams={name:{int(p.stem):p for p in (folder/name).glob('*.cdr')}
             for name in ['raw','filtered','obstacle','unconfirmed','traversable','ground','unknown','clearing']}
    complete=set(streams['raw'])
    for name in streams:complete.intersection_update(streams[name])
    complete=sorted(ns for ns in complete if start<=ns<=end and max(bounds[0],odom_bounds[0])<=ns<=min(bounds[1],odom_bounds[1]))
    rows=[];fp=[];variant_fp={f'r{r}_n{n}':[] for r,n in SUPPORT_VARIANTS}
    map_paths=sorted((folder/'costmap').glob('*.cdr'),key=lambda p:int(p.stem)) if (folder/'costmap').exists() else []
    maps={int(p.stem):deserialize_message(p.read_bytes(),OccupancyGrid) for p in map_paths}
    receipt=read('receipts.json');raw_receipts=dict(receipt['raw'])
    map_receipts=dict(read('costmap-receipts.json')['maps']) if maps else {}
    observed_map_latency=[];map_checks=[]
    for ns in complete:
        clouds={name:deserialize_message(streams[name][ns].read_bytes(),PointCloud2) for name in streams}
        body_points={name:body(m) for name,m in clouds.items()}
        world_points={name:transform(points,ns,truth) for name,points in body_points.items()}
        candidates=body_points['filtered'][body_points['filtered'][:,2]+height>.015]
        unique=np.unique(candidates,axis=0)
        variants={}
        for radius,count in SUPPORT_VARIANTS:
            # Distinct coordinates; include self exactly once, like C.
            supported=unique[np.array(cKDTree(unique).query_ball_point(unique,radius,return_length=True))>=count] if len(unique) else unique
            variants[f'r{radius}_n{count}']=transform(supported,ns,truth)
        for key,points in variants.items():
            assigned_variant=np.zeros(len(points),dtype=bool)
            for obj in objects:assigned_variant|=matches(points,obj)
            variant_fp[key].append(int((~assigned_variant).sum()))
        candidate_world=transform(candidates,ns,truth)
        assigned=np.zeros(len(world_points['obstacle']),dtype=bool)
        for obj in objects:assigned|=matches(world_points['obstacle'],obj)
        fp.append(dict(stamp_ns=ns,confirmed=len(assigned),unmatched=int((~assigned).sum())))
        for target in targets:
            counts={name:int(matches(points,target).sum()) for name,points in world_points.items()}
            counts['candidate']=int(matches(candidate_world,target).sum())
            reason=('confirmed' if counts['obstacle'] else 'no_raw_measurement' if not counts['raw'] else
                    'removed_by_A' if not counts['filtered'] else 'C_height_or_support_rejected')
            row=dict(stamp_ns=ns,target=target['name'],hits=counts,outcome=reason,
                     support_variants={key:int(matches(points,target).sum()) for key,points in variants.items()})
            # A bounded subsequent map can distinguish zero-delay ordering from
            # evidence never appearing. Existing occupied cells can also match;
            # this measures representation, not causally attributed deposition.
            points=body_points['obstacle'][matches(world_points['obstacle'],target)]
            if len(points):
                canonical_points=transform(points,ns,canonical)
                subsequent=[(t,g) for t,g in maps.items() if ns<t<=ns+500_000_000]
                if subsequent:
                    checked=set();matched=set();first=None
                    for t,g in subsequent:
                        data=np.asarray(g.data).reshape(g.info.height,g.info.width)
                        cells=np.floor((canonical_points[:,:2]-[g.info.origin.position.x,g.info.origin.position.y])/g.info.resolution).astype(int)
                        for i,(x,y) in enumerate(cells):
                            if not 2<=x<g.info.width-2 or not 2<=y<g.info.height-2:continue
                            checked.add(i)
                            if (data[y-2:y+3,x-2:x+3]==100).any():
                                matched.add(i)
                                if first is None:first=t
                    row['map_within_500ms']=dict(checked_points=len(checked),matched_points=len(matched),
                                                off_window_points=len(points)-len(checked))
                    map_checks.append(dict(stamp_ns=ns,target=target['name'],**row['map_within_500ms']))
                    if first is not None and ns in raw_receipts:
                        observed_map_latency.append((map_receipts[first]-raw_receipts[ns])/1e6)
            rows.append(row)
    # Match canonical poses to independent truth using a fixed initial SE(2)
    # alignment. Never feed these corrections into runtime TF or perception.
    odom=read('odometry.json');selected=[r for r in odom if start<=r[0]<=end and bounds[0]<=r[0]<=bounds[1]]
    if selected:
        first=selected[0];tp,tr=truth(first[0]);op=np.array(first[1:4]);ori=Rotation.from_quat(first[4:8])
        alignment=Rotation.from_euler('z',(tr*ori.inv()).as_euler('xyz')[2]);errors=[];yaw_errors=[];tilt=[]
        for row in selected:
            tpos,trot=truth(row[0]);aligned=alignment.apply(np.array(row[1:4])-op)+tp
            errors.append(np.linalg.norm(aligned[:2]-tpos[:2]))
            yaw_errors.append(abs((trot.inv()*alignment*Rotation.from_quat(row[4:8])).as_euler('xyz')[2]))
            tilt.append(np.arccos(np.clip(trot.apply([0,0,1])[2],-1,1)))
        localization=dict(samples=len(selected),xy_error_m=distribution(errors),yaw_error_rad=distribution(yaw_errors),
                          physical_tilt_deg=distribution(np.degrees(tilt)),alignment='Fixed initial SE(2) at active command window; no drift fitting; planar XY/yaw only.')
    else:localization=dict(samples=0)
    report=dict(mode=experiment['mode'],stage=manifest['stage'],phase_deg=manifest['phase_deg'],
                complete_scans=len(complete),raw_window_scans=sum(start<=ns<=end for ns in streams['raw']),
                matching='Collision volume expanded 5 mm; world Z>5 mm; native acquisition-time pose interpolation. Geometric region matches, not object ID.',
                denominator='Each geometry/phase is one placement; repeated scans measure stability, not independent trials.',
                localization=localization,targets=[],
                unmatched_confirmed_points=distribution([r['unmatched'] for r in fp]),
                unmatched_fraction_of_confirmed_points=sum(r['unmatched'] for r in fp)/max(1,sum(r['confirmed'] for r in fp)),
                offline_support_unmatched_points={key:distribution(values) for key,values in variant_fp.items()},
                offline_support_note='Diagnostic only, not adopted. 80/180 mm radii bracket nominal two-degree spacing at 2/5 m; unrelated surfaces may merge. 40 mm / two points remains production.',
                subsequent_map=dict(checked_points=sum(r['checked_points'] for r in map_checks),
                                    matched_points=sum(r['matched_points'] for r in map_checks),
                                    off_window_points=sum(r['off_window_points'] for r in map_checks),
                                    raw_receipt_to_first_observed_occupied_ms=distribution(observed_map_latency),
                                    limitation='500 ms subsequent representation diagnostic; earlier occupancy may match; does not supersede legacy latest-cloud gate.'),
                scan_rows=rows,unmatched_rows=fp)
    for target in targets:
        selected=[r for r in rows if r['target']==target['name']]
        h=target['size'][2] if target['shape']=='box' else target['radius']*2
        n=len(selected);detected=sum(r['hits']['obstacle']>0 for r in selected)
        report['targets'].append(dict(**target,matched_scans=n,detected_scans=detected,
            placement_detected=detected>0,mechanical_obstacle_height=h>.015,
            scan_detection_fraction=detected/n if n else None,
            false_negative_scans=n-detected if h>.015 else None,
            outcomes=dict(Counter(r['outcome'] for r in selected)),
            hits={key:distribution([r['hits'][key] for r in selected]) for key in ['raw','filtered','candidate','obstacle','unconfirmed','traversable']},
            support_variant_detected_scans={key:sum(r['support_variants'][key]>0 for r in selected) for key in variant_fp}))
    health=read('health-diagnostics.json')
    status=[h for h in health if h['name']=='perception/costmap' and start<=h['stamp_ns']<=end]
    unique={h['values'].get('updates_total'):h for h in status}
    report['map_update_ms']=distribution([float(h['values']['update_ms']) for h in unique.values() if 'update_ms' in h['values']])
    if len(status)>1:
        delta=int(status[-1]['values']['updates_total'])-int(status[0]['values']['updates_total'])
        report['map_completed_update_rate']=dict(counter_delta=delta,
            hz_sim=delta/((status[-1]['stamp_ns']-status[0]['stamp_ns'])/1e9),
            hz_wall=delta/((status[-1]['receipt_monotonic_ns']-status[0]['receipt_monotonic_ns'])/1e9))
    if maps:
        selected_maps=[(t,w) for t,w in map_receipts.items() if start<=t<=end]
        report['map_publication']=dict(count=len(selected_maps),
            sim_interval_s=distribution(np.diff([t for t,_ in selected_maps])/1e9),
            wall_interval_s=distribution(np.diff([w for _,w in selected_maps])/1e9))
        report['last_costmap_status_in_window']=status[-1]['values'] if status else None
    report['health_states']={name:dict(Counter(h['values'].get('state') for h in health if h['name']==name and start<=h['stamp_ns']<=end))
                             for name in ['perception/pipeline','perception/costmap']}
    report['limitations']='Short controlled runs; no universal range, clearing, continuous health, safety or Pi acceptance. Known far-range artifacts can make geometric matches ambiguous.'
    (folder/'validation-summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('folder',type=Path)
    args=parser.parse_args();r=score(args.folder.resolve())
    print(json.dumps({k:v for k,v in r.items() if k not in ('scan_rows','unmatched_rows')},indent=2))
