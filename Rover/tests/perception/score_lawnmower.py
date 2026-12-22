#!/usr/bin/env python3
"""Full-recording lawnmower trajectory, visibility and near-field detection audit."""
import argparse
from collections import Counter
import json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scipy.spatial.transform import Rotation

from classification_sim_audit import xyz
from lawnmower_scenario import visible,rotation
from score_validation import score,interpolator
from test_model_geometry import ROVER,load,model
from validation_metrics import matches,distribution


def segment_distances(points,polygon):
    a=polygon;b=np.roll(polygon,-1,axis=0);d=b-a
    relative=points[:,None,:]-a[None,:,:]
    t=np.clip((relative*d).sum(axis=2)/(d*d).sum(axis=1),0,1)
    return np.linalg.norm(relative-t[:,:,None]*d,axis=2)


def footprint_gap(polygon,obj):
    """Conservative model XY footprint to known shape; zero means overlap."""
    if obj['shape']=='sphere':
        p=np.array(obj['center'][:2]);edges=np.roll(polygon,-1,axis=0)-polygon
        cross=edges[:,0]*(p-polygon)[:,1]-edges[:,1]*(p-polygon)[:,0]
        if np.all(cross>=-1e-12) or np.all(cross<=1e-12):return 0.
        return max(0.,float(segment_distances(p[None,:],polygon).min()-obj['radius']))
    half=np.asarray(obj['size'][:2])/2
    other=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*half
    other=other@rotation(obj)[:2,:2].T+obj['center'][:2]
    edges=np.vstack([np.roll(polygon,-1,axis=0)-polygon,np.roll(other,-1,axis=0)-other])
    axes=np.column_stack([-edges[:,1],edges[:,0]])
    left=polygon@axes.T;right=other@axes.T
    if not ((left.max(axis=0)<right.min(axis=0))|(right.max(axis=0)<left.min(axis=0))).any():return 0.
    return float(min(segment_distances(polygon,other).min(),segment_distances(other,polygon).min()))


def analyze(folder):
    general=score(folder)
    read=lambda name:json.loads((folder/name).read_text())
    experiment=read('measurements.json');scene=read('scene.json');route=scene['route']
    assert scene['stage']=='lawnmower'
    window=experiment['window'];start,end=window['start_sim_ns'],window['end_sim_ns']
    native=read('native-scene-poses.json');truth,bounds=interpolator(native)
    targets=[o for o in scene['objects'] if o['role']=='target']
    imu=folder/'imu.yaml'
    description=model.robot_description(imu if imu.exists() else ROVER/'config/sensors/imu.yaml',folder/'lidar.yaml')
    joints={j.find('child').get('link'):j for j in ET.fromstring(description).findall('joint')}
    sensor=load(ROVER/'launch/localization/calibration.py','lawn_calibration')._base_to_sensor(joints,'lidar_link')
    hull=np.asarray(load(ROVER/'launch/perception/footprint_geometry.py','lawn_footprint').footprint(description))
    footprint=hull+np.sign(hull)*.01
    scan=yaml.safe_load((folder/'lidar.yaml').read_text())['scan']
    rows_by_key={(r['stamp_ns'],r['target']):r for r in general['scan_rows']}
    scans={int(k):v for k,v in read('scan-results.json').items()}
    def polygon(p,r):return r.apply(np.column_stack([footprint,np.zeros(len(footprint))]))[:,:2]+p[:2]
    execution=read('route-execution.json') if (folder/'route-execution.json').exists() else None
    phases=([dict(name=e['name'],start_s=(e['start_ns']-start)/1e9,
                  end_s=(e['end_ns']-start)/1e9,goal_xy_yaw=e['goal_xy_yaw']) for e in execution['events']]
            if execution else route['phases'])
    checkpoints=[]
    for phase in phases:
        if not phase['name'].endswith('_settle'):continue
        ns=round(start+phase['end_s']*1e9)
        if not bounds[0]<=ns<=bounds[1]:
            checkpoints.append(dict(phase=phase['name'],covered=False,passed=False));continue
        p,r=truth(ns);expected=np.array(phase['goal_xy_yaw'])
        yaw=r.as_euler('xyz')[2]
        error_xy=float(np.linalg.norm(p[:2]-expected[:2]))
        error_yaw=float(abs(np.arctan2(np.sin(yaw-expected[2]),np.cos(yaw-expected[2]))))
        checkpoints.append(dict(phase=phase['name'],stamp_ns=ns,covered=True,expected_xy_yaw=expected.tolist(),
            actual_xy_yaw=[*p[:2],float(yaw)],error_xy_m=error_xy,error_yaw_rad=error_yaw,
            passed=error_xy<=route['checkpoint_xy_tolerance_m'] and error_yaw<=route['checkpoint_yaw_tolerance_rad']))
    events=[];min_clearance={o['name']:float('inf') for o in scene['objects']};overlaps=[]
    actual=[r for r in native if start<=r[0]<=end]
    # Include all retained native pose samples; no later passing interval crop.
    for row in actual:
        p=np.array(row[1:4]);r=Rotation.from_quat(row[4:8]);poly=polygon(p,r)
        for obj in scene['objects']:
            gap=footprint_gap(poly,obj);min_clearance[obj['name']]=min(min_clearance[obj['name']],gap)
            if gap<=0:overlaps.append([row[0],obj['name']])
    for path in sorted((folder/'raw').glob('*.cdr'),key=lambda p:int(p.stem)):
        ns=int(path.stem)
        if not start<=ns<=end or not bounds[0]<=ns<=bounds[1]:continue
        p,r=truth(ns);poly=polygon(p,r);origin=r.apply(sensor[:3,3])+p
        world_from_sensor=r.as_matrix()@sensor[:3,:3]
        phase=next((x['name'] for x in phases if x['start_s']<=(ns-start)/1e9<x['end_s']),'finish')
        decoded=None;decoded_obstacle=None
        for target in targets:
            name=target['name'];row=rows_by_key.get((ns,name));gap=footprint_gap(poly,target)
            seen=visible(origin,world_from_sensor,target,scene['objects'],scan)
            if row:
                counts=row['hits'];outcome=row['outcome'];marking=row.get('map_within_500ms')
            else:
                if decoded is None:
                    raw=deserialize_message(path.read_bytes(),PointCloud2)
                    decoded=r.apply(xyz(raw)@sensor[:3,:3].T+sensor[:3,3])+p
                obstacle_path=folder/'obstacle'/path.name
                if decoded_obstacle is None and obstacle_path.exists():
                    obstacle=deserialize_message(obstacle_path.read_bytes(),PointCloud2)
                    decoded_obstacle=r.apply(xyz(obstacle)@sensor[:3,:3].T+sensor[:3,3])+p
                counts=dict(raw=int(matches(decoded,target).sum()),
                            obstacle=int(matches(decoded_obstacle,target).sum()) if decoded_obstacle is not None else None)
                scan_result=scans.get(ns)
                outcome=('processing_rejected:'+scan_result['reason'] if scan_result and not scan_result['values']['valid']
                         else 'observer_incomplete' if scan_result is None or counts['obstacle'] is None else
                         'confirmed' if counts['obstacle'] else 'no_raw_measurement' if not counts['raw'] else
                         'not_confirmed_without_category_streams')
                marking=None
            events.append(dict(stamp_ns=ns,time_s=(ns-start)/1e9,phase=phase,target=name,
                geometrically_visible=seen,clearance_m=gap,near_field=gap<=1.,hits=counts,
                outcome=outcome,map_within_500ms=marking))
    report=dict(collection=experiment['result'],
        route_completed=len(checkpoints)==9 and all(c['passed'] for c in checkpoints) and (execution['finished'] if execution else True),
        checkpoints=checkpoints,requested_sim_duration_s=route['duration_sim_s'],
        observed_script_duration_s=(end-start)/1e9,
        native_distance_m=float(np.linalg.norm(np.diff(np.asarray(actual)[:,1:3],axis=0),axis=1).sum()),
        conservative_footprint_overlap_samples=len(overlaps),overlap_samples=overlaps,
        minimum_padded_footprint_clearance_m=min_clearance,targets=[],
        visible_confirmation_oracle_conflicts=sum(not e['geometrically_visible'] and (e['hits']['obstacle'] or 0)>0 for e in events),
        visibility_definition='Any of 150 box/144 sphere surface samples inside nominal range/FOV with an unobstructed ray against known static objects. Independent of raw beam hits; no rotor-grid guarantee or rover self-occlusion model.',
        near_field_definition='XY distance from model-derived swept footprint with 1 cm padding to target footprint <=1 m, subject to geometric visibility; not front-only distance.',
        all_frames_definition='All observed raw acquisition stamps in complete script interval; rejected processing and incomplete observers remain separate outcomes. Occluded/out-of-FOV scans excluded from visible-miss denominator.',
        limitations='Scripted, collision-free intended route; no obstacle avoidance/planning, stopping acceptance or clearing acceptance. Subsequent map occupancy is representation, not per-cloud deposition proof.',
        motion_driver=experiment.get('motion_driver','simulation-clock timed script'),route_execution=execution,
        debug_clouds=experiment.get('debug_clouds',True),
        health_states=general['health_states'],map_completed_update_rate=general.get('map_completed_update_rate'),
        subsequent_map=general['subsequent_map'],localization=general['localization'])
    for target in targets:
        selected=[e for e in events if e['target']==target['name']]
        visible_rows=[e for e in selected if e['geometrically_visible']]
        near=[e for e in visible_rows if e['near_field']]
        confirmed=[e for e in selected if (e['hits']['obstacle'] or 0)>0]
        nearest=min(selected,key=lambda e:e['clearance_m'])
        nearest_visible=min(visible_rows,key=lambda e:e['clearance_m']) if visible_rows else None
        first=confirmed[0] if confirmed else None
        near_confirmed=[e for e in near if (e['hits']['obstacle'] or 0)>0]
        marking=[e['map_within_500ms'] for e in selected if e['map_within_500ms'] is not None]
        report['targets'].append(dict(**target,raw_observer_scans=len(selected),visible_scans=len(visible_rows),
            occluded_or_outside_fov_scans=len(selected)-len(visible_rows),visible_near_field_scans=len(near),
            visible_near_field_confirmed_scans=len(near_confirmed),visible_near_field_not_confirmed_scans=len(near)-len(near_confirmed),
            visible_near_field_outcomes=dict(Counter(e['outcome'] for e in near)),
            near_field_scan_confirmation_fraction=len(near_confirmed)/len(near) if near else None,
            first_confirmation=dict(time_s=first['time_s'],clearance_m=first['clearance_m'],phase=first['phase']) if first else None,
            minimum_clearance_m=nearest['clearance_m'],nearest_visible_clearance_m=nearest_visible['clearance_m'] if nearest_visible else None,
            confirmed_before_closest_visible_pass=bool(first and nearest_visible and first['stamp_ns']<=nearest_visible['stamp_ns']),
            confirmed_in_phases=dict(Counter(e['phase'] for e in confirmed)),
            checked_map_points=sum(m['checked_points'] for m in marking),matched_map_points=sum(m['matched_points'] for m in marking)))
    (folder/'lawnmower-events.json').write_text(json.dumps(events)+'\n')
    (folder/'lawnmower-summary.json').write_text(json.dumps(report,indent=2)+'\n')
    plot(folder,scene,actual,events,report)
    return report


def plot(folder,scene,actual,events,report):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon,Circle
    figure,(ax,timeline)=plt.subplots(1,2,figsize=(15,6),gridspec_kw={'width_ratios':[1,1.5]})
    positions=np.array(actual);ax.plot(positions[:,1],positions[:,2],color='black',label='Recorded native path')
    intended=np.array([[0,0],[2.4,0],[2.4,.8],[0,.8],[0,1.6],[2.4,1.6]])
    ax.plot(intended[:,0],intended[:,1],'--',color='tab:blue',label='Requested path')
    for i,target in enumerate(report['targets']):
        color='tab:green' if target['first_confirmation'] else 'tab:red'
        if target['shape']=='box':
            half=np.asarray(target['size'][:2])/2
            p=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*half
            p=p@rotation(target)[:2,:2].T+target['center'][:2]
            ax.add_patch(Polygon(p,color=color,alpha=.7))
        else:ax.add_patch(Circle(target['center'][:2],target['radius'],color=color))
        ax.annotate(str(i+1),target['center'][:2],xytext=(4,4),textcoords='offset points')
        selected=[e for e in events if e['target']==target['name']]
        colors=['#bdbdbd' if not e['geometrically_visible'] else '#2ca02c' if (e['hits']['obstacle'] or 0)>0
                else '#9467bd' if e['hits']['obstacle'] is None else '#ff7f0e' if e['hits']['raw'] else '#d62728' for e in selected]
        timeline.scatter([e['time_s'] for e in selected],np.full(len(selected),i+1),c=colors,s=5,marker='s')
    ax.set(xlabel='World X (m)',ylabel='World Y (m)',title='Green: confirmed at least once; red: never confirmed')
    ax.set_aspect('equal');ax.grid(alpha=.25);ax.legend(fontsize=8)
    timeline.set(xlabel='Simulation seconds from script start',ylabel='Target number on map',
        yticks=list(range(1,len(report['targets'])+1)),title='Gray hidden/FOV; red no raw; orange unconfirmed; green confirmed; purple incomplete')
    timeline.grid(alpha=.2);figure.tight_layout();figure.savefig(folder/'lawnmower-results.png',dpi=160);plt.close(figure)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('folder',type=Path)
    args=parser.parse_args();result=analyze(args.folder.resolve())
    print(json.dumps(result,indent=2))
