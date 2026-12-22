"""Offline C output integrity and known-target scoring; no runtime truth input."""
from collections import Counter
import json

import numpy as np
import yaml

from test_model_geometry import ROVER,load,model
from perception_scenarios import targets


def visible_box_rays(origin,directions,target):
    """Upper bound: target intersections before the floor, ignoring rover occlusion."""
    yaw=target['yaw_rad']; c,s=np.cos(yaw),np.sin(yaw)
    rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    local_origin=(origin-np.array(target['center']))@rotation
    local_direction=directions@rotation
    half=np.array([target['width_m']/2,target['width_m']/2,target['height_m']/2])
    with np.errstate(divide='ignore',invalid='ignore'):
        a=(-half-local_origin)/local_direction; b=(half-local_origin)/local_direction
        entry=np.minimum(a,b).max(axis=1); exit=np.maximum(a,b).min(axis=1)
        floor=np.where(directions[:,2]<0,-origin[2]/directions[:,2],np.inf)
    return int(((exit>=np.maximum(entry,0))&(entry>=.05)&(entry<=20)&(entry<floor)).sum())


def xyz(cloud):
    fields={f.name:f for f in cloud.fields}
    dtype=np.dtype(dict(names=list('xyz'),formats=[('>' if cloud.is_bigendian else '<')+'f4']*3,
                        offsets=[fields[a].offset for a in 'xyz'],itemsize=cloud.point_step))
    data=np.ndarray((cloud.height,cloud.width),dtype=dtype,buffer=bytes(cloud.data),strides=(cloud.row_step,cloud.point_step))
    return np.column_stack([data[a].ravel() for a in 'xyz'])


def records(cloud):
    return [bytes(cloud.data[r*cloud.row_step+c*cloud.point_step:r*cloud.row_step+(c+1)*cloud.point_step])
            for r in range(cloud.height) for c in range(cloud.width)]


def score(folder,lidar,raw,filtered,scans,streams,phase,output_name='classification-targets.json'):
    description=model.robot_description(ROVER/'config/sensors/imu.yaml',lidar)
    calibration=load(ROVER/'launch/localization/calibration.py','classification_audit_calibration')
    from xml.etree import ElementTree as ET
    robot=ET.fromstring(description)
    joints={j.find('child').get('link'):j for j in robot.findall('joint')}
    transform=calibration._base_to_sensor(joints,'lidar_link')
    height=load(ROVER/'launch/perception/ground_geometry.py','audit_ground').ground_parameters(description)['ground.support_height_m']
    def body(cloud): return xyz(cloud)@transform[:3,:3].T+transform[:3,3]
    checked=0
    for ns,output in streams['obstacle'].items():
        assert ns in raw and ns in scans and ns in filtered
        assert scans[ns]['values']['classification_valid']==1
        source=raw[ns]
        assert output.header==source.header and output.fields==source.fields
        assert output.width==scans[ns]['values']['obstacles']
    complete=set(filtered).intersection(scans)
    for stream in streams.values(): complete.intersection_update(stream)
    for ns in sorted(complete):
        values=scans[ns]['values']; expected=Counter(records(filtered[ns])); found=Counter()
        for name,stream in streams.items():
            output=stream[ns]
            assert output.header==raw[ns].header and output.fields==raw[ns].fields
            assert output.point_step==raw[ns].point_step and output.is_bigendian==raw[ns].is_bigendian
            if name=='clearing': assert output.width==0; continue
            key='obstacles' if name=='obstacle' else name
            assert output.width==values[key]
            found.update(records(output))
            heights=body(output)[:,2]+height
            if name=='ground': assert np.all((heights>=-.005)&(heights<=.005))
            if name=='traversable': assert np.all((heights>.005)&(heights<=.015))
            if name=='unknown': assert np.all(heights<-.005)
            if name in ['obstacle','unconfirmed']: assert np.all(heights>.015)
        assert found==expected,'category clouds do not partition retained measurements'
        checked+=1
    assert checked>20,'insufficient complete classification observations'
    report=dict(category_partition_scans_verified=checked,clearing_policy='no qualified rays before D pass-over validation')
    if phase is None: return report
    def matched_body(points,target):
        p=points.copy(); p[:,2]+=height
        center=np.array(target['center']); local=p-center
        yaw=target['yaw_rad']; c,s=np.cos(yaw),np.sin(yaw)
        local[:,:2]=local[:,:2]@np.array([[c,-s],[s,c]])
        # Explicit geometric matching band, excluding floor-height ambiguity.
        return (np.abs(local[:,0])<=target['width_m']/2+.005)&(
            np.abs(local[:,1])<=target['width_m']/2+.005)&(
            np.abs(local[:,2])<=target['height_m']/2+.005)&(p[:,2]>.005)
    def matched(cloud,target): return matched_body(body(cloud),target)
    stable=[ns for ns in sorted(complete) if ns>2_000_000_000]
    assert len(stable)>20
    report['targets']=[]
    scan_config=yaml.safe_load(lidar.read_text())['scan']
    horizontal=np.linspace(scan_config['horizontal_min_rad'],scan_config['horizontal_max_rad'],scan_config['horizontal_samples'])
    vertical=np.linspace(scan_config['vertical_min_rad'],scan_config['vertical_max_rad'],scan_config['vertical_samples'])
    h,v=np.meshgrid(horizontal,vertical)
    nominal=np.column_stack(((np.cos(v)*np.cos(h)).ravel(),(np.cos(v)*np.sin(h)).ravel(),np.sin(v).ravel()))
    from analyze_ground_rays import pixel_directions
    size=max(128,min(1024,2**int(np.ceil(np.log2(max(len(horizontal)//4,len(vertical)))))))
    sampled=pixel_directions(nominal,size)
    origin=transform[:3,3]+[0,0,height]
    for target in targets(phase):
        counts={name:[] for name in ['raw','filtered','obstacle','unconfirmed','traversable']}
        for ns in stable:
            counts['raw'].append(int(matched(raw[ns],target).sum()))
            counts['filtered'].append(int(matched(filtered[ns],target).sum()))
            for name in ['obstacle','unconfirmed','traversable']:
                counts[name].append(int(matched(streams[name][ns],target).sum()))
        entry={**target,'matched_scans':len(stable),'hits':{
            name:dict(min=min(v),median=float(np.median(v)),max=max(v)) for name,v in counts.items()}}
        entry['nominal_visible_rays']=visible_box_rays(origin,nominal@transform[:3,:3].T,target)
        entry['pixel_visible_rays']=visible_box_rays(origin,sampled@transform[:3,:3].T,target)
        entry['placement_detected']=max(counts['obstacle'])>0
        report['targets'].append(entry)
    assert next(t for t in report['targets'] if t['name']=='baseline')['placement_detected'],'large baseline target not detected'
    report['matching']='Known box volume expanded 5 mm; world Z >5 mm. Target-region matches, not simulator object-ID labels.'
    report['denominator']='Six placements per phase; repeated stationary scans characterize stability, not independent trials.'
    unmatched=[]
    for ns in stable:
        p=body(streams['obstacle'][ns]); near=np.linalg.norm(p[:,:2],axis=1)<=1.2
        assigned=np.zeros(len(p),dtype=bool)
        for target in targets(phase): assigned|=matched_body(p,target)
        unmatched.append(int((near&~assigned).sum()))
    report['unmatched_confirmed_points_within_1p2m']=dict(min=min(unmatched),max=max(unmatched))
    # Small diagnostic comparison on the same measured points, without changing
    # the production two-point / 4 cm baseline or counting it as new placements.
    representative=stable[len(stable)//2]
    p=body(filtered[representative]); candidates=np.unique(p[p[:,2]+height>.015],axis=0)
    distance2=((candidates[:,None,:]-candidates[None,:,:])**2).sum(axis=2)
    report['offline_support_diagnostics']=[]
    for radius,minimum in [(.02,2),(.04,2),(.04,3)]:
        supported=candidates[(distance2<=radius*radius).sum(axis=1)>=minimum]
        report['offline_support_diagnostics'].append(dict(radius_m=radius,minimum_support=minimum,
            unique_target_points={t['name']:int(matched_body(supported,t).sum()) for t in targets(phase)}))
    (folder/output_name).write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    import argparse
    from pathlib import Path
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--phase-deg',type=float,required=True)
    args=parser.parse_args(); folder=args.folder.resolve()
    def read(name): return {int(p.stem):deserialize_message(p.read_bytes(),PointCloud2) for p in (folder/name).glob('*.cdr')}
    scans={int(k):v for k,v in json.loads((folder/'scan-results.json').read_text()).items()}
    streams={name:read(name) for name in ['obstacle','clearing','ground','traversable','unconfirmed','unknown']}
    report=score(folder,folder/'lidar.yaml',read('raw'),read('filtered'),scans,streams,args.phase_deg,
                 output_name='classification-reanalysis.json')
    print(json.dumps(report,indent=2))
