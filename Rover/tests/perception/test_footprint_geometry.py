"""Independent model surface/sweep controls for the costmap footprint."""
import math
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from test_model_geometry import ROVER,load,model,geometry

footprint=load(ROVER/'launch/perception/footprint_geometry.py','tested_footprint')
launch=load(ROVER/'launch/perception/costmap.launch.py','tested_costmap_launch')


def inside(hull,points):
    hull=np.array(hull); edge=np.roll(hull,-1,axis=0)-hull
    delta=points[:,None,:2]-hull[None,:,:]
    return np.all(edge[None,:,0]*delta[:,:,1]-edge[None,:,1]*delta[:,:,0]>=-1e-10)


def test_hull_contains_full_model_at_many_wheel_angles():
    text=model.robot_description(ROVER/'config/sensors/imu.yaml',ROVER/'config/sensors/lidar.yaml')
    hull=footprint.footprint(text); primitives=geometry.geometry_parameters(text)
    robot=ET.fromstring(text); joints={j.find('child').get('link'):j for j in robot.findall('joint')}
    def transform(frame,angle):
        if frame=='base_link': return np.eye(4)
        joint=joints[frame]; origin=joint.find('origin'); pose=np.eye(4)
        if origin is not None:
            pose[:3,:3]=Rotation.from_euler('xyz',list(map(float,origin.get('rpy','0 0 0').split()))).as_matrix()
            pose[:3,3]=list(map(float,origin.get('xyz','0 0 0').split()))
        if joint.get('type')=='continuous':
            axis=np.array(list(map(float,joint.find('axis').get('xyz').split())))
            pose[:3,:3]=pose[:3,:3]@Rotation.from_rotvec(axis/np.linalg.norm(axis)*angle).as_matrix()
        return transform(joint.find('parent').get('link'),angle)@pose
    for angle in np.linspace(-math.pi,math.pi,19):
        for key in primitives['geometry.ids']:
            value=lambda field:primitives[f'geometry.{key}.{field}']
            d=value('dimensions'); shape=value('shape')
            if shape=='box':
                p=np.array([[x,y,z] for x in [-d[0]/2,d[0]/2] for y in [-d[1]/2,d[1]/2] for z in [-d[2]/2,d[2]/2]])
            elif shape=='cylinder':
                p=np.array([[d[0]*math.cos(a),d[0]*math.sin(a),z] for a in np.linspace(0,2*math.pi,41) for z in [-d[1]/2,d[1]/2]])
            else: p=d[0]*np.vstack([np.eye(3),-np.eye(3)])
            p=p@np.array(value('rotation')).reshape(3,3).T+value('translation')
            t=transform(value('frame'),angle); p=p@t[:3,:3].T+t[:3,3]
            assert inside(hull,p), (value('frame'),angle)
    h=np.array(hull)
    assert len(hull)>4 and h[:,0].max()==pytest.approx(.1125)
    assert h[:,1].max()==pytest.approx(.0651)  # Includes track marker overhang.


def test_mount_and_track_changes_expand_model_footprint(tmp_path):
    lidar=yaml.safe_load((ROVER/'config/sensors/lidar.yaml').read_text())
    lidar['mount']['x_m']=.35
    p=tmp_path/'lidar.yaml';p.write_text(yaml.safe_dump(lidar))
    description=model.robot_description(ROVER/'config/sensors/imu.yaml',p)
    assert np.array(footprint.footprint(description))[:,0].max()>.35
    robot=ET.fromstring(description)
    for name in ['left_track','left_wheel','left_rear_wheel']:
        origin=robot.find(f"joint/child[@link='{name}']/../origin")
        xyz=origin.get('xyz').split();xyz[1]='0.2';origin.set('xyz',' '.join(xyz))
    assert np.array(footprint.footprint(ET.tostring(robot)))[:,1].max()>.21


@pytest.mark.parametrize('fault',['zero_resolution','large_grid','rate','clearing','footprint_clear','zero_persistence','frame','range',
                                   'plugin','marking_clears','clearing_marks','inflation','source_topic',
                                   'host_rate','health_timeouts'])
def test_invalid_or_unapproved_costmap_configuration_fails(tmp_path,fault):
    data=yaml.safe_load((ROVER/'config/perception/costmap.yaml').read_text()); c=data['local_costmap']['ros__parameters']
    if fault=='zero_resolution': c['resolution']=0
    if fault=='large_grid': c['width']=1000
    if fault=='rate': c['publish_frequency']=100
    if fault=='clearing': c['obstacle_layer']['clearing']['clearing']=True
    if fault=='footprint_clear': c['obstacle_layer']['footprint_clearing_enabled']=True
    if fault=='zero_persistence': c['obstacle_layer']['marking']['observation_persistence']=0.
    if fault=='frame': c['global_frame']='map'
    if fault=='plugin': c['plugins']=['static_layer']
    if fault=='marking_clears': c['obstacle_layer']['marking']['clearing']=True
    if fault=='clearing_marks': c['obstacle_layer']['clearing']['marking']=True
    if fault=='inflation': c['inflation_layer']['cost_scaling_factor']=-1.
    if fault=='source_topic': c['obstacle_layer']['marking']['topic']='/perception/obstacle_points'
    if fault=='host_rate': c['update_frequency']=100.
    if fault in ['range','health_timeouts']:
        perception=yaml.safe_load((ROVER/'config/perception/perception.yaml').read_text())
        if fault=='range': perception['rover_perception']['ros__parameters']['range_max_m']=50.
        if fault=='health_timeouts': perception['rover_perception']['ros__parameters']['health.warning_sec']=0.
        (tmp_path/'perception.yaml').write_text(yaml.safe_dump(perception))
    p=tmp_path/'costmap.yaml';p.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        launch.parameters(p,tmp_path/'perception.yaml' if fault in ['range','health_timeouts'] else ROVER/'config/perception/perception.yaml',
                          ROVER/'config/sensors/lidar.yaml',ROVER/'config/sensors/imu.yaml')
