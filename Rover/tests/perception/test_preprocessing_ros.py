"""Executable-level raw-cloud/TF contract checks, without Gazebo or localization."""
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState, PointCloud2, PointField
from rosgraph_msgs.msg import Clock
import yaml
from ament_index_python.packages import get_package_prefix

from test_model_geometry import ROVER, geometry, load, model
from test_ground_geometry import ground

EXECUTABLE=os.environ.get('PERCEPTION_EXECUTABLE')
pytestmark=pytest.mark.skipif(not EXECUTABLE,reason='run through rover_perception colcon test')


def set_stamp(stamp, seconds):
    ns=round(seconds*1e9)
    stamp.sec,stamp.nanosec=divmod(ns,10**9)


def packed(points, seconds):
    c=PointCloud2(height=1,width=len(points),point_step=16,row_step=16*len(points))
    c.header.frame_id='lidar_link'
    set_stamp(c.header.stamp,seconds)
    c.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
              for i,k in enumerate(('x','y','z'))]
    c.data=b''.join(struct.pack('<fffI',*p,i+100) for i,p in enumerate(points))
    return c


@pytest.mark.parametrize('changed_mount',[False,True])
def test_model_tf_filtering_faults_and_recovery(tmp_path, changed_mount):
    lidar=yaml.safe_load((ROVER/'config/sensors/lidar.yaml').read_text())
    if changed_mount:
        lidar['mount'].update(x_m=.060,y_m=-.010,z_m=.0525,roll_rad=.1,pitch_rad=-.15,yaw_rad=.5)
    config=tmp_path/'lidar.yaml'; config.write_text(yaml.safe_dump(lidar))
    # Only the existing sensor config changes. Both RSP and A consume its expanded model.
    description=model.robot_description(ROVER/'config/sensors/imu.yaml',config)
    calibration=load(ROVER/'launch/localization/calibration.py','test_perception_calibration')
    extrinsic=calibration.point_lio_extrinsic_parameters(description)
    rotation=np.array(extrinsic['mapping.extrinsic_R']).reshape(3,3)
    translation=np.array(extrinsic['mapping.extrinsic_T'])
    params={**geometry.geometry_parameters(description), **ground.ground_parameters(description), 'use_sim_time':True,
            'publish_filtered':True,'publish_stats':True,'publish_categories':True,'tf_timeout_sec':.03}
    paramfile=tmp_path/'perception.yaml'
    paramfile.write_text(yaml.safe_dump({'rover_perception':{'ros__parameters':params}}))
    rspfile=tmp_path/'rsp.yaml'
    rspfile.write_text(yaml.safe_dump({'robot_state_publisher':{'ros__parameters':
                      {'robot_description':description,'use_sim_time':True,'publish_frequency':100.}}}))
    domain=160+os.getpid()%20+int(changed_mount)
    env={**os.environ,'ROS_DOMAIN_ID':str(domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST'}
    ctx=Context(); rclpy.init(context=ctx,domain_id=domain)
    node=rclpy.create_node('preprocessing_contract_test',context=ctx)
    executor=SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    clock=node.create_publisher(Clock,'/clock',10)
    joints=node.create_publisher(JointState,'/joint_states',10)
    raw=node.create_publisher(PointCloud2,'/lidar/points',qos_profile_sensor_data)
    outputs,stats=[],[]
    categories={name:[] for name in ['obstacle','clearing','ground','traversable','unconfirmed','unknown']}
    for name,received in categories.items():
        node.create_subscription(PointCloud2,'/perception/'+name+'_points',received.append,qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/perception/filtered_points',outputs.append,qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray,'/perception/preprocessing_stats',stats.append,qos_profile_sensor_data)
    logs=[]; processes=[]; now=[10.]

    def pump(seconds=.15, wheel_tf=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            c=Clock(); set_stamp(c.clock,now[0]); clock.publish(c)
            if wheel_tf:
                j=JointState(); set_stamp(j.header.stamp,now[0])
                j.name=['left_wheel_joint','left_rear_wheel_joint','right_wheel_joint','right_rear_wheel_joint']
                j.position=[.25]*4
                joints.publish(j)
            executor.spin_once(timeout_sec=.01)

    def send(c, wheel_tf=True):
        before=len(stats)
        raw.publish(c)
        end=time.monotonic()+2
        while len(stats)==before and time.monotonic()<end:
            pump(.02,wheel_tf)
        assert len(stats)>before, 'no per-scan result'
        s=stats[-1].status[0]
        return s,{v.key:v.value for v in s.values}

    try:
        for name,command in [
            ('rsp',[str(Path(get_package_prefix('robot_state_publisher'))/'lib/robot_state_publisher/robot_state_publisher'),
                    '--ros-args','--params-file',str(rspfile)]),
            ('perception',[EXECUTABLE,'--ros-args','--params-file',str(paramfile)])]:
            log=(tmp_path/(name+'.log')).open('w'); logs.append(log)
            processes.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT))
        pump(1.8)
        assert all(p.poll() is None for p in processes)
        assert raw.get_subscription_count()==1
        now[0]+=.1; pump()
        body=np.array([[0,0,0],[0,.0545,-.025],[1,0,.1],[0,.0545,.010],[0,0,.100]])
        sensor=(rotation.T@(body-translation).T).T
        c=packed(sensor,now[0])
        s,values=send(c)
        assert s.message=='ok'
        assert {k:int(values[k]) for k in ['input','self','retained']}=={'input':5,'self':2,'retained':3}
        assert [float(values['sensor_origin_body_'+axis]) for axis in 'xyz']==pytest.approx(translation,abs=1e-6)
        assert values['ground_valid']=='1'
        assert float(values['ground_offset_m'])==pytest.approx(.0525)
        assert [float(values['ground_normal_'+axis]) for axis in 'xyz']==[0.,0.,1.]
        assert float(values['signed_height_min_m'])==pytest.approx(.0625,abs=1e-6)
        assert float(values['signed_height_max_m'])==pytest.approx(.1525,abs=1e-6)
        assert values['classification_valid']=='1' and values['obstacles']=='0' and values['unconfirmed']=='3'
        pump()
        out=outputs[-1]
        assert out.header==c.header and out.fields==c.fields
        assert bytes(out.data)==bytes(c.data[32:])  # All fields/padding and sensor coordinates preserved.
        initial_outputs=len(outputs)
        initial_categories={k:len(v) for k,v in categories.items()}
        assert categories['obstacle'][-1].width==0 and categories['clearing'][-1].width==0
        s,values=send(c)
        assert values['valid']=='0' and s.message=='stale_future_or_nonincreasing_stamp'
        assert values['ground_valid']=='0'

        for fault in ['schema','frame','empty','all_invalid','old_stamp','future_stamp','zero_stamp','invalid_stamp']:
            now[0]+=.1; pump()
            c=packed([[1,0,0]],now[0])
            if fault=='schema': c.row_step=1
            if fault=='frame': c.header.frame_id='wrong'
            if fault=='empty': c=packed([],now[0])
            if fault=='all_invalid': c=packed([[math.inf,0,0]],now[0])
            if fault=='old_stamp': set_stamp(c.header.stamp,now[0]-1)
            if fault=='future_stamp': set_stamp(c.header.stamp,now[0]+1)
            if fault=='zero_stamp': set_stamp(c.header.stamp,0)
            if fault=='invalid_stamp': c.header.stamp.nanosec=1000000000
            s,values=send(c)
            assert values['valid']=='0', (fault,s.message)
            pump(.05)
            assert len(outputs)==initial_outputs, fault
            assert {k:len(v) for k,v in categories.items()}==initial_categories, fault

        # A valid static sensor transform exists, but wheel-link TF is older than
        # this acquisition. Latest-TF fallback would incorrectly pass this scan.
        now[0]+=.2; pump(.1,False)
        s,values=send(packed([[1,0,0]],now[0]),False)
        assert s.message=='missing_or_invalid_acquisition_tf'
        assert values['valid']=='0'
        pump(.05,False)
        assert len(outputs)==initial_outputs
        assert {k:len(v) for k,v in categories.items()}==initial_categories
        now[0]+=.1; pump()
        s,values=send(packed([[1,0,0]],now[0]))
        assert s.message=='ok' and values['retained']=='1'
        pump()
        assert len(outputs)==initial_outputs+1

        # Known body-coordinate ground/traversable, supported/isolated high
        # points and a below-ground ambiguity. Duplicate XYZ has another raw
        # attribute but must not create another supporting physical location.
        now[0]+=.1; pump()
        body=np.array([[.25,0,-.0525],[.3,0,-.0425],[.4,0,-.0275],[.425,0,-.0275],
                       [.7,0,-.0275],[.8,0,-.0625],[.4,0,-.0275]])
        sensor=(rotation.T@(body-translation).T).T
        c=packed(sensor,now[0]); s,values=send(c); pump()
        assert values['classification_valid']=='1'
        assert {k:int(values[k]) for k in ['ground','traversable','unknown','unconfirmed','obstacles','unique_candidates']}=={
            'ground':1,'traversable':1,'unknown':1,'unconfirmed':1,'obstacles':3,'unique_candidates':3}
        expected={'ground':[0],'traversable':[1],'obstacle':[2,3,6],'unconfirmed':[4],'unknown':[5],'clearing':[]}
        for name,indices in expected.items():
            out=categories[name][-1]
            assert out.header==c.header and out.fields==c.fields
            assert bytes(out.data)==b''.join(bytes(c.data[i*16:(i+1)*16]) for i in indices)
        assert values['qualified_clearing']=='0'

        now[0]+=.1; pump()
        c=packed((rotation.T@(-translation)).reshape(1,3),now[0])
        s,values=send(c); pump()
        assert s.message=='valid_self_only' and values['classification_valid']=='1'
        assert all(v[-1].header==c.header and v[-1].width==0 for v in categories.values())
    finally:
        for p in reversed(processes):
            if p.poll() is None: p.send_signal(signal.SIGINT)
            try: p.wait(timeout=10)
            except subprocess.TimeoutExpired: p.kill(); p.wait(timeout=3)
        for log in logs: log.close()
        executor.shutdown(); node.destroy_node(); rclpy.shutdown(context=ctx)
    assert all(p.returncode==0 for p in processes)


@pytest.mark.parametrize('bad',['missing_geometry','bad_range','missing_ground','wrong_ground_frame','bad_ground',
                               'bad_support','bad_radius','bad_thresholds','bad_health_order','bad_health_nan',
                               'bad_health_age'])
def test_invalid_configuration_fails_startup(tmp_path,bad):
    text=model.robot_description(ROVER/'config/sensors/imu.yaml',ROVER/'config/sensors/lidar.yaml')
    config={**geometry.geometry_parameters(text), **ground.ground_parameters(text)}
    if bad=='missing_geometry': config.pop('geometry.ids')
    if bad=='bad_range': config['range_max_m']=-.1
    if bad=='missing_ground': config.pop('ground.support_height_m')
    if bad=='wrong_ground_frame': config['ground.frame']='odom'
    if bad=='bad_ground': config['ground.support_height_m']=-.1
    if bad=='bad_support': config['minimum_obstacle_support']=1
    if bad=='bad_radius': config['support_radius_m']=0.
    if bad=='bad_thresholds': config.update(ground_tolerance_m=.02,traversable_height_m=.015)
    if bad=='bad_health_order': config.update({'health.warning_sec':.5,'health.unavailable_sec':.3})
    if bad=='bad_health_nan': config['health.warning_sec']=math.nan
    if bad=='bad_health_age': config['max_scan_age_sec']=.4
    path=tmp_path/'invalid.yaml'
    path.write_text(yaml.safe_dump({'rover_perception':{'ros__parameters':config}}))
    result=subprocess.run([EXECUTABLE,'--ros-args','--params-file',str(path)],
                          capture_output=True,text=True,timeout=10)
    assert result.returncode!=0
    assert 'FATAL' in result.stderr
