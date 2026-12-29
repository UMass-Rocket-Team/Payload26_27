"""Passive E health, guarded Nav2 ingress and epoch/fault recovery contracts.

Controlled ROS clocks/TF exercise the installed binaries, without ground truth,
Gazebo, Point-LIO or any motion-command publisher.
"""
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from rover_map_bridge.msg import Snapshot
from sensor_msgs.msg import JointState, PointCloud2
import yaml

from test_costmap_ros import Rig
from test_preprocessing_ros import packed
from test_model_geometry import ROVER, geometry, model
from test_ground_geometry import ground


def values(status):
    return {p.key:p.value for p in status.values}


class HealthRig(Rig):
    def __init__(self,folder):
        super().__init__(folder)
        self.diagnostics=[]; self.costmap_status=[];self.obstacles=[]
        self.raw_on=False;self.fault=None;self.output_blocked=False
        self.node.create_subscription(DiagnosticArray,'/diagnostics',self.diagnostics.append,10)
        self.node.create_subscription(DiagnosticArray,'/perception/costmap_status',self.costmap_status.append,1)
        self.node.create_subscription(PointCloud2,'/perception/obstacle_points',self.obstacles.append,qos_profile_sensor_data)
        self.raw=self.node.create_publisher(PointCloud2,'/lidar/points',qos_profile_sensor_data)
        self.joints=self.node.create_publisher(JointState,'/joint_states',10)
        description=model.robot_description(ROVER/'config/sensors/imu.yaml',ROVER/'config/sensors/lidar.yaml')
        params={**geometry.geometry_parameters(description),**ground.ground_parameters(description),
                'use_sim_time':True,'tf_timeout_sec':.025}
        rsp={'robot_description':description,'use_sim_time':True,'publish_frequency':100.}
        self.children=[];self.child_logs=[]
        env={**os.environ,'ROS_DOMAIN_ID':str(self.domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST'}
        for package,executable,parameters in [('robot_state_publisher','robot_state_publisher',rsp),
                                               ('rover_perception','perception_node',params)]:
            path=folder/(executable+'.yaml');path.write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
            command=[str(Path(get_package_prefix(package))/'lib'/package/executable),'--ros-args','--params-file',str(path)]
            # Remapping only this producer simulates observation-path loss while
            # raw LiDAR, TF and successful classification continue running.
            if executable=='perception_node':
                command+=['-r','/perception/obstacle_points:=/test/perception_obstacle_points']
            log=(folder/(executable+'.log')).open('w');self.child_logs.append(log)
            self.children.append(subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT))
        self.bridge=self.node.create_publisher(PointCloud2,'/perception/obstacle_points',qos_profile_sensor_data)
        self.node.create_subscription(PointCloud2,'/test/perception_obstacle_points',self.forward,qos_profile_sensor_data)
        self.timer=self.node.create_timer(.05,self.provide)
        self.until(lambda:self.raw.get_subscription_count()>0,8)
        self.pump(.4)

    def forward(self,cloud):
        if not self.output_blocked:self.bridge.publish(cloud)

    def provide(self):
        if self.fault!='tf':
            joints=JointState();self.stamp(joints.header.stamp)
            joints.name=['left_wheel_joint','left_rear_wheel_joint','right_wheel_joint','right_rear_wheel_joint']
            joints.position=[.25]*4;self.joints.publish(joints)
        if not self.raw_on:return
        # Body-coordinate floor sample: valid processing with zero obstacles.
        cloud=packed([[.425,0,-.135]],self.now-.04)
        if self.fault=='frame':cloud.header.frame_id='wrong'
        if self.fault=='schema':cloud.row_step=1
        if self.fault=='invalid':cloud=packed([[math.inf,0,0]],self.now-.04)
        if self.fault=='delayed':cloud=packed([[.425,0,-.135]],self.now-1.)
        self.raw.publish(cloud)

    def status(self,name='perception/pipeline'):
        messages=self.costmap_status if name=='perception/costmap' else self.diagnostics
        for message in reversed(messages):
            for status in message.status:
                if status.name==name:return status
        return None

    def state(self,name='perception/pipeline'):
        status=self.status(name)
        return values(status).get('state') if status else None

    def healthy(self):
        self.raw_on=True;self.fault=None;self.output_blocked=False
        self.until(lambda:self.state()=='HEALTHY' and self.state('perception/costmap')=='HEALTHY',6)

    def pause(self,seconds):
        # Keep executor and diagnostics active, but stop /clock and all sensor/TF
        # production. Receipt liveness must still expire in steady time.
        self.raw_on=False
        end=time.monotonic()+seconds
        while time.monotonic()<end:self.executor.spin_once(timeout_sec=.01)

    def close(self):
        self.timer.cancel()
        for child in reversed(self.children):
            if child.poll() is None:child.send_signal(signal.SIGINT)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:child.kill();child.wait(timeout=3)
        for log in self.child_logs:log.close()
        try:self.write_summary()
        finally:super().close()
        assert all(child.returncode==0 for child in self.children)

    def write_summary(self):
        (self.folder/'health-evidence.json').write_text(json.dumps({
            'diagnostics':[{ 'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
                'name':s.name,'reason':s.message,'level':int.from_bytes(s.level),'values':values(s)}
                for m in self.diagnostics for s in m.status],
            'costmap_status_count':len(self.costmap_status),'obstacle_outputs':len(self.obstacles)
        },indent=2)+'\n')


def test_pipeline_faults_empty_output_loss_recovery_and_logs(tmp_path):
    r=HealthRig(tmp_path)
    try:
        r.healthy()
        assert r.obstacles and r.obstacles[-1].width==0
        assert values(r.status())['obstacle_points']=='0'
        # An otherwise fresh 150 ms-old pose is inside E's 300 ms budget.
        # Its acquisition-time cloud waits for TF instead of being replaced by
        # every newer scan. Nav2's 50 ms lookup wait is not a pose-age limit.
        r.pose_tf_offset=-.15;r.pump(.8);r.healthy()
        assert float(values(r.status('perception/costmap'))['localization_acquisition_age_sec'])>.05
        r.pose_tf_offset=.02;r.pump(.3);r.healthy()
        for fault,reason in [('frame','wrong_sensor_frame'),('schema','invalid_payload_or_stride'),
                             ('invalid','no_valid_returns'),('delayed','stale_future_or_nonincreasing_stamp'),
                             ('tf','missing_or_invalid_acquisition_tf')]:
            r.fault=fault
            # Wheel TF failure requires advancing outside the last TF sample.
            r.until(lambda:r.state()=='UNAVAILABLE',4)
            status=r.status();assert status.level==status.ERROR
            assert values(status)['last_rejection']==reason,(fault,status)
            before=len(r.obstacles);r.pump(.25);assert len(r.obstacles)==before
            r.healthy()
        r.raw_on=False
        r.until(lambda:r.state()=='UNAVAILABLE',3)
        before=len(r.diagnostics);r.pump(2.2)
        messages=[s for m in r.diagnostics[before:] for s in m.status if s.name=='perception/pipeline']
        assert 1<=len(messages)<=3,'Expected ~1 Hz while unchanged, no per-tick diagnostic flood'
        r.healthy()
        maps=len(r.maps);r.output_blocked=True
        r.until(lambda:r.state()=='UNAVAILABLE',3)
        before=len(r.obstacles);r.pump(.25)
        assert len(r.obstacles)==before
        assert len(r.maps)>maps,'Test must include continuing publication of an old map'
        assert values(r.status())['classification_valid']=='true'
        assert float(values(r.status())['valid_processing_age_sec'])<.3
        r.healthy()
        r.publish_pose_tf=False
        r.until(lambda:r.state()=='UNAVAILABLE',3)
        assert 'localization_tf' in values(r.status('perception/costmap'))['last_update_blocker']
        assert float(values(r.status())['valid_processing_age_sec'])<.3
        r.publish_pose_tf=True;r.healthy()
        # A suspended map process cannot hide behind the last healthy status.
        text=(tmp_path/'launch.log').read_text()
        pid=int(re.search(r'\[local_costmap-1\]: process started with pid \[(\d+)\]',text).group(1))
        os.kill(pid,signal.SIGSTOP)
        try:
            r.until(lambda:r.state()=='UNAVAILABLE',3)
            assert float(values(r.status())['valid_processing_age_sec'])<.3
        finally:os.kill(pid,signal.SIGCONT)
        r.healthy()
        assert not r.node.get_publishers_info_by_topic('/rover/cmd_vel')
        assert not r.node.get_publishers_info_by_topic('/diff_drive_controller/cmd_vel')
    finally:r.close()
    log=(tmp_path/'perception_node.log').read_text()
    # The long unchanged source-loss interval is transition logged once. Every
    # deliberate fault/recovery has its own legitimate state transition.
    assert 'Scan rejected:' not in log


def test_pause_recovery_then_clock_rewind_latches_without_new_marking(tmp_path):
    r=HealthRig(tmp_path)
    try:
        snapshots=[]
        r.node.create_subscription(Snapshot,'/perception/map_snapshot',snapshots.append,10)
        r.healthy()
        r.until(lambda:snapshots and snapshots[-1].valid)
        r.raw_on=False;r.pump(.1)  # Drain empty fixture outputs before placing the retained target.
        r.cloud([(1.01,.21,.03)])
        r.until(lambda:r.lethal_near(1.01,.21))
        r.pause(.8)
        assert not snapshots[-1].valid
        assert r.state()=='UNAVAILABLE' and r.state('perception/costmap')=='UNAVAILABLE'
        assert r.lethal_near(1.01,.21)
        updates=int(values(r.status('perception/costmap'))['updates_total'])
        r.pause(.4)
        assert int(values(r.status('perception/costmap'))['updates_total'])==updates
        r.healthy()
        r.until(lambda:snapshots[-1].valid)
        # Rewind is latched even if time jumps forwards again between scans.
        r.raw_on=False
        r.now=1.;r.pump(.15)
        r.now=20.;r.pump(.15)
        r.raw_on=True;r.pump(.8)
        assert not snapshots[-1].valid
        assert r.state()=='UNAVAILABLE' and r.state('perception/costmap')=='UNAVAILABLE'
        assert 'clock_rewound' in r.status().message
        before=len(r.obstacles)
        r.cloud([(2.01,.61,.03)])
        r.pump(.5)
        assert r.lethal_near(1.01,.21)
        assert not r.lethal_near(2.01,.61)
        assert len(r.obstacles)==before+1  # Only the test-injected public cloud.
    finally:r.close()


def test_guarded_costmap_rejects_bad_direct_observations(tmp_path):
    r=Rig(tmp_path)
    try:
        statuses=[]
        r.node.create_subscription(DiagnosticArray,'/perception/costmap_status',statuses.append,1)
        r.until(lambda:bool(statuses))
        r.cloud([(1.01,.21,.03)]);r.until(lambda:r.lethal_near(1.01,.21))
        for fault in ['delayed','future','frame','schema','nan','below_min','above_max']:
            rejected=int(values(statuses[-1].status[0])['rejected_total'])
            cloud=packed([[2.,.6,0.]],r.now)
            if fault=='delayed':r.stamp(cloud.header.stamp,r.now-1.)
            if fault=='future':r.stamp(cloud.header.stamp,r.now+1.)
            if fault=='frame':cloud.header.frame_id='odom'
            if fault=='schema':cloud.row_step=1
            if fault=='nan':cloud=packed([[math.nan,0,0]],r.now)
            if fault=='below_min':cloud=packed([[.01,0,0]],r.now)
            if fault=='above_max':cloud=packed([[11.,0,0]],r.now)
            r.mark.publish(cloud);r.pump(.25)
            assert int(values(statuses[-1].status[0])['rejected_total'])>rejected,fault
            assert r.lethal_near(1.01,.21) and not r.lethal_near(2.075,.6)
            assert not r.lethal_near(.085,0.)
        r.cloud([(2.01,.61,.03)]);r.until(lambda:r.lethal_near(2.01,.61))
    finally:r.close()


def test_costmap_startup_without_clock_or_tf_remains_responsive(tmp_path):
    domain=200+os.getpid()%20
    context=Context();rclpy.init(context=context,domain_id=domain)
    node=rclpy.create_node('perception_paused_startup_test',context=context)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    diagnostics=[];maps=[]
    node.create_subscription(DiagnosticArray,'/diagnostics',diagnostics.append,10)
    node.create_subscription(OccupancyGrid,'/local_costmap/costmap',maps.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    env={**os.environ,'ROS_DOMAIN_ID':str(domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST'}
    log=(tmp_path/'paused-startup.log').open('w')
    process=subprocess.Popen(['ros2','launch',str(ROVER/'launch/perception/costmap.launch.py')],
        env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    def until(predicate,timeout=6):
        deadline=time.monotonic()+timeout
        while not predicate() and time.monotonic()<deadline:executor.spin_once(timeout_sec=.02)
        assert predicate(),(tmp_path/'paused-startup.log').read_text()[-2000:]
    try:
        until(lambda:diagnostics and any(values(s).get('state')=='UNAVAILABLE'
            for m in diagnostics for s in m.status))
        client=node.create_client(GetState,'/local_costmap/local_costmap/get_state')
        until(client.service_is_ready)
        future=client.call_async(GetState.Request());until(future.done)
        assert future.result().current_state.id==3  # Active, no blocking ROS-time TF wait.
        until(lambda:bool(maps))
        assert set(maps[-1].data)=={0}
        assert all(values(s).get('updates_total')=='0' for m in diagnostics for s in m.status)
        (tmp_path/'startup-evidence.json').write_text(json.dumps([
            {'reason':s.message,'state':values(s)['state']} for m in diagnostics for s in m.status],indent=2)+'\n')
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)
        log.close();executor.shutdown();node.destroy_node();context.shutdown()
    assert process.returncode==0
    assert 'process has died' not in (tmp_path/'paused-startup.log').read_text()
