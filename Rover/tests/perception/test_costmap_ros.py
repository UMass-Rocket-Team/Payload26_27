"""Installed Nav2 contracts, plus a deliberately unsafe test-only clearing control."""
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
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock
from rover_map_bridge.msg import Snapshot
from sensor_msgs.msg import PointCloud2,PointField
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
import yaml

from test_model_geometry import ROVER,load

launch=load(ROVER/'launch/perception/costmap.launch.py','costmap_contract_launch')


class Rig:
    def __init__(self,folder,unsafe_clearing=False):
        self.unsafe_clearing=unsafe_clearing
        self.folder=folder;self.now=10.;self.pose=[0.,0.,0.,0.];self.maps=[]
        self.domain=180+os.getpid()%20
        self.context=Context();rclpy.init(context=self.context,domain_id=self.domain)
        self.node=rclpy.create_node('costmap_contract_test',context=self.context)
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node)
        self.clock=self.node.create_publisher(Clock,'/clock',10)
        self.tf=TransformBroadcaster(self.node);self.static=StaticTransformBroadcaster(self.node)
        sensor=TransformStamped();sensor.header.frame_id='base_link';sensor.child_frame_id='lidar_link'
        sensor.transform.translation.x=.075;sensor.transform.translation.z=.0825;sensor.transform.rotation.w=1.
        self.static.sendTransform(sensor)
        self.mark=self.node.create_publisher(PointCloud2,'/perception/obstacle_points',qos_profile_sensor_data)
        self.clear=self.node.create_publisher(PointCloud2,'/perception/clearing_points',qos_profile_sensor_data)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid,'/local_costmap/costmap',self.maps.append,qos)
        env={**os.environ,'ROS_DOMAIN_ID':str(self.domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST'}
        self.log=(folder/'launch.log').open('w')
        if unsafe_clearing:
            config=launch.parameters(ROVER/'config/perception/costmap.yaml',ROVER/'config/perception/perception.yaml',
                ROVER/'config/sensors/lidar.yaml',ROVER/'config/sensors/imu.yaml')
            config['use_sim_time']=True
            config['obstacle_layer']['clearing']['clearing']=True
            # Diagnostic only: bypass the production launch's explicit clearing gate.
            p=folder/'UNSAFE-test-only.yaml';p.write_text(yaml.safe_dump({'/**':{'ros__parameters':config}}))
            command=[str(Path(get_package_prefix('rover_perception'))/'lib/rover_perception/local_costmap'),
                     '--ros-args','-r','__node:=local_costmap','-r','__ns:=/local_costmap','--params-file',str(p)]
            if os.environ.get('COSTMAP_TEST_GDB')=='1':
                command=['gdb','-batch','-ex','handle SIGINT nostop noprint pass','-ex','run',
                         '-ex','thread apply all bt','--args',*command]
        else:
            command=['ros2','launch',str(ROVER/'launch/perception/costmap.launch.py')]
        self.process=subprocess.Popen(command,env=env,stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
        if unsafe_clearing:
            client=self.node.create_client(ChangeState,'/local_costmap/local_costmap/change_state')
            self.until(client.service_is_ready,10)
            for transition in [1,3]:
                request=ChangeState.Request();request.transition.id=transition
                future=client.call_async(request);self.until(future.done,10)
                assert future.result().success
        self.until(lambda:bool(self.maps),15)
        self.until(lambda:self.mark.get_subscription_count()>0,5)
        # Public ingress can be ready before Nav2's internal marking
        # subscriber. Wait for both ends before sending a one-shot cloud.
        topic='/perception/costmap_input/marking'
        self.until(lambda:self.node.count_publishers(topic)==1 and self.node.count_subscribers(topic)==1,5)

    def stamp(self,stamp,seconds=None):
        stamp.sec,stamp.nanosec=divmod(round((self.now if seconds is None else seconds)*1e9),10**9)

    def pump(self,duration=.25):
        end=time.monotonic()+duration
        while time.monotonic()<end:
            tick_started=time.monotonic()
            self.now+=.01
            clock=Clock();self.stamp(clock.clock);self.clock.publish(clock)
            tf=TransformStamped();tf.header.frame_id='odom';tf.child_frame_id='base_link'
            self.stamp(tf.header.stamp,self.now+getattr(self,'pose_tf_offset',.02))
            x,y,z,yaw=self.pose
            tf.transform.translation.x=x;tf.transform.translation.y=y;tf.transform.translation.z=z
            tf.transform.rotation.z=math.sin(yaw/2);tf.transform.rotation.w=math.cos(yaw/2)
            if getattr(self,'publish_pose_tf',True):
                self.tf.sendTransform(tf)
                if hasattr(self, 'on_pose'):
                    self.on_pose(tf)
            self.executor.spin_once(timeout_sec=.01)
            if hasattr(self, 'tick_work'):
                self.tick_work()
            # Message arrivals must not accelerate the simulated clock. Keep
            # these freshness controls approximately at real-time factor one.
            remaining=.01-(time.monotonic()-tick_started)
            if remaining>0:time.sleep(remaining)
        assert self.process.poll() is None, (self.folder/'launch.log').read_text()[-3000:]

    def until(self,predicate,timeout=4):
        end=time.monotonic()+timeout
        while not predicate() and time.monotonic()<end:self.pump(.05)
        assert predicate(), (self.folder/'launch.log').read_text()[-3000:]

    def cloud(self,points,*,clearing=False,age=0):
        # World-coordinate fixture points -> original lidar frame using known
        # TF, independently of Nav2. Physical origin is offset from body center.
        x,y,z,yaw=self.pose;c,s=math.cos(yaw),math.sin(yaw)
        data=[]
        for px,py,pz in points:
            dx,dy=px-x,py-y
            data.append((c*dx+s*dy-.075,-s*dx+c*dy,pz-z-.0825))
        cloud=PointCloud2(height=1,width=len(data),point_step=12,row_step=12*len(data))
        cloud.header.frame_id='lidar_link';self.stamp(cloud.header.stamp,self.now-age)
        cloud.fields=[PointField(name=a,offset=i*4,datatype=7,count=1) for i,a in enumerate('xyz')]
        cloud.data=b''.join(struct.pack('<fff',*p) for p in data)
        (self.clear if clearing else self.mark).publish(cloud)
        return cloud

    def cost(self,x,y):
        grid=self.maps[-1];i=int(math.floor((x-grid.info.origin.position.x)/grid.info.resolution))
        j=int(math.floor((y-grid.info.origin.position.y)/grid.info.resolution))
        if not 0<=i<grid.info.width or not 0<=j<grid.info.height:return None
        return grid.data[j*grid.info.width+i]

    def lethal_near(self,x,y):
        return any(self.cost(x+dx,y+dy)==100 for dx in [-.015,0,.015] for dy in [-.015,0,.015])

    def close(self):
        if self.unsafe_clearing and self.process.poll() is None:
            client=self.node.create_client(ChangeState,'/local_costmap/local_costmap/change_state')
            for transition in [4,2]:  # Deactivate / clean up before standalone shutdown.
                request=ChangeState.Request();request.transition.id=transition
                future=client.call_async(request);self.until(future.done,3)
                assert future.result().success
        if self.unsafe_clearing and os.environ.get('COSTMAP_TEST_GDB')=='1':os.killpg(self.process.pid,signal.SIGINT)
        else:self.process.send_signal(signal.SIGINT)
        try:self.process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid,signal.SIGTERM);self.process.wait(timeout=5)
        self.log.close()
        text=(self.folder/'launch.log').read_text()
        (self.folder/'summary.json').write_text(json.dumps(dict(maps=len(self.maps),launch_exit=self.process.returncode,
            last_stamp_ns=round(self.now*1e9)))+'\n')
        self.executor.shutdown();self.node.destroy_node();self.context.shutdown()
        assert 'process has died' not in text and 'exit code -11' not in text,text[-2000:]
        assert self.process.returncode==0


def test_snapshot_follows_guarded_marking_and_expires(tmp_path):
    r=Rig(tmp_path)
    try:
        snapshots=[]
        r.node.create_subscription(Snapshot,'/perception/map_snapshot',snapshots.append,10)
        r.until(lambda:r.node.count_subscribers('/perception/map_snapshot')>0)
        r.pump(.4)
        assert not any(s.valid for s in snapshots)
        def acquire(points):
            cloud=r.cloud(points)
            r.until(lambda: snapshots and snapshots[-1].valid and
                    snapshots[-1].observation_stamp==cloud.header.stamp)
            return snapshots[-1]
        free=acquire([])
        assert len(free.cells)==600*600 and set(free.cells)=={0}
        assert free.pose.header.frame_id=='odom' and free.base_frame=='base_link'
        assert len(free.padded_footprint)>4
        marked=acquire([(1.01,.21,.03)])
        assert marked.epoch==free.epoch and marked.generation>free.generation
        assert 254 in marked.cells and 253 in marked.cells
        assert any(0<cell<253 for cell in marked.cells)
        assert 255 not in marked.cells
        r.until(lambda:not snapshots[-1].valid)
        assert snapshots[-1].generation>marked.generation
        assert r.lethal_near(1.01,.21)
        r.pose=[.4,0.,0.,0.]
        shifted=acquire([])
        assert shifted.origin_x>marked.origin_x and 254 in shifted.cells
        r.publish_pose_tf=False
        for _ in range(6):
            r.cloud([])
            r.pump(.1)
        assert not snapshots[-1].valid
    finally:r.close()


def test_map_lifecycle_motion_drift_and_persistence(tmp_path):
    r=Rig(tmp_path)
    try:
        grid=r.maps[-1]
        assert grid.header.frame_id=='odom' and grid.info.width==600 and grid.info.resolution==pytest.approx(.02)
        assert set(grid.data)=={0},'Unmarked cells start free'
        # An initial display grid alone cannot prove that the marking
        # buffer, sensor transform and guarded update loop are ready.
        snapshots=[]
        r.node.create_subscription(Snapshot,'/perception/map_snapshot',snapshots.append,10)
        deadline=time.monotonic()+4
        while time.monotonic()<deadline and not any(s.valid for s in snapshots):
            r.cloud([])
            r.pump(.1)
        assert any(s.valid for s in snapshots)
        r.cloud([(1.01,.21,.03)])
        r.until(lambda:r.lethal_near(1.01,.21))
        assert 0<r.cost(1.01+.12,.21)<100,'Graded inflation missing'
        assert r.cost(3.,3.)==0
        assert r.cost(3.01,.21)==0
        r.cloud([(3.01,.21,.03)])
        r.until(lambda:r.lethal_near(3.01,.21))
        # Missing/occluded/physically removed target: no new evidence clears it.
        for _ in range(5):r.cloud([]);r.cloud([],clearing=True);r.pump(.12)
        assert r.lethal_near(1.01,.21)
        # Passing a high ray must NOT clear the short block in this prototype.
        r.cloud([(2.01,.21,1.)],clearing=True);r.pump(.4)
        assert r.lethal_near(1.01,.21)
        # Translation and rotation keep occupied cells in odom, including new observations.
        r.pose=[.4,-.2,0.,math.pi/2];r.cloud([]);r.pump(.4)
        assert r.lethal_near(1.01,.21)
        r.cloud([(1.51,-.31,.03)]);r.until(lambda:r.lethal_near(1.51,-.31))
        # Drift through the old [0,2] m Z filters must not discard C's points.
        for z,point in [(-5.,(2.01,.61,-5.02)),(5.,(2.51,.81,5.03))]:
            r.pose[2]=z;r.pump(.2);r.cloud([point]);r.until(lambda:r.lethal_near(*point[:2]))
        # Crossing the rover footprint cannot erase a known low hazard.
        r.pose=[1.01,.21,0.,0.];r.cloud([]);r.pump(.5);assert r.lethal_near(1.01,.21)
        # Evict from rolling window, then return. Positive persistence prevents
        # Nav2 from replaying its last old cloud and resurrecting evicted cells.
        r.pose=[20.,0.,0.,0.];r.cloud([]);r.pump(.7);assert r.cost(1.01,.21) is None
        r.pose=[0.,0.,0.,0.];r.cloud([]);r.pump(.7);assert r.cost(1.01,.21)==0
        assert not r.lethal_near(2.51,.81)
        # Delayed internal observation is purged, not marked at receipt time.
        r.cloud([(1.01,.21,.03)],age=2.);r.pump(.4);assert not r.lethal_near(1.01,.21)
        r.cloud([(1.01,.21,.03)]);r.until(lambda:r.lethal_near(1.01,.21))
        # Sensor 3-D processing cap is 10 m; map window clips outside 6 m.
        assert r.cost(7.,0.) is None
        assert not r.node.get_publishers_info_by_topic('/rover/cmd_vel')
        assert not r.node.get_publishers_info_by_topic('/diff_drive_controller/cmd_vel')
    finally:r.close()


def test_stock_projected_clearing_false_clears_pass_over_ray(tmp_path):
    r=Rig(tmp_path,unsafe_clearing=True)
    try:
        # Collinear in XY, but the physical ray from z=.0825 to z=1 passes
        # far above the 30 mm obstacle. A 2D clear is deliberately incorrect.
        r.cloud([(1.01,0.,.03)]);r.until(lambda:r.lethal_near(1.01,0.))
        r.cloud([]);r.pump(.4)  # Expire marking buffer, retain occupied grid cell.
        r.cloud([])  # Keep the marking source current while testing clearing.
        r.cloud([(2.01,0.,1.)],clearing=True)
        r.until(lambda:r.cost(1.01,0.)==0)
        (tmp_path/'PASS_OVER_GATE_UNRESOLVED.txt').write_text(
            'Stock projected clearing erased a 30 mm obstacle despite the ray passing above it.\n'
            'Production prototype keeps clearing disabled; physical removal cannot clear yet.\n')
    finally:r.close()
