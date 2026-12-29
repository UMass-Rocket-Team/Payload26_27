#!/usr/bin/env python3
"""D controlled free-corridor Gazebo test; native scene truth is offline only.

Stock 100 Hz IMU and actuator defaults. Synthetic C costmap, NOT perception.
Use a fresh folder, isolated serial ROS domain 219 and GZ partition, seed 42.
"""

from dataclasses import replace
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid
import argparse

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
import yaml

from authority_fixture import AuthorityRig, AuthorizedActions, ROOT
from nav2_fixture_config import NAMESPACE, profile
from rover_navigation.authority_ros import AuthorityClient
from rover_navigation.reference import Evidence, ReferenceSession
from rover_navigation.reference_ros import rigid, stamp_ns
from rover_navigation.route import generate_route, bind_route
from rover_navigation.route_config import load_route_config
from rover_navigation.tracking import SegmentTracker


def read_lifecycle_state(server):
    """Independent, read-only probe. The parent enforces the total 10 s deadline."""
    if server not in ('controller_server', 'behavior_server'):
        raise ValueError(server)
    rclpy.init(args=[])
    node = rclpy.create_node('lane_readiness_probe', enable_rosout=False)
    try:
        client = node.create_client(GetState, NAMESPACE + '/' + server + '/get_state')
        if not client.wait_for_service(timeout_sec=10):
            raise TimeoutError('GetState unavailable')
        # Allow the reply endpoint to match too. Never resend a request.
        time.sleep(.2)
        result = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, result, timeout_sec=10)
        if not result.done():
            raise TimeoutError('GetState reply missing')
        state = result.result().current_state
        print(f'{state.label} [{state.id}]')
    finally:
        node.destroy_node()
        rclpy.shutdown()


class SimRig(AuthorityRig):
    def __init__(self, folder):
        self.folder = folder.resolve()
        self.folder.mkdir(parents=True, exist_ok=False)
        (self.folder / 'tmp').mkdir()
        self.config, reference, self.cnc, self.parameters, polygon = profile(ROOT)
        self.parameters[NAMESPACE + '/controller_server']['ros__parameters']['odom_topic'] = '/odom'
        if getattr(self, 'lane_prototype', False):
            # Slow earlier near the endpoint. Keep the original goal checker,
            # speed floor, cruise speed and action deadline.
            follow = self.parameters[NAMESPACE + '/controller_server']['ros__parameters']['FollowPath']
            follow['approach_velocity_scaling_dist'] = .18
            if 'D_GOAL_ENTRY_PREFIX' in os.environ:
                from goal_entry_trial import PLUGIN
                follow['plugin'] = PLUGIN
        (self.folder / 'parameters.yaml').write_text(yaml.safe_dump(self.parameters, sort_keys=False))
        (self.folder / 'footprint.json').write_text(json.dumps(polygon))
        self.session = ReferenceSession(reference)
        self.context = Context()
        self.domain = 219
        self.env = {**os.environ, 'ROS_DOMAIN_ID': str(self.domain), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                    'GZ_PARTITION': 'navigation-d-' + uuid.uuid4().hex,
                    'TMPDIR': str(self.folder / 'tmp'), 'ROS_LOG_DIR': str(self.folder / 'ros-logs'),
                    'LIBGL_ALWAYS_SOFTWARE': '1', 'G2_REAL_GZ': shutil.which('gz'),
                    'G2_SCENE': 'rich', 'G2_SEED': '42', 'G2_RUN_ROOT': str(self.folder)}
        self.env['PATH'] = str(ROOT / 'tests/localization/fixtures/headless-bin') + os.pathsep + self.env['PATH']
        for name in ('DISPLAY', 'WAYLAND_DISPLAY'):
            self.env.pop(name, None)
        os.environ.update({k:self.env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')})
        rclpy.init(context=self.context, domain_id=self.domain)
        self.node = rclpy.create_node('component_d_sim_harness', context=self.context,
                                    parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.authority = AuthorityClient(self.node)
        self.generation, self.authorized = 0, False
        self.dispatching = False
        self.heartbeat_enabled, self.next_heartbeat = True, 0.
        self.tracker = self.port = None
        self.processes, self.logs, self.cleanup = [], [], []
        self.commands, self.downstream, self.selected, self.controls = [], [], [], []
        self.requests, self.states, self.poses, self.stop_checks, self.maps = [], [], [], [], []
        self.native_poses, self.odom_cache, self.tf_cache = [], {}, {}
        self.statuses, self.description = [], []
        self.x = self.y = self.yaw = self.v = self.w = 0.
        self.now_ns = 0
        self.node.create_subscription(Odometry, '/odom', self.odom, 100)
        self.node.create_subscription(TFMessage, '/tf', self.tf, 100)
        self.node.create_subscription(TwistStamped, '/rover/cmd_vel', self.capture_selected, 100)
        self.node.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
                                      lambda m: self.downstream.append(self.capture(m)), 100)
        self.node.create_subscription(String, '/navigation/authority_status',
                                      self.authority_status, 100)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, '/robot_description', lambda m: self.description.append(m.data), latched)
        self.publishers = {source:self.node.create_publisher(TwistStamped, '/navigation/input/' + source, 1)
                           for source in ('manual', 'scripted')}
        self.map_pub = self.node.create_publisher(OccupancyGrid, NAMESPACE + '/fixture_map', latched)
        grid = OccupancyGrid()
        costmap = self.parameters[NAMESPACE + '/local_costmap/local_costmap']['ros__parameters']
        grid.header.frame_id = reference.odom_frame
        grid.info.resolution = costmap['resolution']
        grid.info.width = round(costmap['width']/grid.info.resolution)
        grid.info.height = round(costmap['height']/grid.info.resolution)
        grid.info.origin.position.x = -costmap['width']/2
        grid.info.origin.position.y = -costmap['height']/2
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * (grid.info.width*grid.info.height)
        self.grid = grid
        for source, topic in [('track', 'track_cmd_vel'), ('spin', 'spin_cmd_vel'), ('stop', 'stop_requests')]:
            self.node.create_subscription(TwistStamped, (NAMESPACE + '/' + topic if source == 'stop'
                else '/navigation/input/' + source),
                lambda m, source=source: self.velocity(source, m), 100)
        self.native = GzNode()
        assert self.native.subscribe(Pose_V, '/world/rover_flat/pose/info', self.record_native)
        self.lifecycle_clients = {server:self.node.create_client(ChangeState, NAMESPACE + '/' + server + '/change_state')
                                  for server in ('controller_server','behavior_server')}
        (self.folder / 'environment.json').write_text(json.dumps({k:self.env[k] for k in
            ('ROS_DOMAIN_ID','GZ_PARTITION','G2_SEED','G2_SCENE')}, indent=2))

    def authority_status(self, message):
        self.statuses.append(dict(wall=time.monotonic(), ros_ns=self.node.get_clock().now().nanoseconds,
                                  **json.loads(message.data)))
        super().authority_status(message)

    def spawn(self, command, name):
        log = (self.folder / (name+'.log')).open('w')
        self.logs.append(log)
        process = subprocess.Popen(command, env=self.env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.processes.append(process)
        (self.folder / (name+'-command.json')).write_text(json.dumps(command, indent=2))
        return process

    def record_native(self, msg):
        # Recorder only. Runtime methods never read this list.
        for pose in msg.pose:
            if pose.name == 'tracked_rover':
                p, q = pose.position, pose.orientation
                self.native_poses.append([msg.header.stamp.sec*10**9+msg.header.stamp.nsec,
                    p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def odom(self, msg):
        self.odom_cache[stamp_ns(msg.header.stamp)] = msg, time.monotonic_ns()
        self.match(stamp_ns(msg.header.stamp))
        while len(self.odom_cache) > 100:
            self.odom_cache.pop(next(iter(self.odom_cache)))

    def tf(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ('odom', 'base_link'):
                self.tf_cache[stamp_ns(tf.header.stamp)] = tf
                self.match(stamp_ns(tf.header.stamp))
        while len(self.tf_cache) > 100:
            self.tf_cache.pop(next(iter(self.tf_cache)))

    def match(self, key):
        if key not in self.odom_cache or key not in self.tf_cache:
            return
        odom, receipt = self.odom_cache.pop(key)
        tf = self.tf_cache.pop(key)
        v, w, p, q = odom.twist.twist.linear, odom.twist.twist.angular, odom.pose.pose.position, odom.pose.pose.orientation
        sample = Evidence(key, receipt, 'canonical-sim-process', odom.header.frame_id, odom.child_frame_id,
            rigid(p,q), (v.x,v.y,v.z), (w.x,w.y,w.z), key, tf.header.frame_id, tf.child_frame_id,
            rigid(tf.transform.translation, tf.transform.rotation))
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.v, self.w = v.x, w.z
        self.poses.append(dict(ros_ns=key, receipt_ns=receipt, x=self.x, y=self.y, yaw=self.yaw, v=self.v, w=self.w,
                               linear=[v.x,v.y,v.z], angular=[w.x,w.y,w.z]))
        if getattr(self, 'lane_prototype', False):
            self.poses[-1]['ready_ns'] = time.monotonic_ns()
        if self.tracker:
            self.tracker.observe(sample, ros_ns=self.node.get_clock().now().nanoseconds, monotonic_ns=time.monotonic_ns())
            if (self.tracker.phase in ('STOPPING','CANCELLING','FAULT')
                    or (self.tracker.phase == 'COMPLETE' and getattr(self, 'lane_prototype', False)
                        and self.tracker.accepted_dwell
                        and self.tracker.accepted_dwell['end'] == (key, receipt))):
                self.stop_checks.append(dict(ros_ns=key,receipt_ns=receipt,
                    linear_norm_mps=math.hypot(v.x,v.y,v.z),angular_norm_radps=math.hypot(w.x,w.y,w.z),
                    stationary_since=self.tracker._stationary_since,phase=self.tracker.phase))
        else:
            try:
                self.session.observe(sample, ros_ns=self.node.get_clock().now().nanoseconds, monotonic_ns=time.monotonic_ns())
            except ValueError:
                pass  # no reference/start exists; collect a new valid window

    def pump(self, duration, check=True):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.005)
            self.now_ns = self.node.get_clock().now().nanoseconds
            if self.authorized and self.heartbeat_enabled and time.monotonic() >= self.next_heartbeat:
                self.authority.request('heartbeat', self.generation)
                self.next_heartbeat = time.monotonic()+1/self.cnc['publish_rate_hz']
            if self.tracker:
                self.tracker.tick(ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
                self.dispatch()
                status = dict(phase=self.tracker.phase, token=self.tracker.active_token, reason=self.tracker.reason,
                              segment=self.tracker.segment_index, stop_verified=self.tracker.stop_verified)
                if not self.states or any(self.states[-1][k] != v for k,v in status.items()):
                    self.states.append(dict(wall=time.monotonic(), ros_ns=self.now_ns, **status))
            if check:
                assert all(p.poll() is None for p in self.processes), 'required process exited; inspect logs'

    def start(self, start_actions=True):
        self.spawn(['ros2','launch',str(ROOT/'tests/navigation/authority_sim.launch.py')], 'simulation')
        self.until(lambda: self.authority.client.service_is_ready() and len(self.poses)>30, 100)
        self.pump(1.)
        assert self.node.count_publishers('/rover/cmd_vel') == 1
        assert self.node.count_publishers('/diff_drive_controller/cmd_vel') == 1
        assert [p.node_name for p in self.node.get_publishers_info_by_topic('/odom')] == ['rover_body_odometry']
        (self.folder/'ownership.json').write_text(json.dumps({topic:[p.node_name for p in
            self.node.get_publishers_info_by_topic(topic)] for topic in
            ('/rover/cmd_vel','/diff_drive_controller/cmd_vel','/odom','/tf')}, indent=2))
        if self.description:
            (self.folder/'model.urdf').write_text(self.description[-1])
        if not start_actions:
            return
        self.map_pub.publish(self.grid)
        for package, executable, topic in [('nav2_controller','controller_server','track_cmd_vel'),
                                            ('nav2_behaviors','behavior_server','spin_cmd_vel')]:
            self.spawn([str(Path(get_package_prefix(package))/'lib'/package/executable), '--ros-args',
                        '--params-file',str(self.folder/'parameters.yaml'), '-r','__ns:='+NAMESPACE,
                        '-r','cmd_vel:=/navigation/input/'+('track' if topic=='track_cmd_vel' else 'spin')], executable)
        self.servers_started = True
        self.pump(.4)
        for server in ('controller_server','behavior_server'):
            self.transition(server,1)
            self.transition(server,3)

    def check_unconfigured(self, server, client, check):
        """Require a live read-only round trip before the single configure call."""
        started = time.monotonic()
        record = dict(server=server, started=started)
        path = self.folder / (server + '-precondition.log')
        command = ['ros2', 'lifecycle', 'get', NAMESPACE + '/' + server]
        if getattr(self, 'lane_prototype', False):
            # A graph snapshot can miss a newly launched server. Discover
            # the named service directly within the original shared budget.
            command = [sys.executable, str(Path(__file__).resolve()), '--read-lifecycle-state', server]
            record['command'] = command
        try:
            # The independent reader uses the same ROS domain and discovery
            # policy as the server. Share the original discovery deadline.
            self.until(client.service_is_ready, 10, check=check)
            record['sent'] = time.monotonic()
            with path.open('x') as log:
                process = subprocess.Popen(command, env=self.env, stdout=log, stderr=subprocess.STDOUT)
                try:
                    self.until(lambda: process.poll() is not None,
                               10 - (time.monotonic() - started), check=check)
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait(timeout=3)
            record.update(received=time.monotonic(), returncode=process.returncode,
                          output=path.read_text().strip())
            assert record['received'] - started < 10 and process.returncode == 0, record
            assert record['output'].splitlines()[-1:] == ['unconfigured [1]'], record
            assert client.service_is_ready(), 'configure service lost during readiness check'
        finally:
            with (self.folder/'lifecycle-readiness.jsonl').open('a') as log:
                print(json.dumps(record), file=log)

    def transition(self, server, transition, check=True):
        client = self.lifecycle_clients[server]
        if transition == 1 and getattr(self, 'track_clock_wait', False):
            self.check_unconfigured(server, client, check)
        else:
            self.until(client.service_is_ready, 10, check=check)
        # Service request discovery can precede the reply endpoint handshake.
        # Retain a bounded discovery interval before a one-shot state mutation.
        self.pump(.2, check=check)
        request = ChangeState.Request()
        request.transition.id = transition
        future = client.call_async(request)
        self.until(future.done, 15, check=check)
        result = future.result().success
        assert result, f'{server} lifecycle transition {transition} failed'

    def prepare(self, parameters=None):
        config = load_route_config(ROOT/'config/navigation/lawnmower_fixture.yaml')
        self.session.start('d-controlled-sim', ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
        route = bind_route(self.session,generate_route('d-sim-route',parameters or config.parameters,config.limits),
                           ros_ns=self.now_ns,monotonic_ns=time.monotonic_ns())
        self.tracker = SegmentTracker(self.session,route,self.config,
                                      prototype_final_stop=getattr(self, 'lane_prototype', False)
                                      and len(route.segments) == 1)
        self.port = AuthorizedActions(self, NAMESPACE)
        self.until(lambda:self.port.follow.server_is_ready() and self.port.spin.server_is_ready(),10)
        self.until(lambda:self.tracker._feedback is not None and self.tracker._settled(self.tracker._feedback),
                   self.config.settle_timeout_s)
        return route

    def save(self):
        AuthorityRig.save(self)
        for name in ('native_poses','statuses'):
            (self.folder/(name+'.json')).write_text(json.dumps(getattr(self,name)))

    def close(self):
        # A synchronous recording can outlast the selector's clock budget.
        # The disarmed wheel fixture checkpoints after the revoke exchange.
        defer_snapshot = getattr(self, 'defer_shutdown_snapshot', False)
        if not defer_snapshot:
            self.save()
        self.tracker = None
        try:
            if getattr(self,'servers_started',False):
                for server in ('behavior_server','controller_server'):
                    self.transition(server,4)
                    self.transition(server,2)
        except Exception as exc:
            self.cleanup.append(dict(lifecycle_error=str(exc)))
        # Stop authority before teardown; this is a deliberate zero target.
        try:
            self.call('revoke')
            self.pump(1.2)
        except Exception as exc:
            self.cleanup.append(dict(revoke_error=str(exc)))
        if defer_snapshot:
            self.save()
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGTERM)
                    process.wait(timeout=5)
            self.cleanup.append(dict(pid=process.pid,returncode=process.returncode))
        self.native.unsubscribe('/world/rover_flat/pose/info')
        if self.port:
            self.port.destroy()
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()
        for log in self.logs:
            log.close()
        self.save()


def offline_score(rig, events):
    """Read retained truth only AFTER all runtime processes have stopped."""
    from scipy.spatial.transform import Rotation
    values = np.array(rig.native_poses)
    order = np.unique(values[:,0], return_index=True)[1]
    values = values[np.sort(order)]
    yaw = np.unwrap(Rotation.from_quat(values[:,4:]).as_euler('xyz')[:,2])
    dt = np.diff(values[:,0])/1e9
    speed = np.linalg.norm(np.diff(values[:,1:3],axis=0),axis=1)/dt
    angular = np.abs(np.diff(yaw))/dt
    rows = values[1:]
    result = dict(native_samples=len(values), events={})
    linear_limit = rig.session.config.stationary_linear_mps
    angular_limit = rig.session.config.stationary_angular_radps
    dwell_ns = rig.session.config.stationary_dwell_s*1e9
    for event in events:
        start = np.searchsorted(rows[:,0],event['ros_ns'])
        if start >= len(rows):
            result['events'][event['name']] = dict(status='INVALID_PROBE',reason='no truth after event')
            continue
        prior = max(0,start-1)
        moving = speed[prior] > linear_limit or angular[prior] > angular_limit
        settle = None
        for i in range(start,len(rows)):
            end = np.searchsorted(rows[:,0],rows[i,0]+dwell_ns)
            if end < len(rows) and np.all(speed[i:end+1] <= linear_limit) and np.all(angular[i:end+1] <= angular_limit):
                settle=i
                break
        result['events'][event['name']] = dict(status='MEASURED' if moving and settle is not None else 'INVALID_PROBE',
            moving_at_event=bool(moving), pre_speed_mps=float(speed[prior]), pre_yaw_rate_radps=float(angular[prior]),
            true_stop_s=None if settle is None else (rows[settle,0]-event['ros_ns'])/1e9,
            true_stop_distance_m=None if settle is None else float(np.linalg.norm(rows[settle,1:3]-rows[start,1:3])),
            estimated_at_event=event)
    result['native_max_speed_mps'] = float(speed.max())
    result['native_max_angular_radps'] = float(angular.max())
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--route',action='store_true',help='attempt full approved route after braking probes')
    args=parser.parse_args()
    rig=SimRig(args.output)
    report=dict(status='INCOMPLETE',profile='stock sensors/actuator; synthetic free map; native truth offline')
    events=[]
    try:
        rig.start(start_actions=args.route)
        assert not rig.call('status')['armed']
        if not args.route:
            for name, v, w in [('straight_stop',.15,0.),('spin_stop',0.,.5),('mixed_stop',.15,.5)]:
                rig.arm_source('scripted')
                generation = rig.generation
                rig.stream('scripted',v,w,2.)
                faults = [status for status in rig.statuses if status['generation']==generation
                          and not status['armed'] and status['reason'] not in ('explicit source transition','explicit revoke')]
                if faults:
                    events.append(dict(name=name+'_authority_fault', **faults[0]))
                else:
                    events.append(dict(name=name,ros_ns=rig.now_ns,wall=time.monotonic(),x=rig.x,y=rig.y,yaw=rig.yaw))
                rig.call('revoke')
                rig.pump(1.5)
            report['command_probes']='COLLECTED'
        if args.route:
            route=rig.prepare()
            (rig.folder/'route-origin.json').write_text(json.dumps(dict(
                x=route.reference.origin.x,y=route.reference.origin.y,yaw=route.reference.origin.yaw,
                stamp_ns=route.reference.stamp_ns)))
            rig.begin()
            rig.until(lambda:rig.tracker.phase in ('COMPLETE','FAULT'),150)
            report['route']=dict(outcome=rig.tracker.phase,reason=rig.tracker.reason,
                                stop_verified=rig.tracker.stop_verified,actions=rig.port.results)
            report['status']='PASS' if rig.tracker.phase=='COMPLETE' and rig.tracker.stop_verified else 'FAIL'
        else:
            report['status']='COLLECTED'
    except Exception as exc:
        report.update(status='FAIL',reason=str(exc))
        raise
    finally:
        rig.close()
        (rig.folder/'events.json').write_text(json.dumps(events,indent=2))
        if rig.native_poses:
            report['offline']=offline_score(rig,events)
        (rig.folder/'summary.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))
    if report['status'] == 'FAIL':
        raise SystemExit(1)


if __name__=='__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--read-lifecycle-state':
        read_lifecycle_state(sys.argv[2])
    else:
        main()
