"""Isolated stock Nav2 action rig with ideal synthetic kinematics, never Gazebo.

Synthetic odom/TF and free map are fixtures, not sensor or estimator evidence.
Raw requests are always captured. The ideal sink's stop override is test-only;
it is not D's selector, the gateway ramp, or evidence of physical stopping.
"""

from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, TwistStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import Costmap
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
import yaml

from rover_navigation.reference import Evidence, ReferenceSession, RigidPose
from rover_navigation.route import bind_route, generate_route
from rover_navigation.route_config import load_route_config
from rover_navigation.reference_ros import to_ros_path
from rover_navigation.tracking import SegmentTracker
from rover_navigation.tracking_ros import SegmentActionClient

from nav2_fixture_config import NAMESPACE, profile


ROOT = Path(__file__).resolve().parents[2]


class Rig:
    def __init__(self, folder, blocked=False):
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=False)
        self.config, reference, self.cnc, parameters, polygon = profile(ROOT)
        (folder / 'parameters.yaml').write_text(yaml.safe_dump(parameters, sort_keys=False))
        (folder / 'footprint.json').write_text(json.dumps(polygon))
        self.session = ReferenceSession(reference)
        self.wall_start, self.last_wall = time.monotonic(), time.monotonic()
        self.now_ns = 10_000_000_000
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.targets = {'track': (0., 0., 0.), 'spin': (0., 0., 0.)}
        self.halted = True
        self.freeze_evidence = False
        self.tracker = self.port = None
        self.commands, self.requests, self.states, self.poses, self.maps = [], [], [], [], []
        self.stop_checks = []
        self.processes, self.logs, self.cleanup = [], [], []
        self.domain = 218
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain)
        self.node = rclpy.create_node('component_c_fixture', namespace=NAMESPACE, context=self.context,
                                     parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.clock_pub = self.node.create_publisher(Clock, '/clock', 10)
        self.tf_pub = self.node.create_publisher(TFMessage, NAMESPACE + '/tf', 50)
        self.odom_pub = self.node.create_publisher(Odometry, NAMESPACE + '/odom', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.node.create_publisher(OccupancyGrid, NAMESPACE + '/fixture_map', latched)
        self.node.create_subscription(Costmap, NAMESPACE + '/local_costmap/costmap_raw', self.maps.append, latched)
        for source, topic in [('track', 'track_cmd_vel'), ('spin', 'spin_cmd_vel'), ('stop', 'stop_requests')]:
            self.node.create_subscription(TwistStamped, NAMESPACE + '/' + topic,
                                          lambda msg, source=source: self.velocity(source, msg), 100)
        costmap = parameters[NAMESPACE + '/local_costmap/local_costmap']['ros__parameters']
        grid = OccupancyGrid()
        grid.header.frame_id = reference.odom_frame
        grid.info.resolution = costmap['resolution']
        grid.info.width = round(costmap['width']/grid.info.resolution)
        grid.info.height = round(costmap['height']/grid.info.resolution)
        grid.info.origin.position.x = -costmap['width']/2
        grid.info.origin.position.y = -costmap['height']/2
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * (grid.info.width * grid.info.height)
        if blocked:
            # Deliberately colliding synthetic start: collision rejection, not avoidance.
            for row in range(grid.info.height//2 - 10, grid.info.height//2 + 10):
                for col in range(grid.info.width//2 - 10, grid.info.width//2 + 10):
                    grid.data[row*grid.info.width + col] = 100
        self.grid = grid

    def start_servers(self):
        self.map_pub.publish(self.grid)
        env = {**os.environ, 'ROS_DOMAIN_ID': str(self.domain), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
               'ROS_LOG_DIR': str(self.folder / 'ros-logs')}
        for package, executable, topic in [('nav2_controller', 'controller_server', 'track_cmd_vel'),
                                            ('nav2_behaviors', 'behavior_server', 'spin_cmd_vel')]:
            command = [str(Path(get_package_prefix(package)) / 'lib' / package / executable),
                       '--ros-args', '--params-file', str(self.folder / 'parameters.yaml'),
                       '-r', '__ns:=' + NAMESPACE, '-r', 'cmd_vel:=' + NAMESPACE + '/' + topic,
                       '-r', '/tf:=' + NAMESPACE + '/tf', '-r', '/tf_static:=' + NAMESPACE + '/tf_static']
            log = (self.folder / (executable + '.log')).open('w')
            self.logs.append(log)
            self.processes.append(subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                                    start_new_session=True))
            (self.folder / (executable + '-command.json')).write_text(json.dumps(command, indent=2))
        self.pump(0.4)
        for server in ('controller_server', 'behavior_server'):
            self.transition(server, 1)
            self.transition(server, 3)
        self.until(lambda: bool(self.maps), 10)
        assert self.node.count_publishers('/rover/cmd_vel') == 0
        assert self.node.count_publishers('/diff_drive_controller/cmd_vel') == 0
        inspected = {}
        for server in ('controller_server', 'behavior_server', 'local_costmap/local_costmap'):
            expected = yaml.safe_load((self.folder / 'parameters.yaml').read_text())[NAMESPACE + '/' + server]['ros__parameters']
            names = []
            def flatten(values, prefix=''):
                for key, value in values.items():
                    if isinstance(value, dict):
                        flatten(value, prefix+key+'.')
                    else:
                        names.append((prefix+key, value))
            flatten(expected)
            client = self.node.create_client(GetParameters, NAMESPACE + '/' + server + '/get_parameters')
            self.until(client.service_is_ready, 5)
            request = GetParameters.Request(names=[name for name, _ in names])
            future = client.call_async(request)
            self.until(future.done, 5)
            assert len(future.result().values) == len(names), f'{server} parameter query rejected; inspect server log'
            actual = {name: parameter_value_to_python(value) for (name, _), value in zip(names, future.result().values)}
            for name, value in names:
                assert actual[name] == value, f'installed {server}.{name}={actual[name]!r}, requested {value!r}'
            inspected[server] = actual
            self.node.destroy_client(client)
        (self.folder / 'effective-parameters.json').write_text(json.dumps(inspected, indent=2))
        (self.folder / 'map-contract.json').write_text(json.dumps(dict(
            frame=self.maps[-1].header.frame_id, unique_costs=sorted(set(self.maps[-1].data)),
            resolution=self.maps[-1].metadata.resolution,
            size_x=self.maps[-1].metadata.size_x, size_y=self.maps[-1].metadata.size_y), indent=2))

    def transition(self, server, transition, check=True):
        client = self.node.create_client(ChangeState, NAMESPACE + '/' + server + '/change_state')
        self.until(client.service_is_ready, 10, check=check)
        request = ChangeState.Request()
        request.transition.id = transition
        future = client.call_async(request)
        self.until(future.done, 15, check=check)
        result = future.result().success
        self.node.destroy_client(client)
        assert result, f'{server} lifecycle transition {transition} failed'

    def velocity(self, source, msg):
        v, w = msg.twist.linear.x, msg.twist.angular.z
        self.commands.append(dict(wall=time.monotonic(), ros_ns=self.now_ns, source=source,
                                  stamp_ns=msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec,
                                  frame=msg.header.frame_id, v=v, w=w,
                                  unsupported=[msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.x, msg.twist.angular.y],
                                  phase=self.tracker.phase if self.tracker else 'UNSTARTED',
                                  token=self.tracker.active_token if self.tracker else None))
        if source == 'stop':
            assert v == 0 and w == 0
            self.halted = True
        else:
            self.targets[source] = v, w, time.monotonic()

    def pump(self, duration, check=True):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            started = time.monotonic()
            dt = started - self.last_wall
            self.last_wall = started
            self.now_ns = 10_000_000_000 + round((started - self.wall_start)*1e9)
            v = w = 0.0
            if not self.halted:
                active = [value for value in self.targets.values()
                          if started - value[2] <= self.cnc['source_timeout_sec'] and (value[0] or value[1])]
                assert len(active) <= 1, 'simultaneous nonzero controller and Spin requests'
                if active:
                    v, w, _ = active[0]
            self.x += v*dt*math.cos(self.yaw + w*dt/2)
            self.y += v*dt*math.sin(self.yaw + w*dt/2)
            self.yaw = (self.yaw + w*dt + math.pi) % (2*math.pi) - math.pi
            self.v, self.w = v, w
            clock = Clock()
            clock.clock.sec, clock.clock.nanosec = divmod(self.now_ns, 10**9)
            self.clock_pub.publish(clock)
            if not self.freeze_evidence:
                odom = Odometry()
                odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
                odom.header.stamp = clock.clock
                odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
                odom.pose.pose.orientation.z = math.sin(self.yaw/2)
                odom.pose.pose.orientation.w = math.cos(self.yaw/2)
                odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
                self.odom_pub.publish(odom)
                tf = TransformStamped()
                tf.header, tf.child_frame_id = odom.header, 'base_link'
                tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
                tf.transform.rotation = odom.pose.pose.orientation
                self.tf_pub.publish(TFMessage(transforms=[tf]))
                pose = RigidPose((self.x, self.y, 0.0), (0.0, 0.0, math.sin(self.yaw/2), math.cos(self.yaw/2)))
                mono = time.monotonic_ns()
                sample = Evidence(self.now_ns, mono, 'c-fixture-epoch', 'odom', 'base_link', pose,
                                  (v, 0., 0.), (0., 0., w), self.now_ns, 'odom', 'base_link', pose)
                if self.tracker:
                    self.tracker.observe(sample, ros_ns=self.now_ns, monotonic_ns=mono)
                else:
                    self.session.observe(sample, ros_ns=self.now_ns, monotonic_ns=mono)
            for _ in range(5):
                self.executor.spin_once(timeout_sec=0)
            if self.tracker:
                self.tracker.tick(ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
                self.dispatch()
                state = dict(phase=self.tracker.phase, segment=self.tracker.segment_index,
                             token=self.tracker.active_token, stop_verified=self.tracker.stop_verified,
                             reason=self.tracker.reason)
                if not self.states or any(self.states[-1][k] != value for k, value in state.items()):
                    self.states.append(dict(ros_ns=self.now_ns, wall=time.monotonic(),
                                            x=self.x, y=self.y, yaw=self.yaw, v=v, w=w, **state))
            self.poses.append(dict(ros_ns=self.now_ns, x=self.x, y=self.y, yaw=self.yaw, v=v, w=w))
            if check:
                assert all(p.poll() is None for p in self.processes), 'stock Nav2 server exited; inspect logs'
            time.sleep(max(0, 0.01 - (time.monotonic() - started)))

    def until(self, predicate, timeout, check=True):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            self.pump(0.02, check=check)
        assert predicate(), f'timed out ({timeout}s); states={self.states[-3:]}'

    def prepare(self, parameters=None):
        config = load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml')
        self.pump(0.25)
        self.session.start('c-action-fixture', ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
        nominal = generate_route('c-route', parameters or config.parameters, config.limits)
        bound = bind_route(self.session, nominal, ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
        self.tracker = SegmentTracker(self.session, bound, self.config)
        self.port = SegmentActionClient(self.node, self.tracker, NAMESPACE)
        self.until(lambda: self.port.follow.server_is_ready() and self.port.spin.server_is_ready(), 10)
        self.pump(0.25)
        return bound

    def begin(self):
        self.tracker.begin(ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
        self.dispatch()

    def dispatch(self):
        for request in self.tracker.take_requests():
            self.requests.append(dict(wall=time.monotonic(), ros_ns=self.now_ns, **asdict(request)))
            if request.kind in ('follow_path', 'spin'):
                segment = self.tracker.route.segments[request.segment_index]
                target = segment.path.odom_points[-1] if request.kind == 'spin' else segment.path.odom_points[0]
                self.stop_checks.append(dict(kind=request.kind, index=request.segment_index,
                    xy_error_m=math.hypot(self.x-target.x, self.y-target.y),
                    heading_error_rad=abs((self.yaw-target.yaw+math.pi)%(2*math.pi)-math.pi),
                    linear_mps=abs(self.v), angular_radps=abs(self.w), wall=time.monotonic()))
                self.halted = False
            self.port.dispatch(request, ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())

    def save(self):
        for name in ('commands', 'requests', 'states', 'poses', 'stop_checks'):
            (self.folder / (name + '.json')).write_text(json.dumps(getattr(self, name), indent=2))
        if self.port:
            (self.folder / 'actions.json').write_text(json.dumps(dict(results=self.port.results,
                    feedback_count=len(self.port.feedback), cancellations=self.port.cancellations), indent=2))
        (self.folder / 'cleanup.json').write_text(json.dumps(self.cleanup, indent=2))

    def close(self):
        self.save()
        self.tracker = None
        try:
            if self.processes and all(p.poll() is None for p in self.processes):
                for server in ('behavior_server', 'controller_server'):
                    self.transition(server, 4)
                    self.transition(server, 2)
        except Exception as exc:
            self.cleanup.append(dict(lifecycle_error=str(exc)))
        for process in self.processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
            self.cleanup.append(dict(pid=process.pid, returncode=process.returncode))
        if self.port:
            self.port.destroy()
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()
        for log in self.logs:
            log.close()
        self.save()


def smoke(output):
    rig = Rig(output)
    try:
        rig.start_servers()
        rig.prepare(replace(load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml').parameters,
                            lane_length_m=0.20, lane_count=1))
        rig.begin()
        rig.until(lambda: rig.tracker.phase in ('COMPLETE', 'FAULT'), 20)
        assert rig.tracker.phase == 'COMPLETE', rig.tracker.reason
        return dict(status='PASS', phase=rig.tracker.phase, commands=len(rig.commands),
                    frames=sorted(set(m['frame'] for m in rig.commands)), x=rig.x, y=rig.y, yaw=rig.yaw)
    finally:
        rig.close()


def percentile(values, p):
    if not values:
        return None
    values = sorted(values)
    i = (len(values)-1)*p/100
    lo, hi = math.floor(i), math.ceil(i)
    return values[lo] + (values[hi]-values[lo])*(i-lo)


def metrics(rig):
    commands = rig.commands
    assert commands, 'no captured commands'
    assert all(m['stamp_ns'] > 0 and m['frame'] == 'base_link' for m in commands)
    assert all(all(math.isfinite(v) for v in (m['v'], m['w'], *m['unsupported'])) for m in commands)
    assert all(not any(m['unsupported']) for m in commands)
    assert all(m['v'] >= 0 for m in commands), 'reverse request'
    assert all(m['v'] <= rig.cnc['linear_velocity']['max'] + 1e-8
               and abs(m['w']) <= rig.cnc['angular_velocity']['max'] + 1e-8 for m in commands)
    assert all(m['v'] <= rig.config.translation_mps + 1e-8 for m in commands)
    assert all(m['v'] == 0 for m in commands if m['source'] == 'spin')
    periods = {}
    for source in ('track', 'spin'):
        groups = {}
        for message in commands:
            if message['source'] == source and (message['v'] or message['w']):
                groups.setdefault(message['token'], []).append(message)
        intervals = [b['wall']-a['wall'] for group in groups.values() for a,b in zip(group, group[1:])]
        periods[source] = dict(count=len(intervals), **{f'p{p}_s': percentile(intervals, p) for p in (50,95,99)},
                               max_s=max(intervals, default=None))
        if intervals:
            assert max(intervals) <= rig.cnc['source_timeout_sec'], 'active command gap exceeds shared source budget'
    ages = [(m['ros_ns']-m['stamp_ns'])/1e9 for m in commands]
    assert min(ages) >= -0.01 and max(ages) <= rig.session.config.max_pose_age_s
    return dict(command_count=len(commands), max_linear_mps=max(m['v'] for m in commands),
                max_abs_angular_radps=max(abs(m['w']) for m in commands), periods=periods,
                command_age_s=dict(min=min(ages), max=max(ages)),
                frames=sorted(set(m['frame'] for m in commands)),
                action_results=rig.port.results if rig.port else [])


def nominal(rig):
    bound = rig.prepare()
    assert not any(m['v'] or m['w'] for m in rig.commands), 'motion before explicit begin'
    (rig.folder / 'bound-route.json').write_text(json.dumps(asdict(bound), indent=2))
    rig.begin()
    rig.until(lambda: rig.tracker.phase in ('COMPLETE', 'FAULT'), 145)
    assert rig.tracker.phase == 'COMPLETE', rig.tracker.reason
    assert rig.tracker.stop_verified
    kinds = [r['kind'] for r in rig.requests if r['kind'] in ('follow_path', 'spin')]
    assert kinds == ['follow_path', 'spin', 'follow_path', 'spin', 'follow_path',
                     'spin', 'follow_path', 'spin', 'follow_path']
    assert len(rig.port.results) == 9 and all(r['status'] == 4 and r['error_code'] == 0 for r in rig.port.results)
    for check in rig.stop_checks:
        assert check['xy_error_m'] <= rig.config.position_tolerance_m
        assert check['heading_error_rad'] <= rig.config.heading_tolerance_rad
        assert check['linear_mps'] <= rig.session.config.stationary_linear_mps
        assert check['angular_radps'] <= rig.session.config.stationary_angular_radps
    endpoint = bound.segments[-1].path.odom_points[-1]
    xy_error = math.hypot(rig.x-endpoint.x, rig.y-endpoint.y)
    yaw_error = abs((rig.yaw-endpoint.yaw+math.pi)%(2*math.pi)-math.pi)
    assert xy_error <= rig.config.position_tolerance_m and yaw_error <= rig.config.heading_tolerance_rad
    return dict(phase=rig.tracker.phase, actions=kinds, endpoint_error_m=xy_error,
                endpoint_heading_error_rad=yaw_error, checked_stops=len(rig.stop_checks), **metrics(rig))


def interrupted(rig, during, stale=False):
    p = load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml').parameters
    rig.prepare(replace(p, lane_length_m=0.20 if during == 'SPIN' else 0.6, lane_count=2))
    rig.begin()
    rig.until(lambda: rig.tracker.phase == during and any(
        m['source'] == ('spin' if during == 'SPIN' else 'track') and (m['v'] or m['w']) for m in rig.commands), 25)
    rig.pump(0.12)
    injected = time.monotonic()
    if stale:
        rig.freeze_evidence = True
    else:
        rig.tracker.cancel(monotonic_ns=time.monotonic_ns())
        rig.dispatch()
    rig.until(lambda: rig.tracker.phase in ('FAULT', 'CANCELLED'), 5)
    rig.until(lambda: not rig.port.handles and not rig.port.pending, 5)
    rig.pump(0.25)
    expected = 'FAULT' if stale else 'CANCELLED'
    assert rig.tracker.phase == expected, rig.tracker.reason
    if not stale:
        assert rig.tracker.stop_verified
    after = [r for r in rig.requests if r['wall'] >= injected]
    assert not any(r['kind'] in ('follow_path', 'spin') for r in after)
    zero = next(r for r in after if r['kind'] == 'stop')
    target_time = zero['wall'] - injected
    assert target_time <= (rig.session.config.max_pose_age_s + 0.1 if stale else 0.1)
    return dict(phase=rig.tracker.phase, reason=rig.tracker.reason,
                stop_verified=rig.tracker.stop_verified, stop_request_delay_s=target_time,
                during=during, evidence_stale=stale, **metrics(rig))


def collision(rig):
    p = load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml').parameters
    rig.prepare(replace(p, lane_length_m=0.2, lane_count=1))
    rig.begin()
    rig.until(lambda: rig.tracker.phase == 'FAULT', 5)
    rig.pump(0.3)
    assert any(r['error_code'] != 0 for r in rig.port.results)
    assert not any(m['v'] or m['w'] for m in rig.commands), 'known occupied start should reject motion'
    return dict(phase=rig.tracker.phase, collision_rejected=True, **metrics(rig))


def curvature(rig):
    p = load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml').parameters
    bound = rig.prepare(replace(p, lane_length_m=0.8, lane_count=1))
    # Direct controller-only challenge, separate from the sequencing guard:
    # intentional 0.14 m cross-track error on a known-free synthetic map.
    rig.y = 0.14
    rig.pump(0.1)
    goal = FollowPath.Goal()
    goal.path = to_ros_path(rig.session, bound.segments[0].path, ros_ns=rig.now_ns, monotonic_ns=time.monotonic_ns())
    goal.controller_id, goal.goal_checker_id, goal.progress_checker_id = 'FollowPath', 'stopped', 'progress'
    future = rig.port.follow.send_goal_async(goal)
    rig.until(future.done, 5)
    handle = future.result()
    assert handle.accepted
    result = handle.get_result_async()
    rig.halted = False
    rig.pump(2.0)
    cancel = handle.cancel_goal_async()
    rig.until(cancel.done, 5)
    rig.until(result.done, 5)
    rig.halted = True
    rig.pump(0.1)
    assert any(m['v'] > 0 and abs(m['w']) > 0.05 for m in rig.commands)
    return dict(controller_only=True, injected_cross_track_m=0.14,
                result_status=result.result().status, **metrics(rig))


def run_validation(output):
    output.mkdir(parents=True, exist_ok=False)
    results = []
    cases = [('nominal', nominal, False),
             ('cancel-track', lambda rig: interrupted(rig, 'TRACK'), False),
             ('cancel-spin', lambda rig: interrupted(rig, 'SPIN'), False),
             ('stale-track', lambda rig: interrupted(rig, 'TRACK', True), False),
             ('stale-spin', lambda rig: interrupted(rig, 'SPIN', True), False),
             ('mixed-curvature', curvature, False), ('known-collision', collision, True)]
    try:
        for name, function, blocked in cases:
            rig = Rig(output / name, blocked)
            try:
                rig.start_servers()
                result = dict(name=name, status='PASS', **function(rig))
            except Exception as exc:
                results.append(dict(name=name, status='FAIL', reason=str(exc)))
                raise
            finally:
                rig.close()
            assert all(item.get('returncode') == 0 for item in rig.cleanup), rig.cleanup
            results.append(result)
            (output / 'summary.json').write_text(json.dumps(dict(status='PARTIAL', scenarios=results), indent=2))
            print(json.dumps(dict(scenario=name, status='PASS')), flush=True)
    except Exception:
        (output / 'summary.json').write_text(json.dumps(dict(status='FAIL', scenarios=results), indent=2))
        raise
    summary = dict(status='PASS', evidence_class='isolated stock Nav2 + synthetic map/odom, ideal sink',
                   domain=218, seed='deterministic', scenarios=results)
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    return summary
