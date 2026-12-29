"""One serial wheel-demo attempt. Native poses are offline evidence only."""
import argparse
import hashlib
from collections import deque
from dataclasses import replace
import yaml
from controller_manager_msgs.srv import ListHardwareInterfaces
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy
import goal_entry_trial
from rover_navigation.route_config import load_route_config
from rover_navigation.reference import validate_evidence
from rover_navigation.tracking import SegmentTracker
import json
import math
import os
from pathlib import Path
import shutil
import time
import traceback
from xml.etree import ElementTree as ET

from nav_msgs.msg import Odometry
from run_authority_sim import SimRig, ROOT, NAMESPACE, get_package_prefix
from run_authority_pivot import PivotRig, PivotTracker
from rover_navigation.reference_ros import stamp_ns

HERE = Path(__file__).resolve().parent
RAW = '/diff_drive_controller/odom'


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


class AfterRevoke:
    """Count only stationary samples acquired and received after this stop's revoke."""

    def _settled(self, evidence):
        # SegmentTracker._stop clears stop_ack on every transition. All samples
        # still go through the ordinary validation, freshness and speed checks.
        if self.phase == 'STOPPING' and self._stationary_since is not None:
            if self.stop_ack is None or any(t <= a for t, a in zip(self._stationary_since, self.stop_ack)):
                self._stationary_since = None
                return False
        return super()._settled(evidence)


class RouteTracker(AfterRevoke, SegmentTracker):
    pass


class TurnTracker(AfterRevoke, PivotTracker):
    pass


class Demo(SimRig):
    lane_prototype = track_clock_wait = defer_shutdown_snapshot = True
    initial_ready = PivotRig.initial_ready

    def __init__(self, folder):
        super().__init__(folder)
        self.env.update(PATH=str(HERE/'wheel_demo/bin')+os.pathsep+os.environ['PATH'],
                        MOTOR_RESPONSE_PHYSICS_LOG=str(folder/'physics.csv'),
                        D_SELECTOR_TIMING_ROOT=str(folder), D_SELECTOR_WITH_CLOCK='1')
        self.env.pop('G2_SCENE')
        self.monitor = False
        world = ET.parse(ROOT/'worlds/rover_flat.sdf')
        node = world.find('world')
        assert node.findtext('physics/max_step_size') == '0.001'
        node.find('physics/real_time_factor').text = '0.65'
        observer = folder.parent/'observer-build/libmotor_response_observer.so'
        assert observer.is_file()
        ET.SubElement(node, 'plugin', filename=str(observer), name='motor_response::Observer')
        world.write(folder/'rover_flat.sdf')
        write(folder/'environment.json', {k: self.env[k] for k in
              ('ROS_DOMAIN_ID', 'GZ_PARTITION', 'G2_SEED', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
        self.raw, self.transforms, self.received, self.dwells = [], [], [], []
        self.pending = deque()
        self.original = deque()
        self.wire = []
        self.node.create_subscription(Odometry, '/odom', self.wire_check, 100, raw=True)
        self.relay = self.node.create_publisher(Odometry, '/odom', 100)
        self.relay_timer = self.node.create_timer(.002, self.forward)
        self.node.create_subscription(TFMessage, '/tf_static', self.static_tf,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))


    def wheel(self, data):
        msg = deserialize_message(data, Odometry)
        t = stamp_ns(msg.header.stamp)
        assert (msg.header.frame_id, msg.child_frame_id) == ('odom', 'base_link')
        assert not self.raw or t > self.raw[-1][0]
        assert all(math.isfinite(x) for x in (*msg.pose.covariance, *msg.twist.covariance))
        self.raw.append([t, time.monotonic_ns(), hashlib.sha256(data).hexdigest()])
        self.pending.append((data, self.raw[-1]))

    def forward(self):
        # A controller update can reach DDS before the same Gazebo clock tick.
        # Keep the original message intact and release once, in receipt order.
        now = self.node.get_clock().now().nanoseconds
        while self.pending:
            msg, row = self.pending[0]
            age = time.monotonic_ns() - row[1]
            if age > 300_000_000 or now-row[0] > 300_000_000:
                # Never replay expired data or throw repeatedly while revoking.
                self.relay_timer.cancel()
                raise RuntimeError(f'expired wheel sample {row[0]}: wall age {age}, ROS age {now-row[0]} ns')
            if now < row[0]+10_000_000:
                break
            self.original.append((deserialize_message(msg, Odometry), msg))
            self.relay.publish(msg)
            row.append(now)
            self.pending.popleft()

    def wire_check(self, data):
        row = self.raw[len(self.wire)]
        assert hashlib.sha256(data).hexdigest() == row[2], 'relay changed the serialized odometry'
        self.wire.append(row[0])

    def odom(self, msg):
        original, data = self.original.popleft()
        assert msg == original, (msg.header, original.header)

        t = stamp_ns(msg.header.stamp)
        raw = self.raw[len(self.received)]
        assert (t, hashlib.sha256(data).hexdigest()) == (raw[0], raw[2])
        self.received.append([t, time.monotonic_ns()])
        super().odom(msg)

    def static_tf(self, msg):
        assert not any(t.child_frame_id == 'base_link' for t in msg.transforms)

    def tf(self, msg, info):
        for t in msg.transforms:
            if t.child_frame_id == 'base_link':
                assert t.header.frame_id == 'odom'
                key = stamp_ns(t.header.stamp)
                assert not self.transforms or key > self.transforms[-1][0]
                self.transforms.append([key, time.monotonic_ns(), list(info.get('publisher_gid', []))])
        super().tf(msg)

    def match(self, key):
        if key not in self.odom_cache or key not in self.tf_cache:
            return
        tracker = self.tracker
        stopping = tracker and tracker.phase == 'STOPPING'
        ack = tracker.stop_ack if stopping else None
        super().match(key)
        pose = self.poses[-1]
        pose['matched_ros_ns'] = self.node.get_clock().now().nanoseconds
        if stopping and tracker.phase != 'STOPPING' and tracker.phase != 'FAULT':
            self.dwells.append(dict(ack=ack, start=tracker._stationary_since,
                                    end=(key, pose['receipt_ns']), next_phase=tracker.phase))

    def call(self, operation, **fields):
        result = super().call(operation, **fields)
        if operation == 'revoke' and self.tracker and self.tracker.phase == 'STOPPING':
            assert not result['armed'] and result['pending_action'] is None
            # AuthorizedActions already acknowledges single-lane stops.
            if not self.tracker.prototype_final_stop:
                self.tracker.stop_ack = self.now_ns, time.monotonic_ns()
                self.tracker._stationary_since = None
        return result

    def graph(self):
        def endpoint(e):
            q = e.qos_profile
            return dict(name=e.node_name, namespace=e.node_namespace, gid=list(e.endpoint_gid),
                        reliability=q.reliability.name, durability=q.durability.name, depth=q.depth)
        return {topic: [endpoint(e) for e in self.node.get_publishers_info_by_topic(topic)]
                for topic in ('/clock', '/odom', RAW, '/tf', '/tf_static', '/imu/data', '/lidar/points',
                              '/rover/cmd_vel', '/diff_drive_controller/cmd_vel', '/navigation/input/track',
                              '/navigation/input/spin', '/joint_states')}

    def launch(self):
        self.spawn(['ros2', 'launch', str(HERE/'wheel_demo.launch.py'),
                    'world:='+str(self.folder/'rover_flat.sdf')], 'simulation')
        self.until(lambda: self.authority.client.service_is_ready() and self.description, 75)
        # Establish a common clock before subscribing. No replay of historical data.
        self.until(lambda: self.selected and self.selected[-1]['stamp_ns'] > 0, 15)
        self.pump(2.)  # DDS discovery and initial clock synchronization while disarmed

    def start_feedback(self):
        # Lifecycle service discovery can block the single-threaded executor.
        # Finish it disarmed, then subscribe to fresh wheel messages only.
        assert not self.requests and not any(s['armed'] for s in self.statuses)
        self.node.create_subscription(Odometry, RAW, self.wheel, 100, raw=True)
        self.until(lambda: len(self.poses)>30 and self.selected and self.selected[-1]['stamp_ns']>0
                   and self.downstream and self.downstream[-1]['stamp_ns']>0, 15)
        self.pump(1.)
        write(self.folder/'graph.json', self.graph())
        (self.folder/'model.urdf').write_text(self.description[-1])

    def save(self):
        super().save()
        write(self.folder/'wire.json', self.wire)
        write(self.folder/'dwells.json', self.dwells)
        write(self.folder/'received.json', self.received)
        write(self.folder/'wheel.json', self.raw)
        write(self.folder/'tf.json', self.transforms)


    def services(self, kind, name, request):
        client = self.node.create_client(kind, name)
        try:
            self.until(client.service_is_ready, 5)
            future = client.call_async(request)
            self.until(future.done, 5)
            result = future.result()
            assert result is not None, name
            return result
        finally:
            self.node.destroy_client(client)

    def parameters_for(self, name, stem):
        listed = self.services(ListParameters, name+'/list_parameters', ListParameters.Request())
        keys = sorted(listed.result.names)
        response = self.services(GetParameters, name+'/get_parameters', GetParameters.Request(names=keys))
        assert len(response.values) == len(keys) and keys
        (self.folder/(stem+'.yaml')).write_text(yaml.safe_dump(dict(zip(keys, map(parameter_value_to_python, response.values)))))
        return dict(zip(keys, map(parameter_value_to_python, response.values)))

    def inspect(self):
        from clock_bridge_trial import selector_identity
        from nav2_fixture_config import module
        selector = selector_identity(True)
        live = read(self.folder/'selector-identity.json')
        assert live['enabled'] and live['two_tick_wait'] and live['files'] == selector['files']
        assert os.sched_getaffinity(live['pid']) == {2}
        robot = ET.fromstring(self.description[-1])
        assert not robot.findall('.//sensor')
        model = module(ROOT/'launch/robot_model.py', 'wheel_demo_model')
        groups = model._drive.contact_groups(self.description[-1])
        joints = groups['left'] + groups['right']
        assert len(set(joints)) == len(joints) == 12
        hardware = self.services(ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces',
                                 ListHardwareInterfaces.Request())
        write(self.folder/'hardware.json', message_to_ordereddict(hardware))
        assert {j.name for j in hardware.command_interfaces if j.is_available and j.is_claimed} == {
            j+'/velocity' for j in joints}
        assert {j+'/position' for j in joints} <= {j.name for j in hardware.state_interfaces if j.is_available}
        params = self.parameters_for('/diff_drive_controller', 'drive')
        source = yaml.safe_load((ROOT/'config/drivetrain/tracked_rover_controllers.yaml').read_text())
        expected = model.controller_parameters(self.description[-1], source, symmetric_drive=False,
                                               localization_odometry=False, distributed_drive=True)
        path = Path(robot.find(".//plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters").text)
        shutil.copyfile(path, self.folder/'controllers.yaml')
        assert yaml.safe_load(path.read_text()) == expected
        for key, value in expected['/**/diff_drive_controller']['ros__parameters'].items():
            assert params[key] == value, (key, params[key], value)
        assert params['position_feedback'] and params['enable_odom_tf'] and not params['open_loop']
        goal_entry_trial.verify_live(self.processes[1], selector['prototype']['goal_entry'], self.parameters_for)
        assert (self.folder/'parameters.yaml').read_bytes() == (self.folder.parent/'goal-entry.yaml').read_bytes()
        nodes = self.node.get_node_names()
        write(self.folder/'nodes.json', nodes)
        assert not any('point_lio' in n or n in ('rover_body_odometry','rover_imu_bridge','rover_lidar_bridge')
                       for n in nodes)
        self.owners = self.graph()
        write(self.folder/'owners.json', self.owners)
        check_graph(self.owners)
        self.monitor = True
        self.next_check = 0

    def servers(self):
        self.map_pub.publish(self.grid)
        for package, server, source in [('nav2_controller','controller_server','track'),
                                        ('nav2_behaviors','behavior_server','spin')]:
            self.spawn(['/usr/bin/taskset','-c','2',str(Path(get_package_prefix(package))/'lib'/package/server),
                        '--ros-args','--params-file',str(self.folder/'parameters.yaml'),
                        '-r','__ns:='+NAMESPACE,'-r','cmd_vel:=/navigation/input/'+source], server)
        self.servers_started = True
        self.pump(.4)
        for server in ('controller_server','behavior_server'):
            self.transition(server, 1)
            self.transition(server, 3)
        self.pump(.5)

    def pump(self, duration, check=True):
        super().pump(duration, check=check)
        if self.monitor and check and time.monotonic() >= self.next_check:
            assert self.graph() == self.owners, 'publisher identity changed'
            self.next_check = time.monotonic()+.25


def check_graph(graph):
    for topic, name in {RAW: 'diff_drive_controller', '/tf': 'diff_drive_controller',
                        '/odom': 'component_d_sim_harness', '/clock': 'rover_clock_bridge',
                        '/joint_states': 'joint_state_broadcaster', '/rover/cmd_vel': 'command_selector',
                        '/diff_drive_controller/cmd_vel': 'command_gateway',
                        '/navigation/input/track': 'controller_server',
                        '/navigation/input/spin': 'behavior_server'}.items():
        assert [p['name'] for p in graph[topic]] == [name], (topic, graph[topic])
        assert graph[topic][0]['reliability'] == 'RELIABLE'
    assert graph[RAW][0]['gid'][:12] == graph['/tf'][0]['gid'][:12]
    assert not graph['/imu/data'] and not graph['/lidar/points']


def read(path):
    return json.loads(path.read_text())


def mark(rig):
    return [rig.node.get_clock().now().nanoseconds, time.monotonic_ns()]


def validate_window(rig, start, end):
    rows = [row for row in rig.poses if start[1] <= row['receipt_ns'] <= end[1]]
    assert len(rows) >= 3 and end[1]-start[1] >= 2_000_000_000
    assert all(math.hypot(*r['linear']) <= .01 and math.hypot(*r['angular']) <= .03 for r in rows)
    assert rig.initial_ready() and not rig.call('status')['armed']
    assert not any(r['armed'] for r in rig.statuses) and not rig.requests
    for stream in (rig.selected, rig.downstream):
        stamps = [round(r['wall']*1e9) for r in stream if start[1] <= round(r['wall']*1e9) <= end[1]]
        assert stamps and max(b-a for a,b in zip([start[1], *stamps], [*stamps, end[1]])) < 250_000_000
        assert all(not (r['v'] or r['w']) for r in stream)
    feedback_checks(rig.raw, rig.received, rig.wire, rig.transforms, rig.poses, start, end)


def feedback_checks(raw, received, wire, transforms, poses, start, end):
    keys = [r[0] for r in raw if start[0] <= r[0] <= end[0]]
    assert keys and keys == sorted(set(keys))
    for stamps in ([r[0] for r in received], wire, [r[0] for r in transforms], [r['ros_ns'] for r in poses]):
        assert keys == [t for t in stamps if start[0] <= t <= end[0]], 'unmatched feedback'
    samples = [r for r in poses if start[1] <= r['receipt_ns'] <= end[1]]
    now = start[1]
    ages = []
    for r in samples:
        assert 0 <= r['matched_ros_ns'] - r['ros_ns'] <= 300_000_000
        assert now <= r['receipt_ns'] <= r['ready_ns']
        ages.append(r['ready_ns']-now)
        now = r['receipt_ns']
    assert samples and max(*ages, end[1]-now) <= 300_000_000
    assert max(b-a for a,b in zip([start[0], *keys], [*keys, end[0]])) <= 300_000_000
    return dict(matched=len(keys), max_age_ms=max(ages)/1e6,
                rtf=(end[0]-start[0])/(end[1]-start[1]))


def attempt(folder, stage):
    rig = Demo(folder)
    result = dict(stage=stage, status='FAIL')
    try:
        rig.launch()
        rig.servers()
        rig.start_feedback()
        rig.inspect()
        rig.until(rig.initial_ready, 3)
        start = result['start'] = mark(rig)
        rig.pump(6.1 if stage.startswith('ready') else 2.1)
        end = result['disarmed_end'] = mark(rig)
        rig.pump(.15)
        validate_window(rig, start, end)
        if not stage.startswith('ready'):
            drive(rig, stage, result)
        result['end'] = mark(rig)
        rig.pump(.15)
        assert not rig.call('status')['armed']
        result['status'] = 'COLLECTED'
    except Exception:
        result['exception'] = traceback.format_exc()
        print(result['exception'], flush=True)
        rig.monitor = False
        if rig.tracker is not None:
            rig.tracker.fault('demo aborted', time.monotonic_ns())
            try:
                rig.call('revoke')
                rig.dispatch()
                rig.pump(6.1, check=False)
            except Exception:
                result['fault_stop_error'] = traceback.format_exc()
    finally:
        rig.monitor = False
        write(folder/'summary.json', result)
        rig.close()
    return result

def drive(rig, stage, result):
    config = load_route_config(ROOT/'config/navigation/lawnmower_fixture.yaml').parameters
    assert (config.lane_count, config.lane_length_m, config.lane_spacing_m) == (3, 2.4, .8)
    route = rig.prepare(replace(config, lane_count=1) if stage.startswith('lane') else config)
    result['reference'] = route.reference.stamp_ns
    if not stage.startswith('lane'):
        args = rig.session, route, rig.config
        rig.tracker = (RouteTracker(*args) if stage == 'route' else
                       TurnTracker(*args, 1 if stage=='left' else -1))
        rig.port.tracker = rig.tracker
        rig.until(lambda: rig.tracker._feedback and rig.tracker._settled(rig.tracker._feedback), 3)
    if stage in ('left', 'right'):
        result['targets'] = [[0., 0., math.pi/2 if stage=='left' else -math.pi/2]]
    else:
        # One static odom path per action. Each setPlan replaces the RPP endpoint.
        assert rig.tracker.prototype_final_stop == stage.startswith('lane')
        targets = result['targets'] = []
        for i, segment in enumerate(route.segments):
            point = segment.nominal.points[-1]
            if i:
                targets.append([*targets[-1][:2], segment.nominal.start_heading_rad])
            targets.append([point.x, point.y, point.yaw])
        result['segments'] = [s.nominal.segment_id for s in route.segments]
    assert rig.graph() == rig.owners and not rig.call('status')['armed']
    rig.begin()
    rig.until(lambda: rig.tracker.phase in ('COMPLETE','FAULT','CANCELLED'), 150 if stage=='route' else 50)
    result['observation'] = mark(rig)
    rig.pump(6.1)
    result.update(phase=rig.tracker.phase, reason=rig.tracker.reason, stopped=rig.tracker.stop_verified)
    assert rig.tracker.phase == 'COMPLETE' and rig.tracker.stop_verified, result


STAGES = ('ready', 'ready2', 'lane1', 'lane2', 'left', 'right', 'route')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def manifest(base):
    from clock_bridge_trial import selector_identity
    from rover_navigation import reference, route, tracking_ros
    nav = Path(get_package_prefix('rover_navigation'))
    control = Path(get_package_prefix('rover_control'))
    assert nav == base/'install/rover_navigation'
    selector = selector_identity(True)
    files = {Path(f) for f in selector['prototype']['goal_entry']['files']}
    clock = ROOT/'artifacts/navigation/d-clock-delivery-20261224T045251393916Z/bridge-v2-install/ros_gz_bridge/lib'
    files.update([clock/'libros_gz_bridge.so', clock/'ros_gz_bridge/parameter_bridge',
                  control/'lib/rover_control/command_gateway', control/'share/rover_control/config/cnc.yaml',
                  nav/'lib/rover_navigation/command_selector', nav/'share/rover_navigation/launch/authority.launch.py',
                  nav/'share/rover_navigation/config/reference.yaml', base/'observer-build/libmotor_response_observer.so',
                  base/'observer/observer.cpp', ROOT/'worlds/rover_flat.sdf', ROOT/'models/test_diff_drive_xacro.urdf',
                  HERE/'fixtures/clock_loopback_udp.xml', HERE/'wheel_demo/bin/gz',
                  HERE/'wheel_demo/simulation.launch.py', HERE/'wheel_demo/sensorless.patch', HERE/'wheel_demo.sh'])
    for name in ['run_wheel_demo', 'score_wheel_demo', 'audit_wheel_demo', 'test_wheel_demo', 'wheel_demo.launch',
                 'run_authority_sim', 'run_authority_pivot', 'authority_fixture', 'tracking_fixture',
                 'nav2_fixture_config', 'feedback_window', 'clock_bridge_trial', 'score_lane_prototype',
                 'analyze_rest_evidence', 'investigate_authority_sim']:
        files.add(HERE/(name+'.py'))
    for name in ['launch/simulation/view_rover_launch.py', 'launch/robot_model.py', 'launch/drivetrain_geometry.py',
                 'launch/perception/footprint_geometry.py', 'scripts/environment/isolate_process_group.py',
                 'tests/motor_response/observer/observer.cpp','tests/motor_response/observer/CMakeLists.txt',
                 'src/rover_control/cpp/command_gateway.cpp']:
        files.add(ROOT/name)
    for mod in (reference, route, tracking_ros):
        assert Path(mod.__file__).is_relative_to(nav)
    for f in (ROOT/'src/rover_navigation/python').glob('*.py'):
        installed = Path(reference.__file__).parent/f.name
        assert digest(installed) == digest(f)
        files.update((installed, f))
    files.update((ROOT/'config').rglob('*.yaml'))
    ros = Path('/opt/ros/jazzy/lib')
    for rel in ['nav2_controller/controller_server','nav2_behaviors/behavior_server',
                'controller_manager/spawner','libdiff_drive_controller.so','libgz_ros2_control-system.so',
                'libnav2_regulated_pure_pursuit_controller.so']:
        files.add(ros/rel)
    for pattern in ('*goal_checker*.so','*progress_checker*.so','*spin*.so','libcontroller_server_core.so'):
        files.update(ros.glob(pattern))
    return {str(f):digest(f) for f in sorted(files)}


def fingerprint(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def run(base, stage):
    from audit_wheel_demo import audit
    from feedback_window import defer_full_collection
    from score_wheel_demo import score
    assert __debug__ and os.environ['ROS_DOMAIN_ID'] == '219'
    assert base.parent == ROOT/'artifacts/navigation' and base.name.startswith('wheel-demo-')
    assert not any(os.environ.get(k) for k in ['LD_PRELOAD','FASTRTPS_DEFAULT_PROFILES_FILE',
                                               'FASTDDS_DEFAULT_PROFILES_FILE','FASTDDS_BUILTIN_TRANSPORTS'])
    pins = manifest(base)
    key = fingerprint(pins)[:12]
    snapshot = base/('sources-'+key)
    if stage == 'pin':
        snapshot.mkdir()
        for name in pins:
            f = Path(name)
            if f.is_relative_to(ROOT) and not f.is_relative_to(ROOT/'artifacts') and not f.is_relative_to(ROOT/'install'):
                target = snapshot/f.relative_to(ROOT)
                target.parent.mkdir(exist_ok=True, parents=True)
                shutil.copy2(f, target)
        write(snapshot/'manifest.json', pins)
        shutil.copy2(base/'regression.log', snapshot/'regression.log')
        print('Pinned', len(pins), 'inputs', key)
        return
    assert read(snapshot/'manifest.json') == pins
    assert ' passed' in (snapshot/'regression.log').read_text()
    folder = base/(stage+'-'+key)
    assert not folder.exists(), 'single use only'
    previous = {}
    for prerequisite in STAGES[:STAGES.index(stage)]:
        prior = base/(prerequisite+'-'+key)
        old = read(prior/'score.json')
        assert old['status'] == 'PASS' and read(prior/'manifest.json') == pins
        assert old == score(prior, read, feedback_checks), prerequisite
        assert read(prior/'command-audit.json') == audit(prior), prerequisite
        previous[prerequisite] = digest(prior/'score.json')
    print(folder, flush=True)
    with defer_full_collection():
        result = attempt(folder, stage)
    write(folder/'manifest.json', pins)
    write(folder/'prerequisites.json', previous)
    try:
        assert manifest(base) == pins, 'configuration changed during recording'
        report = score(folder, read, feedback_checks)
    except Exception:
        report = dict(status='FAIL', error=traceback.format_exc())
    write(folder/'score.json', report)
    print(json.dumps(report, indent=2))
    if report['status'] != 'PASS':
        raise SystemExit(1)
    write(folder/'command-audit.json', audit(folder))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path)
    parser.add_argument('stage', choices=(*STAGES, 'pin'))
    args = parser.parse_args()
    run(args.base.resolve(), args.stage)
