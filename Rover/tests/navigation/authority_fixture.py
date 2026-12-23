"""D stock servers -> actual selector -> actual gateway -> synthetic sink.

This tier intentionally substitutes ideal downstream feedback, NOT Gazebo truth.
Physical braking is measured separately by run_authority_sim.py.
"""

from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

from rover_navigation.authority_ros import AuthorityClient
from rover_navigation.route_config import load_route_config
from rover_navigation.authority_tracking_ros import AuthorizedActions

from tracking_fixture import Rig, ROOT
from nav2_fixture_config import NAMESPACE


class AuthorityRig(Rig):
    def __init__(self, folder):
        super().__init__(folder)
        self.authority = AuthorityClient(self.node)
        self.generation, self.authorized = 0, False
        self.dispatching = False
        self.next_heartbeat = 0.
        self.heartbeat_enabled = True
        self.downstream, self.selected, self.controls = [], [], []
        self.node.create_subscription(TwistStamped, '/rover/cmd_vel', self.capture_selected, 100)
        self.node.create_subscription(String, '/navigation/authority_status', self.authority_status, 100)
        self.node.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel', self.capture_downstream, 100)
        self.publishers = {source: self.node.create_publisher(TwistStamped, '/navigation/input/' + source, 1)
                           for source in ('manual', 'scripted')}
        self.halted = False
        # Only the ideal sink's hold interval changes: emulate the independent
        # downstream watchdog. Selector/gateway still load unmodified cnc.yaml.
        self.cnc = dict(self.cnc, source_timeout_sec=self.cnc['controller_timeout_sec'])

    def start_servers(self):
        self.servers_started = True
        super().start_servers()

    def transition(self, server, transition, check=True):
        if getattr(self, 'servers_started', False):
            super().transition(server, transition, check=check)

    def start_authority(self):
        env = {**os.environ, 'ROS_DOMAIN_ID': str(self.domain), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
               'ROS_LOG_DIR': str(self.folder / 'ros-logs')}
        for package, executable in [('rover_navigation', 'command_selector'), ('rover_control', 'command_gateway')]:
            command = [str(Path(get_package_prefix(package)) / 'lib' / package / executable), '--ros-args']
            if executable == 'command_gateway':
                command += ['--params-file', str(ROOT / 'config/rover_control/cnc.yaml')]
            else:
                command += ['-p', 'use_sim_time:=true', '-r', '/odom:=' + NAMESPACE + '/odom',
                            '-r', '/tf:=' + NAMESPACE + '/tf',
                            '-r', '/navigation/input/track:=' + NAMESPACE + '/track_cmd_vel',
                            '-r', '/navigation/input/spin:=' + NAMESPACE + '/spin_cmd_vel']
            log = (self.folder / (executable + '.log')).open('w')
            self.logs.append(log)
            process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.processes.append(process)
            setattr(self, executable + '_process', process)
            (self.folder / (executable + '-command.json')).write_text(json.dumps(command, indent=2))
        self.until(self.authority.client.service_is_ready, 10)
        self.pump(.4)
        self.until(lambda: self.node.count_publishers('/rover/cmd_vel') == 1 and
                   self.node.count_publishers('/diff_drive_controller/cmd_vel') == 1, 5)
        for topic, expected in [('/rover/cmd_vel', 'command_selector'),
                                ('/diff_drive_controller/cmd_vel', 'command_gateway')]:
            endpoints = self.node.get_publishers_info_by_topic(topic)
            assert len(endpoints) == 1 and endpoints[0].node_name == expected, [(x.node_name,x.node_namespace) for x in endpoints]
        (self.folder / 'ownership.json').write_text(json.dumps({topic: [x.node_name for x in
            self.node.get_publishers_info_by_topic(topic)] for topic in
            ('/rover/cmd_vel', '/diff_drive_controller/cmd_vel')}, indent=2))

    def authority_status(self, message):
        status = json.loads(message.data)
        self.generation, self.authorized = status['generation'], status['armed']
        if self.port:
            self.port.observe_authority(status)

    def call(self, operation, **fields):
        future = self.authority.request(operation, self.generation, **fields)
        self.until(future.done, 2)
        response = future.result().result
        self.controls.append(dict(operation=operation, fields=fields, success=response.successful,
                                  reason=response.reason, wall=time.monotonic(), ros_ns=self.now_ns))
        assert response.successful, response.reason
        status = json.loads(response.reason)
        self.generation, self.authorized = status['generation'], status['armed']
        return status

    def select(self, source):
        self.authorized = False
        return self.call('select', source=source)

    def capture(self, msg):
        return dict(wall=time.monotonic(), ros_ns=self.now_ns,
                    stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                    frame=msg.header.frame_id, v=msg.twist.linear.x, w=msg.twist.angular.z)

    def capture_selected(self, msg):
        self.selected.append(self.capture(msg))

    def capture_downstream(self, msg):
        self.downstream.append(self.capture(msg))
        self.targets['track'] = msg.twist.linear.x, msg.twist.angular.z, time.monotonic()

    def velocity(self, source, msg):
        self.commands.append(dict(source=source, **self.capture(msg)))

    def pump(self, duration, check=True):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if self.authorized and self.heartbeat_enabled and time.monotonic() >= self.next_heartbeat:
                self.authority.request('heartbeat', self.generation)
                self.next_heartbeat = time.monotonic() + 1 / self.cnc['publish_rate_hz']
            super().pump(.01, check=check)

    def prepare(self, parameters=None):
        route = super().prepare(parameters)
        self.port.destroy()
        self.port = AuthorizedActions(self, NAMESPACE)
        return route

    def dispatch(self):
        if self.dispatching or not self.tracker:
            return
        self.dispatching = True
        try:
            for request in self.tracker.take_requests():
                self.requests.append(dict(wall=time.monotonic(), ros_ns=self.now_ns, **asdict(request)))
                self.port.dispatch(request, ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
        finally:
            self.dispatching = False

    def send(self, source, v, w=0., *, frame='base_link', stamp=None, unsupported=False):
        msg = TwistStamped()
        msg.header.frame_id = frame
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(self.now_ns if stamp is None else stamp, 10**9)
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        if unsupported:
            msg.twist.linear.y = .1
        self.publishers[source].publish(msg)

    def stream(self, source, v, w=0., duration=.5):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.send(source, v, w)
            self.pump(.04)

    def arm_source(self, source):
        self.select(source)
        if source == 'manual':
            self.pump(.05)
            self.send('manual', 0.)
            self.pump(.04)
        self.wait_handover()
        self.call('arm')

    def wait_handover(self):
        deadline = time.monotonic() + self.config.settle_timeout_s
        while time.monotonic() < deadline:
            self.pump(.05)
            if self.call('status')['arm_ready']:
                return
        raise AssertionError('selector did not establish fresh stopped handover readiness')

    def save(self):
        super().save()
        for name in ('downstream', 'selected', 'controls'):
            if hasattr(self, name):
                (self.folder / (name + '.json')).write_text(json.dumps(getattr(self, name), indent=2))


def command_validation(output):
    rig = AuthorityRig(output)
    results = {}
    try:
        rig.start_authority()
        rig.stream('manual', .3, .75, .3)
        assert not any(x['v'] or x['w'] for x in rig.downstream)
        results['startup_disarmed'] = 'PASS'
        rig.arm_source('scripted')
        rig.stream('scripted', .6, 1.5, 1.4)  # actual gateway clamps/ramp, no second limiter
        assert abs(rig.downstream[-1]['v']-.3) < 1e-8
        assert abs(rig.downstream[-1]['w']-.75) < 1e-8
        results['mixed_saturation'] = 'PASS'
        rig.stream('manual', -.3, -.75, .12)
        assert rig.downstream[-1]['v'] > 0
        results['inactive_conflict'] = 'PASS'
        event = time.monotonic()
        rig.call('revoke')
        rig.pump(1.3)
        zeros = [x for x in rig.selected if x['wall'] >= event and x['v'] == x['w'] == 0]
        stopped = [x for x in rig.downstream if x['wall'] >= event and x['v'] == x['w'] == 0]
        assert zeros and stopped
        results['revoke_zero_s'] = zeros[0]['wall'] - event
        results['gateway_zero_s'] = stopped[0]['wall'] - event
        for fault in ('bad_frame', 'zero_stamp', 'future_stamp', 'unsupported', 'nonfinite', 'source_loss', 'lease_loss'):
            rig.arm_source('scripted')
            rig.stream('scripted', .15, duration=.4)
            started = time.monotonic()
            if fault == 'source_loss':
                rig.pump(.4)
            elif fault == 'lease_loss':
                rig.heartbeat_enabled = False
                rig.stream('scripted', .15, duration=.4)
                rig.heartbeat_enabled = True
            else:
                fields = dict(frame='odom') if fault == 'bad_frame' else dict(stamp=0) if fault == 'zero_stamp' else dict(
                    stamp=rig.now_ns+10**9) if fault == 'future_stamp' else dict(unsupported=True) if fault == 'unsupported' else {}
                rig.send('scripted', float('nan') if fault == 'nonfinite' else .15, **fields)
                rig.pump(.08)
            assert not rig.call('status')['armed'], fault
            rig.pump(.7)
            assert rig.downstream[-1]['v'] == rig.downstream[-1]['w'] == 0, fault
            zero = next(x for x in rig.selected if x['wall'] >= started and x['v'] == x['w'] == 0)
            results[fault] = dict(status='PASS', zero_s=zero['wall']-started)
        rig.arm_source('manual')
        rig.stream('manual', -.15, -.3, .7)
        assert rig.downstream[-1]['v'] < 0 and rig.downstream[-1]['w'] < 0
        rig.select('idle')
        rig.stream('scripted', .15, duration=.7)
        assert not rig.call('status')['armed']
        assert rig.downstream[-1]['v'] == rig.downstream[-1]['w'] == 0
        results['manual_explicit_no_resume'] = 'PASS'
        rig.arm_source('scripted')
        rig.stream('scripted', .15, duration=.6)
        started = time.monotonic()
        os.killpg(rig.command_selector_process.pid, signal.SIGKILL)
        rig.command_selector_process.wait(timeout=3)
        rig.processes.remove(rig.command_selector_process)
        rig.authorized = False
        rig.pump(1.)
        assert rig.downstream[-1]['v'] == rig.downstream[-1]['w'] == 0
        stop = next(x for x in rig.downstream if x['wall'] >= started and x['v'] == x['w'] == 0)
        results['selector_crash_gateway_zero_s'] = stop['wall']-started
        # Receipt jitter is not the gateway's internal steady tick duration.
        # Retain raw slopes; check the ramp envelope with one 20 Hz sampling
        # interval of endpoint uncertainty. Exact limiter slopes have C&C tests.
        slopes = {axis: max(abs((b[axis]-a[axis])/(b['wall']-a['wall'])) for a,b in
                   zip(rig.downstream, rig.downstream[1:]) if b['wall']-a['wall'] > .02) for axis in ('v','w')}
        results['receipt_slope_max'] = slopes
        gateway = __import__('yaml').safe_load((ROOT / 'config/rover_control/cnc.yaml').read_text())['command_gateway']['ros__parameters']
        uncertainty = 1 / gateway['publish_rate_hz']
        for axis, name in [('v', 'linear_acceleration'), ('w', 'angular_acceleration')]:
            bound = max(abs(v) for v in gateway[name].values())
            excess = max(abs(b[axis]-a[axis])-bound*(b['wall']-a['wall'])
                         for a,b in zip(rig.downstream, rig.downstream[1:]))
            results[axis+'_receipt_envelope_excess'] = excess
            assert excess <= bound*uncertainty
        return dict(status='PASS', checks=results)
    finally:
        rig.close()


def action_validation(output):
    rig = AuthorityRig(output)
    try:
        rig.start_servers()
        rig.start_authority()
        rig.prepare()
        rig.begin()
        rig.until(lambda: rig.tracker.phase in ('COMPLETE', 'FAULT'), 145)
        assert rig.tracker.phase == 'COMPLETE', rig.tracker.reason
        assert rig.tracker.stop_verified
        assert len(rig.port.results) == 9
        assert rig.node.count_publishers('/rover/cmd_vel') == 1
        assert rig.node.count_publishers('/diff_drive_controller/cmd_vel') == 1
        assert not rig.call('status')['armed']
        return dict(status='PASS', outcome=rig.tracker.phase, actions=len(rig.port.results),
                    endpoint=dict(x=rig.x, y=rig.y, yaw=rig.yaw), feedback='ideal downstream sink')
    finally:
        rig.close()


def handover_validation(output):
    output.mkdir(parents=True, exist_ok=False)
    results = {}
    for phase in ('TRACK', 'SPIN'):
        rig = AuthorityRig(output / phase.lower())
        try:
            rig.start_servers()
            rig.start_authority()
            # Short, valid geometry is a handover fixture, not full-route evidence.
            parameters = replace(load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml').parameters,
                                 lane_length_m=.25, lane_count=2)
            rig.prepare(parameters)
            rig.begin()
            rig.until(lambda:rig.tracker.phase == phase and (abs(rig.v)>.03 if phase=='TRACK' else abs(rig.w)>.1),15)
            old_token, old_generation = rig.tracker.active_token, rig.generation
            started = time.monotonic()
            rig.select('manual')
            assert not rig.call('status')['armed']
            rig.until(lambda:rig.tracker.phase in ('CANCELLED','FAULT'),5)
            assert rig.tracker.phase == 'CANCELLED', rig.tracker.reason
            assert rig.tracker.stop_verified
            assert rig.call('status')['pending_action'] is None
            actions_after_cancel = len(rig.port.results)
            rig.pump(.3)
            rig.send('manual',0.)
            rig.pump(.06)
            rig.wait_handover()
            rig.call('arm')
            rig.stream('manual',-.1,duration=.5)
            assert rig.downstream[-1]['v'] < 0
            assert len(rig.port.results) == actions_after_cancel
            assert rig.tracker.phase == 'CANCELLED'
            results[phase] = dict(status='PASS', terminal_ack=True, verified_stopped=True,
                                 cancelled_token=old_token, cancelled_generation=old_generation,
                                 manual_motion_wall_s=time.monotonic()-started)
        finally:
            rig.close()
    (output/'summary.json').write_text(json.dumps(results,indent=2))
    return dict(status='PASS',scenarios=results)
