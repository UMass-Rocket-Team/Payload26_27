"""Isolated checked-command selector and real C++ gateway, with a recording sink."""

import json
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import UUID

import pytest
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped

from rover_navigation.authority_ros import AuthorityClient
from rover_navigation.reference_ros import stamp_ns
from test_executive_ros import ClockRig, NAMESPACE, ROOT
import test_actions
from test_actions import ActionRig


class GatewayEndpoints:
    def launch(self, package, executable, args):
        env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                   ROS_LOG_DIR=str(self.folder / 'ros-logs'))
        path = Path(get_package_prefix(package)) / 'lib' / package / executable
        log = (self.folder / (executable + '.log')).open('w')
        proc = subprocess.Popen([str(path), '--ros-args', *args], env=env, stdout=log,
                                stderr=subprocess.STDOUT)
        self.children_f[executable] = proc, log
        return proc

    def capture(self, messages, msg):
        stamp = msg.header.stamp
        messages.append(dict(ns=time.monotonic_ns(), stamp=stamp.sec*10**9 + stamp.nanosec,
                             frame=msg.header.frame_id, v=msg.twist.linear.x, w=msg.twist.angular.z))

    def start_gateway(self):
        self.node.create_subscription(TwistStamped, '/rover/cmd_vel',
                                      lambda msg: self.capture(self.selected, msg), 100)
        self.node.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
                                      lambda msg: self.capture(self.downstream, msg), 100)
        self.gateway = self.launch('rover_control', 'command_gateway',
                                   ['--params-file', str(ROOT / 'config/rover_control/cnc.yaml')])
        self.until(lambda: self.downstream and self.downstream[-1]['stamp'] > 0, 5)
        self.worker = self.launch('rover_navigation', 'autonomous_selector',
                                  ['-p', 'use_sim_time:=true', '-r', '/odom:=' + NAMESPACE + '/odom'])
        self.client = AuthorityClient(self.node)
        self.deadline = time.monotonic() + 15
        self.until(self.client.client.service_is_ready, 5)
        self.until(lambda: self.node.count_publishers('/rover/cmd_vel') == 1, 5)
        self.until(lambda: self.node.count_subscribers('/perception/map_snapshot') == 4, 5)
        self.until(lambda: self.node.count_subscribers(NAMESPACE + '/odom') >= 2, 5)
        self.pump(.6)
        for topic, name in [('/rover/cmd_vel', 'command_selector'),
                            ('/diff_drive_controller/cmd_vel', 'command_gateway')]:
            self.until(lambda: [p.node_name for p in self.node.get_publishers_info_by_topic(topic)]
                       == [name], 5)
        assert self.node.count_subscribers('/diff_drive_controller/cmd_vel') == 1
        assert not self.node.count_subscribers('/navigation/input/track')
        assert not self.node.count_subscribers('/navigation/input/spin')
        assert not any(o['v'] or o['w'] for o in self.selected + self.downstream)

    def stop_gateway(self):
        for proc, log in reversed(list(self.children_f.values())):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=5)
            log.close()
        exits = {name: proc.returncode for name, (proc, _) in self.children_f.items()}
        expected = {name: 0 for name in exits}
        if getattr(self, 'killed', None) is not None:
            expected['autonomous_selector'] = -signal.SIGKILL
        assert exits == expected, f'Unexpected gateway child exits {exits}, expected {expected}'


class GatewayRig(GatewayEndpoints, ActionRig):
    controller_server = ('rover_map_bridge', 'f_controller_server')

    def __init__(self, folder):
        self.children_f = {}
        self.selected, self.downstream, self.controls = [], [], []
        self.activation = self.last_issued = self.killed = None
        self.renewed_map = None
        self.result = self.handle = None
        super().__init__(folder, mirror_rate=20.)
        self.feedback_timer.cancel()

    def pump(self, duration=.25):
        ClockRig.pump(self, duration)

    def tick_work(self):
        for _ in range(10):
            self.executor.spin_once(timeout_sec=0.)

    def on_pose(self, tf):
        if hasattr(self, 'odom'):
            self.feedback()

    def now_pair(self):
        return round(self.now * 1e9), time.monotonic_ns()

    def call(self, operation, *, expected=True, **fields):
        if operation != 'status':
            fields.setdefault('generation', self.generation)
            fields.update(stamp_ns=self.now_pair()[0])
        future = self.client.request(operation, **fields)
        deadline = time.monotonic() + 1.5
        while not future.done():
            self.pump(.01)
            assert time.monotonic() < self.deadline
            if operation == 'status' and time.monotonic() >= deadline:
                # Discovery can precede a usable service reply path. Only
                # retry a read-only query, never a pending control operation.
                future.cancel()
                return {}
        reply = future.result().result
        self.controls.append(dict(op=operation, fields=fields, ok=reply.successful, reason=reply.reason,
                                  ns=time.monotonic_ns()))
        if expected is not None:
            assert reply.successful == expected, reply.reason
        if reply.successful:
            status = json.loads(reply.reason)
            self.generation = status['generation']
            return status
        return None

    def prepare(self, source):
        self.start()
        self.start_gateway()
        self.wait_status('map_ready')
        assert not self.call('status')['armed']
        self.call('select', source=source)
        self.until(lambda: self.selected, 2)
        self.call('arm', expected=False)
        self.call('heartbeat', expected=False)
        self.handle, self.result = self.goal(source)
        self.action = str(UUID(bytes=bytes(self.handle.goal_id.uuid)))
        self.wait_status('arm_ready')
        self.call('arm', action=self.action, epoch=0, map_generation=0, expected=False)
        self.call('bind', action=self.action, expected=False)
        self.call('renew', action=str(UUID(int=1)), epoch=self.sink.grid.epoch,
                  map_generation=self.sink.grid.generation, issued_ns=time.monotonic_ns(), expected=False)
        # Wait for a live command on the applied generation before starting
        # the source watchdog. The observer has no authority to forward it.
        self.until(lambda: self.sink.active is not None, 1)
        until = time.monotonic() + 2.
        while time.monotonic() < until:
            if self.authorize('arm'):
                break
            self.pump(.01)
        else:
            raise AssertionError((self.call('status'), self.controls[-4:]))
        self.activation = time.monotonic_ns()

    def wait_status(self, field):
        # A status call pumps the clock. A second call can land on a different
        # map generation, so use the same response for the readiness decision.
        until = time.monotonic() + 5.
        while time.monotonic() < until:
            status = self.call('status')
            if status.get(field):
                return
        raise AssertionError(status)

    def authorize(self, op):
        grid = self.sink.grid
        if not grid or grid != self.sink.mirror:
            return False
        fields = dict(action=self.action, epoch=grid.epoch, map_generation=grid.generation)
        if op == 'renew':
            fields['issued_ns'] = time.monotonic_ns()
            if (self.renewed_map == grid.generation
                    and fields['issued_ns'] - self.last_issued < 50_000_000):
                return True
        status = self.call(op, expected=None, **fields)
        if status and op == 'renew':
            self.last_issued = fields['issued_ns']
            self.renewed_map = grid.generation
        return bool(status)

    def stream(self):
        end = time.monotonic() + 3
        while time.monotonic() < end:
            self.authorize('renew')
            self.pump(.01)
            if (abs(self.downstream[-1]['v']) + abs(self.downstream[-1]['w']) > .01
                    and abs(self.selected[-1]['v']) + abs(self.selected[-1]['w']) > 0):
                return
        raise AssertionError((self.call('status'), self.controls[-5:], self.selected[-5:]))

    def close(self):
        try:
            if self.handle and not self.result.done():
                self.handle.cancel_goal_async()
                self.until(self.result.done, 3)
        finally:
            try:
                self.stop_gateway()
            finally:
                (self.folder / 'gateway.json').write_text(json.dumps(dict(
                    selected=self.selected, downstream=self.downstream, controls=self.controls,
                    activation=self.activation, last_issued=self.last_issued, killed=self.killed,
                    candidates=[dict(stamp=stamp_ns(c.command.header.stamp), goal=str(UUID(bytes=bytes(c.goal_id))))
                                for _, c in self.sink.candidates if c.command.header.stamp.sec]), indent=2))
                super().close()


@pytest.mark.parametrize('source', ['track', 'spin'])
def test_repeated_stamp(tmp_path, monkeypatch, source):
    """Keep the action running across a brief pause in pose or clock updates."""
    profile = test_actions.profile

    def faster_controller(root):
        tracking, reference, cnc, params, polygon = profile(root)
        params[NAMESPACE + '/controller_server']['ros__parameters']['controller_frequency'] = 40.
        params[NAMESPACE + '/behavior_server']['ros__parameters']['cycle_frequency'] = 40.
        return tracking, reference, cnc, params, polygon

    monkeypatch.setattr(test_actions, 'profile', faster_controller)
    rig = GatewayRig(tmp_path)
    try:
        rig.prepare(source)
        rig.stream()
        previous = rig.selected[-1]['stamp']
        start = len(rig.sink.candidates)
        if source == 'track':
            rig.publish_pose_tf = False
            try:
                rig.pump(.085)
            finally:
                rig.publish_pose_tf = True
        else:
            # Drain the observer without publishing another /clock tick.
            until = time.monotonic() + .085
            while time.monotonic() < until:
                rig.executor.spin_once(timeout_sec=.005)
        held = rig.sink.candidates[start:]
        assert any(not any(msg.goal_id) for _, msg in held)
        assert rig.call('status')['armed']
        rig.stream()
        assert rig.selected[-1]['stamp'] > previous
        assert rig.call('status')['armed']
        stamps = [stamp_ns(msg.command.header.stamp) for _, msg in rig.sink.candidates
                  if bytes(msg.goal_id) == bytes(rig.handle.goal_id.uuid)]
        assert all(a < b for a, b in zip(stamps, stamps[1:]))
        rig.call('revoke')
        rig.pump(.6)
        assert rig.downstream[-1]['v'] == rig.downstream[-1]['w'] == 0.
    finally:
        rig.close()


def assert_takeover_stop(samples, request_stamp, candidates):
    # The topic and service have independent delivery queues. A queued command
    # can share the request's ROS tick, but must precede the takeover zero.
    stopped = False
    for sample in samples:
        if sample['v'] or sample['w']:
            assert not stopped and sample['stamp'] <= request_stamp, sample
            assert (sample['stamp'], sample['v'], sample['w']) in candidates, sample
        elif sample['stamp'] >= request_stamp:
            stopped = True
    assert stopped, 'missing selector zero at or after manual selection'


@pytest.mark.parametrize('failure', ['expiry', 'selector', 'takeover', 'spin'])
def test_gateway(tmp_path, failure):
    rig = GatewayRig(tmp_path)
    try:
        rig.prepare('spin' if failure == 'spin' else 'track')
        rig.stream()
        assert not rig.result.done()
        assert all(x['frame'] == 'base_link' for x in rig.selected + rig.downstream)
        assert all(x['stamp'] > 0 for x in rig.selected)
        assert all(0 <= x['v'] <= .3 and abs(x['w']) <= .75 for x in rig.downstream)
        stamps = {stamp_ns(msg.command.header.stamp) for _, msg in rig.sink.candidates
                  if msg.command.header.stamp.sec and bytes(msg.goal_id) == bytes(rig.handle.goal_id.uuid)}
        assert all(x['stamp'] in stamps for x in rig.selected if x['v'] or x['w'])
        if failure == 'selector':
            rig.worker.kill()
            rig.worker.wait(2)
            rig.killed = time.monotonic_ns()
            rig.pump(.75)
            assert rig.worker.returncode == -signal.SIGKILL
            assert rig.downstream[-1]['v'] == 0
            assert any(x['v'] > 0 and x['ns'] > rig.killed for x in rig.downstream)
        elif failure == 'expiry':
            deadline = rig.last_issued + 250_000_000
            rig.pump(.6)
            status = rig.call('status')
            assert not status['armed'] and 'expired' in status['fault']
            assert not rig.authorize('renew')
            assert any(x['ns'] >= deadline and not x['v'] for x in rig.selected)
            assert not any(x['ns'] >= deadline and (x['v'] or x['w']) for x in rig.selected)
            assert any(stamp_ns(c.command.header.stamp) > rig.selected[-1]['stamp'] - 300_000_000
                       for _, c in rig.sink.candidates if c.command.header.stamp.sec)
            assert not rig.result.done()
        elif failure == 'spin':
            assert any(x['w'] > 0 for x in rig.downstream)
            assert not any(x['v'] for x in rig.selected + rig.downstream)
            rig.call('revoke')
            rig.pump(.5)
        else:
            old_generation = rig.generation
            first_sample = len(rig.selected)
            status = rig.call('select', source='manual')
            request_stamp = rig.controls[-1]['fields']['stamp_ns']
            assert not status['armed'] and status['source'] == 'manual'
            rig.pump(.4)
            assert not rig.authorize('renew')
            assert not rig.call('status')['armed']
            assert status['generation'] > old_generation
            candidates = {(stamp_ns(msg.command.header.stamp), msg.command.twist.linear.x,
                           msg.command.twist.angular.z) for _, msg in rig.sink.candidates
                          if bytes(msg.goal_id) == bytes(rig.handle.goal_id.uuid)}
            assert_takeover_stop(rig.selected[first_sample:], request_stamp, candidates)
            rig.call('arm', expected=False)
            rig.handle.cancel_goal_async()
            rig.until(rig.result.done, 3)
            rig.call('terminal', generation=old_generation, action=rig.action)
            assert not rig.call('status')['armed']
        assert rig.downstream[-1]['v'] == rig.downstream[-1]['w'] == 0.
        assert rig.gateway.poll() is None
    finally:
        rig.close()
    log = (tmp_path / 'command_gateway.log').read_text()
    assert 'Rejected command' not in log
    if failure == 'selector':
        assert 'Decelerating to zero (source timeout)' in log
