"""Real Jazzy action servers, stationary TF, simulated scans and a disconnected sink."""
import json
from copy import deepcopy
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import Mock

import pytest
import yaml
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, TwistStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rover_map_bridge.msg import CheckedCommand, Snapshot

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(ROOT/'tests/perception'))
from nav2_fixture_config import profile, NAMESPACE
from test_health_ros import HealthRig
from test_preprocessing_ros import packed
import sink
from sink import Sink, key


class ActionRig(HealthRig):
    controller_server = ('nav2_controller', 'controller_server')
    profile_options = {}

    def __init__(self, folder, *, mirror_rate=None):
        self.obstacle = None
        self.injected = None
        super().__init__(folder)
        self.pose_tf_offset = 0.
        self.sink = Sink(self.node, lambda: round(self.now*1e9))
        self.servers = []
        self.raw_commands = []
        self.odom = self.node.create_publisher(Odometry, NAMESPACE+'/odom', 10)
        self.feedback_timer = self.node.create_timer(.03, self.feedback)
        _, _, _, params, _ = profile(ROOT, **self.profile_options)
        controller = params[NAMESPACE+'/controller_server']['ros__parameters']
        controller['FollowPath']['plugin'] = 'rover_map_bridge::SnapshotController'
        grid = params[NAMESPACE+'/local_costmap/local_costmap']['ros__parameters']
        del grid['static_layer'], grid['inflation_layer']
        grid.update(plugins=['snapshot'], snapshot={'plugin': 'rover_map_bridge::SnapshotLayer'})
        if mirror_rate is not None:
            grid['update_frequency'] = mirror_rate
        behavior = params[NAMESPACE+'/behavior_server']['ros__parameters']
        behavior['spin']['plugin'] = 'rover_map_bridge::SnapshotSpin'
        path = folder/'actions.yaml'
        path.write_text(yaml.safe_dump(params))
        env = {**os.environ, 'ROS_DOMAIN_ID': str(self.domain), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
        for package, executable in [self.controller_server, ('nav2_behaviors', 'behavior_server')]:
            topic = NAMESPACE+'/'+executable+'_discard'
            self.node.create_subscription(TwistStamped, topic, self.raw_commands.append, 20)
            log = (folder/(executable+'.log')).open('w')
            command = [str(Path(get_package_prefix(package))/'lib'/package/executable),
                       '--ros-args', '--params-file', str(path), '-r', '__ns:='+NAMESPACE,
                       '-r', 'cmd_vel:='+topic]
            server = 'controller_server' if (package, executable) == self.controller_server else executable
            self.servers.append((server, subprocess.Popen(command, env=env, stdout=log,
                                                             stderr=subprocess.STDOUT), log))

    def feedback(self):
        msg = Odometry()
        self.stamp(msg.header.stamp)
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.orientation.w = 1.
        self.odom.publish(msg)

    def provide(self):
        if self.obstacle is None:
            return super().provide()
        # Keep normal joint feedback and replace the empty scan with two
        # distinct, mutually supporting returns outside the model hull.
        self.raw_on = False
        super().provide()
        self.raw_on = True
        x = self.obstacle - .075
        cloud = packed([[x, .02, .05], [x, .03, .05]], self.now-.04)
        if self.injected is None:
            self.injected = time.monotonic_ns()
        self.raw.publish(cloud)

    def pump(self, duration=.25):
        # Drain the additional action, diagnostic and raw-grid callbacks
        # between clock ticks. The base fixture services one callback per tick.
        end = time.monotonic() + duration
        while time.monotonic() < end:
            super().pump(.01)
            for _ in range(10):
                self.executor.spin_once(timeout_sec=0.)

    def transition(self, server, state):
        client = self.node.create_client(ChangeState, NAMESPACE+'/'+server+'/change_state')
        self.until(client.service_is_ready, 6)
        request = ChangeState.Request()
        request.transition.id = state
        future = client.call_async(request)
        self.until(future.done, 8)
        assert future.result().success
        self.node.destroy_client(client)

    def start(self):
        self.healthy()
        for server, _, _ in self.servers:
            self.transition(server, 1)
            self.transition(server, 3)
        # Wait for the controller, Spin and sink to discover the snapshot
        # stream, then require a fresh applied generation after discovery.
        self.until(lambda: self.node.count_subscribers('/perception/map_snapshot') == 3, 5)
        discovered = self.sink.last_key
        self.until(lambda: self.sink.grid is not None and key(self.sink.grid) > discovered
                   and self.sink.grid == self.sink.mirror, 5)
        assert not self.node.count_publishers('/rover/cmd_vel')
        assert not self.node.count_publishers('/diff_drive_controller/cmd_vel')

    def goal(self, source, *, path=None, angle=1.57, timeout=6.):
        self.sink.source = source
        if source == 'spin':
            client = ActionClient(self.node, Spin, NAMESPACE+'/spin')
            goal = Spin.Goal(target_yaw=float(angle))
            self.stamp(goal.time_allowance,timeout)
        else:
            client = ActionClient(self.node, FollowPath, NAMESPACE+'/follow_path')
            goal = FollowPath.Goal(controller_id='FollowPath', goal_checker_id='stopped')
            if path is not None:
                goal.path = path
            else:
                goal.path.header.frame_id = 'odom'
                self.stamp(goal.path.header.stamp)
                for x in (0., .4, .8, 1.2):
                    pose = PoseStamped()
                    pose.header = goal.path.header
                    pose.pose.position.x = x
                    pose.pose.orientation.w = 1.
                    goal.path.poses.append(pose)
        self.until(client.server_is_ready, 5)
        future = client.send_goal_async(goal)
        self.until(future.done)
        handle = future.result()
        assert handle.accepted
        return handle, handle.get_result_async()

    def close(self):
        self.sink.source = None
        try:
            for server, process, _ in reversed(self.servers):
                if process.poll() is None:
                    self.transition(server, 4)
                    self.transition(server, 2)
        finally:
            for _, process, log in self.servers:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=6)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                log.close()
            (self.folder/'sink.json').write_text(json.dumps(self.sink.events, indent=2))
            super().close()
        assert all(process.returncode == 0 for _, process, _ in self.servers)


@pytest.mark.parametrize('source', ['spin', 'track'])
def test_stationary_action_with_late_obstacle(tmp_path, source):
    rig = ActionRig(tmp_path)
    try:
        rig.start()
        handle, result = rig.goal(source)
        rig.until(lambda: rig.sink.active is not None or result.done(), 3)
        assert rig.sink.active is not None, (result.result() if result.done() else rig.sink.candidates[-1:])
        assert key(rig.sink.active) == key(rig.sink.grid)
        # A marked cell inside the pivot disk, or ahead of the stopped rover.
        rig.obstacle = .13 if source == 'spin' else .38
        rig.until(lambda: rig.injected is not None)
        injected = rig.injected
        rig.until(lambda: any(event.get('blocked') for event in rig.sink.events), 2)
        assert any(cloud.width == 2 for cloud in rig.obstacles)
        if source == 'track':
            rig.until(lambda: any(event['event']=='blocked' for event in rig.sink.events)
                      or result.done(), 2)
        rig.pump(.3)
        assert rig.sink.active is None
        blocked = next(event for event in rig.sink.events if event.get('blocked'))
        assert not any(event['event']=='accept' and event['wall_ns'] >= blocked['wall_ns']
                       for event in rig.sink.events)
        # A normal generation change can revoke the previous command before
        # the obstacle is processed. Record both timings separately.
        withdrawals = [event for event in rig.sink.events
                       if event['event']=='withdraw' and event['wall_ns'] >= injected]
        delay = (withdrawals[0]['wall_ns']-injected)/1e6 if withdrawals else None
        (tmp_path/'timing.json').write_text(json.dumps(dict(source=source, withdrawal_ms=delay,
            first_blocked_map_ms=(blocked['wall_ns']-injected)/1e6, injected_ns=injected,
            withdrawal_reason=withdrawals[0]['reason'] if withdrawals else 'already inactive')))
        if source == 'spin':
            rig.until(result.done)
            assert result.result().result.error_code == Spin.Result.COLLISION_AHEAD
        if not result.done():
            handle.cancel_goal_async()
            rig.until(result.done)
    finally:
        rig.close()


@pytest.fixture
def evaluated():
    """Exact callbacks with a stationary pose, independent of DDS ordering."""
    now = 10_000_000_000
    gate = Sink(Mock(), lambda: now)
    gate.tick()
    gate.source = 'spin'
    grid = Snapshot(epoch=1, generation=1, valid=True, width=600, height=600,
                    origin_x=-6., origin_y=-6., resolution=.02, base_frame='base_link',
                    cells=bytes(360000), update_stamp=Time(sec=10), observation_stamp=Time(sec=10))
    grid.pose.header.frame_id = 'odom'
    grid.pose.header.stamp = Time(sec=10)
    grid.pose.pose.orientation.w = 1.
    grid.padded_footprint = [Point(x=x, y=y) for x, y in
                             [(-.12, -.08), (-.12, .08), (.12, .08), (.12, -.08)]]
    gate.update(grid)
    gate.applied(deepcopy(grid))
    gate.pose = TransformStamped()
    gate.pose.header.stamp = Time(sec=10)
    gate.pose.transform.rotation.w = 1.
    gate.health = dict(state='HEALTHY', last_valid_stamp_ns=str(now), stamp=now)
    gate.received['tf'] = gate.received['health'] = time.monotonic_ns()
    candidate = CheckedCommand(epoch=1, generation=1, pose=deepcopy(grid.pose))
    candidate.command.header.frame_id = 'base_link'
    candidate.command.header.stamp = Time(sec=10)
    candidate.command.twist.angular.z = .5
    return gate, candidate


@pytest.mark.parametrize('fault', ['wrong_epoch', 'wrong_generation', 'different_grid',
                                  'different_footprint', 'missing_tf', 'expired_tf',
                                  'expired_acquisition', 'failed_pipeline', 'future_command',
                                  'stale_command', 'wrong_source', 'partial_grid', 'clock_rewind'])
def test_reject_inconsistent_inputs(evaluated, fault):
    gate, candidate = evaluated
    if fault == 'wrong_epoch':
        candidate.epoch += 1
    elif fault == 'wrong_generation':
        candidate.generation += 1
    elif fault == 'different_grid':
        gate.mirror.cells[0] = 254
    elif fault == 'different_footprint':
        gate.mirror.padded_footprint[0].x += .01
    elif fault == 'missing_tf':
        gate.pose = None
    elif fault == 'expired_tf':
        gate.pose.header.stamp = Time(sec=9)
    elif fault == 'expired_acquisition':
        gate.health['last_valid_stamp_ns'] = '9000000000'
    elif fault == 'failed_pipeline':
        gate.health['state'] = 'DEGRADED'
    elif fault == 'future_command':
        candidate.command.header.stamp = Time(sec=11)
    elif fault == 'stale_command':
        candidate.command.header.stamp = Time(sec=9)
    elif fault == 'wrong_source':
        gate.source = 'track'
    elif fault == 'partial_grid':
        gate.grid.cells = gate.mirror.cells = bytes(359999)
    elif fault == 'clock_rewind':
        gate.now = lambda: 9_990_000_000
        gate.tick()
        gate.now = lambda: 10_000_000_000
    gate.command('spin', candidate)
    assert gate.active is None
    assert not any(e['event']=='accept' for e in gate.events)


def test_delayed_mirror_and_replay(evaluated):
    gate, candidate = evaluated
    gate.command('spin', candidate)
    assert gate.active is candidate
    newer = deepcopy(gate.grid)
    newer.generation += 1
    gate.update(newer)
    assert gate.active is None
    candidate = deepcopy(candidate)
    candidate.generation += 1
    # A command cannot be re-authorized merely by receiving a matching grid.
    gate.now = lambda: 10_010_000_000
    candidate.command.header.stamp = Time(sec=10, nanosec=1)
    gate.command('spin', candidate)
    gate.applied(deepcopy(newer))
    assert gate.active is None
    gate.command('spin', candidate)
    assert gate.active is None
    candidate.command.header.stamp = Time(sec=10, nanosec=2)
    gate.command('spin', candidate)
    assert gate.active is candidate


def test_invalidation_during_check(evaluated, monkeypatch):
    gate, candidate = evaluated
    check = sink.clear_corridor
    def invalidate(*args):
        clear = check(*args)
        gate.update(Snapshot(epoch=1, generation=2))
        return clear
    monkeypatch.setattr(sink, 'clear_corridor', invalidate)
    gate.command('spin', candidate)
    assert gate.active is None


@pytest.mark.parametrize('cost', [253, 254, 255])
@pytest.mark.parametrize('source', ['track', 'spin'])
def test_swept_interior_cell(evaluated, cost, source):
    gate, candidate = evaluated
    gate.source = source
    if source == 'track':
        candidate.command.twist.linear.x = .15
        candidate.command.twist.angular.z = 0.
    offset = 20 if source == 'track' else 0
    gate.grid.cells[300*600 + 300 + offset] = cost
    gate.applied(deepcopy(gate.grid))
    gate.command(source, candidate)
    assert gate.active is None
    assert gate.events[-1]['event'] == 'blocked'
