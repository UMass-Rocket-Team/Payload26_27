"""F with Jazzy actions, the E planner and an isolated kinematic command sink."""

from copy import deepcopy
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import time
from uuid import UUID

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import FollowPath, Spin
from nav_msgs.msg import Path as RosPath
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.serialization import deserialize_message, serialize_message
from unique_identifier_msgs.msg import UUID as GoalID

from rover_navigation.authority import Command
from rover_navigation.autonomous import AutonomousSelector, Binding, Candidate, Snapshot
from rover_navigation.executive import Detour, Executive
from rover_navigation.reference import planar_pose, wrap
from rover_navigation.reference_ros import rigid, stamp_ns, to_ros_path
from rover_navigation.route import bind_route, generate_route
from rover_navigation.route_config import load_route_config

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'e'))
from test_detour_actions import DetourRig, ROOT
from nav2_fixture_config import NAMESPACE
from sink import clear_corridor, key
from test_costmap_ros import Rig as ClockRig


class ExecutiveRig(DetourRig):
    controller_server = ('rover_map_bridge', 'f_controller_server')

    def __init__(self, folder):
        self.nav = None
        self.observing = False
        self.outputs, self.receipts, self.timers = [], [], []
        self.last_sample = self.active = self.pending = self.result = None
        self.handle = self.saved = None
        self.paused = False
        self.dispatched = 0
        self.cancel_sent = False
        self.injected_at = self.expiry_issued = None
        self.replayed = False
        self.checked_path = None
        super().__init__(folder)

    def pump(self, duration=.25):
        # Account for callback and executive work within the 10 ms tick.
        ClockRig.pump(self, duration)

    def tick_work(self):
        for _ in range(10):
            self.executor.spin_once(timeout_sec=0.)
        if self.observing:
            self.observe()
            self.advance()

    def now_pair(self):
        return round(self.now * 1e9), time.monotonic_ns()

    def observe(self):
        if self.observing:
            super().observe()

    def on_pose(self, tf):
        if self.observing:
            self.feedback()
            assert self.odom_sample.header.stamp == tf.header.stamp

    def feedback(self):
        if self.odom_sample is None or stamp_ns(self.odom_sample.header.stamp) != self.now_pair()[0]:
            super().feedback()

    def prepare(self, *, one_lane=False, obstacle=True):
        self.start()
        if obstacle:
            self.obstacle = .38
            self.until(lambda: self.sink.current_map() and 254 in self.sink.grid.cells, 3)
            self.obstacle = None
        self.start_outputs()
        self.observing = True
        self.settle()
        self.session.start('f-ros', **self.clocks())
        cfg = load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml')
        params = replace(cfg.parameters, lane_count=1) if one_lane else cfg.parameters
        route = bind_route(self.session, generate_route('f', params, cfg.limits), **self.clocks())
        self.selector = self.make_selector()
        self.nav = Executive(deepcopy(self.session), route, self.tracking, self.selector)
        self.nav.last_sample = self.evidence
        self.sink.map_changed = self.sync_map
        self.clients = {
            'spin': ActionClient(self.node, Spin, NAMESPACE + '/spin'),
            'track': ActionClient(self.node, FollowPath, NAMESPACE + '/follow_path')}
        self.until(lambda: all(c.server_is_ready() for c in self.clients.values()), 5)
        self.timer_f = self.node.create_timer(.01, self.timer_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.until(lambda: self.nav.state == 'READY', 3)
        self.nav.start(*self.now_pair())

    def start_outputs(self):
        self.sink.authorize = self.authorize

    def make_selector(self):
        return AutonomousSelector(self.session.config, self.record)

    def record(self, mono, command):
        self.active = command if any(command.linear + command.angular) else None
        self.outputs.append(dict(ns=mono, stamp=command.stamp_ns, v=command.linear[0],
                                 w=command.angular[2], reason=self.selector.core.reason))

    def timer_tick(self):
        self.timers.append(time.monotonic_ns())
        self.tick()

    def tick(self):
        ros, mono = self.now_pair()
        self.selector.tick(ros, mono)
        if self.selector.snapshot and (not self.sink.current_map()
                                       or key(self.sink.grid) != self.selector.snapshot.key):
            self.selector.withdraw(ros, mono)

    def sync_map(self):
        self.tick()
        if not self.sink.current_map() or not self.matched():
            return
        grid = self.sink.grid
        if self.selector.snapshot and key(grid) == self.selector.snapshot.key:
            return
        snapshot = Snapshot(*key(grid), stamp_ns(grid.update_stamp), self.sink.received['grid'],
                            True, True, grid.generation, self.path_clear, self.swept_clear)
        self.selector.update_map(snapshot, *self.now_pair())
        if self.nav and not self.paused and self.selector.core.armed:
            self.nav.step(*self.now_pair())

    def path_clear(self, goal, pose, detour, leg):
        checked = (key(self.sink.grid), goal.uuid, self.nav.state)
        if detour:
            if leg == len(detour.corners) and self.nav.state == 'SETTLE':
                self.sample()
                return self.planner.rejoined()
            # Revalidate the remaining legs on each new grid and before each
            # goal. The sink still checks the live swept arc on every candidate.
            if checked != self.checked_path:
                self.sample()
                if not self.planner.revalidate(min(leg, len(detour.corners)-1)):
                    return False
                self.checked_path = checked
            return True
        if checked != self.checked_path:
            cmd = Twist()
            cmd.linear.x = .15 if goal.source == 'track' else 0.
            if not clear_corridor(self.sink.grid, self.odom_sample.pose.pose, cmd):
                return False
            self.checked_path = checked
        return True

    def swept_clear(self, candidate):
        # The E0 sink evaluates the original candidate against the same grid.
        return self.sink.current_map() and key(self.sink.grid) == candidate.binding.map_key

    def authorize(self, source, msg):
        self.observe_feedback()
        goal = UUID(bytes=bytes(msg.goal_id))
        assert goal.int
        twist = msg.command.twist
        pose = msg.pose.pose
        binding = Binding(self.selector.core.generation, source, goal, key(msg))
        candidate = Candidate(binding, planar_pose(rigid(pose.position, pose.orientation), self.session.config),
                              stamp_ns(msg.pose.header.stamp),
                              Command(stamp_ns(msg.command.header.stamp), msg.command.header.frame_id,
                                      (twist.linear.x, twist.linear.y, twist.linear.z),
                                      (twist.angular.x, twist.angular.y, twist.angular.z)))
        if (self.saved and source == 'track' and self.saved.binding.goal != goal and not self.replayed
                and self.selector.grant and self.selector.grant.binding == binding):
            assert not self.selector.receive(self.saved, *self.now_pair())
            self.replayed = True
        accepted = self.selector.receive(candidate, *self.now_pair())
        self.receipts.append(dict(ns=time.monotonic_ns(), goal=str(goal), source=source,
                                  generation=msg.generation, accepted=accepted,
                                  grant=bool(self.selector.grant), pose_stamp=candidate.pose_stamp_ns,
                                  matched=candidate.pose_stamp_ns in self.selector.feedback_history))
        if accepted and source == 'track' and self.saved is None:
            self.saved = candidate
        return accepted

    def plan_route(self):
        request = self.nav.plan
        path = to_ros_path(self.session, request.segment.path, **self.clocks())
        start = time.monotonic_ns()
        result = self.planner.plan(request.segment.nominal.segment_id, serialize_message(path),
                                   request.progress, self.tracking.position_tolerance_m)
        assert (result['epoch'], result['generation']) == request.snapshot.key
        self.legs = [deserialize_message(data, RosPath) for data in result.pop('legs')]
        result.pop('rejoin')
        corners = tuple(planar_pose(rigid(leg.poses[-1].pose.position, leg.poses[-1].pose.orientation),
                                    self.session.config) for leg in self.legs)
        self.plan = dict(result, duration_ms=(time.monotonic_ns()-start)/1e6)
        self.nav.planned(request, Detour(request, result['side'], corners, result['rejoin_m']),
                         *self.now_pair())

    def dispatch(self):
        goal = self.nav.goal
        if goal.source == 'spin':
            request = Spin.Goal(target_yaw=float(goal.angle))
            self.stamp(request.time_allowance, (self.nav.deadline-time.monotonic_ns())/1e9)
        else:
            request = FollowPath.Goal(controller_id='FollowPath', goal_checker_id='stopped')
            if self.nav.detour:
                self.leg = self.nav.leg
                request.path = self.next_leg(self.legs[self.leg])
            else:
                segment = self.nav.segment
                request.path = to_ros_path(self.session, segment.path, **self.clocks())
                # Keep the original samples at or ahead of verified progress.
                request.path.poses = [pose for distance, pose in zip(segment.nominal.sample_s_m,
                                      request.path.poses) if distance >= self.nav.progress - 1e-9]
                assert len(request.path.poses) >= 2
                self.continuation_start = request.path.poses[0].pose.position.x
        self.sink.source = goal.source
        self.pending = self.clients[goal.source].send_goal_async(
            request, goal_uuid=GoalID(uuid=list(goal.uuid.bytes)))
        self.dispatched += 1
        self.cancel_sent = False
        self.actions.append(dict(goal=str(goal.uuid), source=goal.source, leg=self.nav.leg,
                                 issued=time.monotonic_ns(), target=list(vars(goal.target).values())))

    def progress_actions(self):
        if self.pending and self.pending.done():
            self.handle = self.pending.result()
            self.pending = None
            assert self.handle.accepted and bytes(self.handle.goal_id.uuid) == self.nav.goal.uuid.bytes
            self.result = self.handle.get_result_async()
        if self.result and self.result.done():
            result = self.result.result()
            if self.nav.terminal(self.nav.goal.uuid, result.status == GoalStatus.STATUS_SUCCEEDED
                                 and not result.result.error_code, *self.now_pair()) is False:
                return
            self.actions[-1].update(status=result.status, error=result.result.error_code,
                                    terminal=time.monotonic_ns())
            self.sink.source = None
            self.handle = self.result = None
        if self.handle and self.nav.goal.uuid in self.nav.cancellations and not self.cancel_sent:
            self.cancel_sent = True
            self.handle.cancel_goal_async()

    def observe_feedback(self):
        self.observe()
        if self.last_sample is not self.evidence:
            self.selector.observe_feedback(self.evidence, *self.now_pair())
            self.last_sample = self.evidence

    def advance(self):
        if self.nav is None:
            return
        self.observe_feedback()
        self.sync_map()
        if self.matched() and self.sink.current_map():
            self.settled = self.nav.state in ('PLAN_DETOUR', 'ARMING', 'SETTLE')
            if not self.paused:
                self.nav.step(*self.now_pair())
                if self.nav.plan:
                    self.settled = True
                    self.sample()
                    self.plan_route()
                if len(self.nav.issued) > self.dispatched:
                    self.dispatch()
        elif not self.paused and self.nav.state in ('DISARMED', 'READY'):
            # The mirror can lag the next grid by a tick. Keep checking
            # feedback without advancing readiness on an unmatched grid.
            ros, mono = self.now_pair()
            snapshot = self.selector.snapshot
            sample = self.selector.core.feedback
            if not snapshot or not snapshot.current(ros, mono) or not sample or not self.matched():
                self.nav.step(ros, mono, servers_ready=False)
            elif sample != self.nav.last_sample:
                self.nav.last_sample = sample
                self.nav.tracker.observe(sample, ros_ns=ros, monotonic_ns=mono)
        if not self.paused:
            self.progress_actions()
        self.integrate()

    def integrate(self):
        v, w = self.target()
        x, y, z, yaw = self.pose
        self.pose = [x + .01*v*math.cos(yaw+.005*w), y + .01*v*math.sin(yaw+.005*w),
                     z, wrap(yaw+.01*w)]
        self.motion = v, w
        self.samples.append(dict(t=self.now, x=x, y=y, yaw=yaw, v=v, w=w))

    def target(self):
        if self.active and self.sink.active and self.selector.grant:
            return self.active.linear[0], self.active.angular[2]
        return 0., 0.

    def close(self):
        if self.nav:
            self.paused = True
            self.sink.source = None
            self.selector.stop('teardown', *self.now_pair())
            if self.handle and self.result and not self.result.done():
                self.handle.cancel_goal_async()
                self.until(self.result.done, 3)
            (self.folder/'f.json').write_text(json.dumps(dict(
                states=self.nav.events, outputs=self.outputs, candidates=self.receipts, timers=self.timers,
                bypassed=self.nav.bypassed, plan=getattr(self, 'plan', None), replayed=self.replayed,
                expiry_issued=self.expiry_issued, injected=self.injected,
                continuation_start=getattr(self, 'continuation_start', None),
                pose=self.pose, fault=self.selector.fault), indent=2))
        super().close()


@pytest.mark.parametrize('case', ['blocked', 'expiry', 'rejoin', 'continuation'])
def test_ros_executive(tmp_path, case):
    rig = ExecutiveRig(tmp_path)
    try:
        rig.prepare(one_lane=case == 'continuation')
        deadline = time.monotonic() + (110 if case == 'continuation' else 65)
        while time.monotonic() < deadline:
            rig.pump(.01)
            state = rig.nav.state
            assert state != 'FAULT', (rig.nav.reason, rig.actions, rig.outputs[-5:])
            if case == 'expiry' and rig.active and rig.handle:
                rig.paused = True
                issued = rig.selector.last_renewal.issued_ns
                rig.expiry_issued = issued
                rig.until(lambda: rig.selector.fault is not None, 1)
                assert rig.selector.fault == 'authorization heartbeat expired'
                assert not rig.selector.core.armed and rig.active is None
                rig.until(lambda: any(c['ns'] >= issued + 250_000_000 for c in rig.receipts), 1)
                assert not any(c['accepted'] and c['ns'] >= issued + 250_000_000 for c in rig.receipts)
                break
            if case == 'blocked' and rig.saved and rig.pose[0] > .06 and not rig.injected_at:
                rig.obstacle = .22
                rig.injected = None
                rig.injected_at = time.monotonic_ns()
            if rig.injected_at and rig.injected:
                rig.obstacle = None
            if state == 'BLOCKED':
                assert case == 'blocked' and rig.injected_at and not rig.nav.bypassed
                assert len(rig.actions) == 2 and rig.motion == (0., 0.)
                assert rig.actions[-1]['status'] in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
                blocked = next(t for t, state, _, reason in rig.nav.events if reason == 'blocked')
                assert not any(c['accepted'] and c['ns'] >= blocked for c in rig.receipts)
                break
            if case == 'continuation' and state == 'COMPLETE':
                assert rig.replayed and len(rig.actions) == 8
                assert all(a['status'] == 4 and not a['error'] for a in rig.actions)
                assert rig.nav.bypassed == [(rig.nav.segment.nominal.segment_id, 0., .75)]
                assert rig.continuation_start == pytest.approx(.75)
                assert rig.nav.tracker.stop_verified and rig.motion == (0., 0.)
                assert not rig.selector.core.armed
                break
            if rig.nav.bypassed and case != 'continuation':
                assert case == 'rejoin' and rig.replayed
                assert len(rig.actions) == 7 and all(a['status'] == 4 for a in rig.actions)
                assert rig.nav.state == 'ARMING' and rig.nav.goal.source == 'track'
                assert rig.nav.goal.segment_id == rig.nav.bypassed[0][0]
                break
        else:
            pytest.fail(f'Executive timed out in {rig.nav.state}')
        assert not rig.node.count_publishers('/rover/cmd_vel')
        assert not rig.node.count_publishers('/diff_drive_controller/cmd_vel')
    finally:
        rig.close()


def test_manual_resume(tmp_path):
    rig = ExecutiveRig(tmp_path)
    try:
        rig.prepare(one_lane=True, obstacle=False)
        rig.until(lambda: rig.handle and rig.active and rig.pose[0] >= .10, 6)
        original = rig.nav.goal
        rig.nav.cancel(*rig.now_pair(), takeover=True)
        rig.until(lambda: rig.nav.state == 'SUSPENDED', 3)
        core = rig.selector.core
        assert core.source == 'manual' and not core.armed and not core.pending_action
        assert rig.actions[0]['status'] == GoalStatus.STATUS_CANCELED
        rig.pump(.75)
        assert rig.nav.state == 'SUSPENDED' and rig.motion == (0., 0.)
        assert len(rig.actions) == 1
        zero = Command(rig.now_pair()[0], 'base_link', (0.,)*3, (0.,)*3)
        assert not core.receive('manual', zero, *rig.now_pair())
        rig.until(lambda: rig.sink.current_map() and rig.matched(), 1)
        rig.nav.resume(*rig.now_pair())
        assert rig.nav.state == 'ARMING' and not core.armed
        rig.until(lambda: rig.handle and rig.active and rig.replayed, 3)
        assert rig.nav.goal.uuid != original.uuid
        assert rig.nav.goal.segment_id == original.segment_id
        assert not rig.nav.bypassed
        assert rig.continuation_start >= rig.nav.progress - .05
        rig.nav.cancel(*rig.now_pair())
        rig.until(lambda: rig.nav.state == 'CANCELLED', 3)
        assert rig.motion == (0., 0.) and not core.armed
        assert not rig.node.count_publishers('/rover/cmd_vel')
        assert not rig.node.count_publishers('/diff_drive_controller/cmd_vel')
    finally:
        rig.close()
