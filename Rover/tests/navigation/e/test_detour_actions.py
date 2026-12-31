"""Disconnected closed-loop action tests with a kinematic odometry fixture."""
import json
from copy import deepcopy
import math
from pathlib import Path
import sys
import time

import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.serialization import deserialize_message, serialize_message

from detour_fixture import Planner
from rover_navigation.reference import ReferenceSession, wrap
from rover_navigation.reference_ros import observe_odometry, stamp_ns, to_ros_path
from rover_navigation.route import bind_route, generate_route
from rover_navigation.route_config import load_route_config

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'e0'))
from test_actions import ActionRig, ROOT
from nav2_fixture_config import profile
from sink import key


def heading(pose):
    q = pose.pose.orientation
    return 2*math.atan2(q.z, q.w)


class DetourRig(ActionRig):
    def __init__(self, folder):
        self.motion = (0., 0.)
        self.planner = Planner()
        self.actions, self.samples = [], []
        self.leg = None
        self.checked = None
        self.blocked = False
        self.odom_sample = None
        self.last_stamp = 0
        self.last_receipt = 0
        self.settled = False
        self.tracking, config, _, _, _ = profile(ROOT, **self.profile_options)
        self.session = ReferenceSession(config)
        super().__init__(folder, mirror_rate=self.tracking.controller_rate_hz)
        self.feedback_timer.cancel()
        self.blocked_at = None
        self.minimum_clearance = math.inf

    def feedback(self):
        msg = Odometry()
        self.stamp(msg.header.stamp)
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        x, y, _, yaw = self.pose
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw/2)
        msg.pose.pose.orientation.w = math.cos(yaw/2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.motion
        self.odom.publish(msg)
        self.odom_sample = msg

    def matched(self):
        if self.odom_sample is None or self.sink.pose is None:
            return False
        return self.odom_sample.header.stamp == self.sink.pose.header.stamp

    def clocks(self):
        return dict(ros_ns=round(self.now*1e9), monotonic_ns=time.monotonic_ns())

    def observe(self):
        if not self.matched():
            return
        odom = self.odom_sample
        clocks = self.clocks()
        stamp = stamp_ns(odom.header.stamp)
        if self.last_stamp != stamp:
            self.evidence = observe_odometry(
                self.session, odom, self.sink.pose, receipt_ns=clocks['monotonic_ns'],
                localization_epoch='detour-fixture', **clocks)
            self.last_stamp = stamp
            self.last_receipt = clocks['monotonic_ns']
        else:
            self.session.check(**clocks)

    def sample(self):
        assert self.sink.current_map() and self.matched()
        self.observe()
        clocks = self.clocks()
        odom = self.odom_sample
        pose = PoseStamped(header=odom.header, pose=odom.pose.pose)
        velocity = TwistStamped(twist=odom.twist.twist)
        velocity.header.stamp = odom.header.stamp
        velocity.header.frame_id = 'base_link'
        self.planner.sample(clocks['ros_ns'], serialize_message(self.sink.grid),
                            serialize_message(pose), serialize_message(velocity), self.settled)

    def advance(self):
        # Integrate only candidates accepted by the disconnected sink. The
        # fixture has no dynamics, drivetrain, gateway or Gazebo connection.
        active = self.sink.active
        if self.leg is not None and not self.blocked and self.sink.current_map():
            if self.matched() and key(self.sink.grid) != self.checked:
                self.sample()
                if not self.planner.revalidate(self.leg):
                    self.blocked = True
                    self.blocked_at = dict(generation=self.sink.grid.generation,
                                           ros_ns=self.clocks()['ros_ns'],
                                           wall_ns=time.monotonic_ns())
                    self.sink.revoke('remaining detour blocked')
                    self.sink.source = None
                    active = None
                else:
                    self.checked = key(self.sink.grid)
        v = w = 0.
        if active and not self.blocked and key(active) == self.checked:
            assert self.sink.current(active) and key(active) == self.checked
            v, w = active.command.twist.linear.x, active.command.twist.angular.z
        x, y, z, yaw = self.pose
        if self.leg is not None and not self.blocked:
            # This fixture has two stationary returns at the known world
            # coordinates below. Measure the disk gap independently of the
            # planner's inflated-grid clearance, at each feedback tick.
            radius = max(math.hypot(p.x, p.y) for p in self.footprint)
            gap = min(math.hypot(x-.38, y-offset) for offset in (.02,.03)) - radius
            self.minimum_clearance = min(self.minimum_clearance, gap)
            assert gap > 0.
        self.pose = [x+.01*v*math.cos(yaw+.005*w), y+.01*v*math.sin(yaw+.005*w),
                     z, wrap(yaw+.01*w)]
        self.motion = (v, w)
        self.samples.append(dict(t=self.now, x=x, y=y, yaw=yaw, v=v, w=w,
                                 generation=active.generation if active and (v or w) else None))

    def pump(self, duration=.25):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            if hasattr(self, 'sink'):
                self.observe()
                self.advance()
            super().pump(.01)
            if hasattr(self, 'sink'):
                self.feedback()
                self.executor.spin_once(timeout_sec=0.)

    def settle(self):
        self.sink.source = None
        self.sink.revoke('terminal acknowledgement')
        ack = self.clocks()
        start = None
        self.settled = False
        while time.monotonic_ns()-ack['monotonic_ns'] < 3_000_000_000:
            self.pump(.01)
            if not self.matched() or not self.sink.current_map():
                continue
            odom = self.odom_sample
            stamp = stamp_ns(odom.header.stamp)
            if stamp <= ack['ros_ns'] or (start and stamp <= start[0]):
                continue
            if abs(odom.twist.twist.linear.x) > .01 or abs(odom.twist.twist.angular.z) > .03:
                start = None
                continue
            self.sample()
            now = self.last_receipt
            if start is None:
                start = (stamp,now)
            elif min(stamp-start[0],now-start[1]) >= 200_000_000:
                self.settled = True
                return dict(ros_ms=(stamp-start[0])/1e6, wall_ms=(now-start[1])/1e6)
        raise AssertionError('No advancing stopped dwell')

    def prepare(self):
        self.start()
        self.obstacle = .38
        self.until(lambda: self.sink.current_map() and 254 in self.sink.grid.cells, 3)
        self.obstacle = None
        self.settle()
        self.footprint = self.sink.grid.padded_footprint
        self.session.start('detour-fixture', **self.clocks())
        cfg = load_route_config(ROOT/'config/navigation/lawnmower_fixture.yaml')
        route = bind_route(self.session,generate_route('detour',cfg.parameters,cfg.limits),**self.clocks())
        segment = route.segments[0]
        nominal = to_ros_path(self.session,segment.path,**self.clocks())
        self.sample()
        plan = self.planner.plan(segment.nominal.segment_id,serialize_message(nominal),0.,
                                 self.tracking.position_tolerance_m)
        self.legs = [deserialize_message(data,RosPath) for data in plan.pop('legs')]
        self.rejoin = deserialize_message(plan.pop('rejoin'),PoseStamped)
        self.plan = plan
        assert key(self.sink.grid) == (plan['epoch'],plan['generation'])
        assert self.legs[-1].poses[-1].pose.position == self.rejoin.pose.position
        assert nominal == to_ros_path(self.session,segment.path,**self.clocks())
        (self.folder/'plan.json').write_text(json.dumps(dict(plan, legs=[
            [[p.pose.position.x,p.pose.position.y,heading(p)] for p in leg.poses]
            for leg in self.legs]),indent=2))

    def action(self, source, target, path=None, inject=False):
        self.until(lambda:self.matched() and self.sink.current_map(),2)
        self.sample()
        if self.leg is not None:
            assert self.planner.revalidate(self.leg)
        angle = wrap(heading(target)-self.pose[3])
        length = math.hypot(target.pose.position.x-self.pose[0],target.pose.position.y-self.pose[1])
        nominal = length/self.tracking.translation_mps if path else abs(angle)/self.tracking.spin_radps
        timeout = self.tracking.action_timeout_factor*nominal+self.tracking.action_timeout_margin_s
        self.checked = None
        self.settled = False
        action = dict(source=source, leg=self.leg, angle=angle, started=self.now, timeout=timeout,
                      target=[target.pose.position.x,target.pose.position.y,heading(target)])
        self.actions.append(action)
        handle, result = self.goal(source,path=path,angle=angle,timeout=timeout)
        deadline = time.monotonic()+timeout
        while not result.done() and time.monotonic()<deadline:
            self.pump(.01)
            if inject and self.sink.active is not None and self.pose[0] > .06 and self.injected is None:
                self.obstacle = .22
            if inject and self.injected is not None:
                self.obstacle = None
            if self.blocked:
                break
        if not result.done():
            self.sink.source = None
            self.sink.revoke('cancel')
            handle.cancel_goal_async()
            self.until(result.done,3)
        action['status'] = result.result().status
        action['error'] = result.result().result.error_code
        action['dwell'] = self.settle()
        action['elapsed'] = self.now-action['started']
        action['stop_pose'] = [self.pose[0],self.pose[1],self.pose[3]]
        if self.blocked:
            assert action['status'] in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
            return False
        assert action['status'] == GoalStatus.STATUS_SUCCEEDED and not action['error'], action
        error = math.hypot(target.pose.position.x-self.pose[0],target.pose.position.y-self.pose[1])
        yaw_error = abs(wrap(heading(target)-self.pose[3]))
        action.update(position_error_m=error, yaw_error_rad=yaw_error)
        assert error <= self.tracking.position_tolerance_m
        assert yaw_error <= self.tracking.heading_tolerance_rad
        return True

    def next_leg(self, leg):
        # Anchor execution to the verified stop, retaining the planner's
        # corner and the original route. Validate the resulting segment
        # against the same generation before dispatching its pivot.
        assert self.settled
        self.sample()
        assert self.planner.revalidate(self.leg)
        start = self.odom_sample.pose.pose.position
        end = leg.poses[-1].pose.position
        assert math.hypot(start.x-leg.poses[0].pose.position.x,
                          start.y-leg.poses[0].pose.position.y) <= self.tracking.position_tolerance_m
        yaw = math.atan2(end.y-start.y,end.x-start.x)
        path = deepcopy(leg)
        for index, pose in enumerate(path.poses):
            fraction = index/(len(path.poses)-1)
            pose.pose.position.x = start.x+(end.x-start.x)*fraction
            pose.pose.position.y = start.y+(end.y-start.y)*fraction
            pose.pose.orientation.z = math.sin(yaw/2)
            pose.pose.orientation.w = math.cos(yaw/2)
        path.poses[-1].pose.position = end
        return path

    def close(self):
        (self.folder/'actions.json').write_text(json.dumps(self.actions,indent=2))
        (self.folder/'samples.json').write_text(json.dumps(self.samples))
        if self.blocked_at:
            (self.folder/'blocked.json').write_text(json.dumps(dict(
                self.blocked_at, injection_ns=self.injected,
                detection_ms=(self.blocked_at['wall_ns']-self.injected)/1e6)))
        try:
            super().close()
        finally:
            self.planner = None


@pytest.mark.parametrize('inject',[False,True],ids=['rejoin','blocked'])
def test_detour_actions(tmp_path, inject):
    rig = DetourRig(tmp_path)
    try:
        rig.prepare()
        rig.injected = None
        for index, leg in enumerate(rig.legs):
            rig.leg = index
            rig.until(lambda:rig.matched() and rig.sink.current_map(),2)
            path = rig.next_leg(leg)
            assert rig.action('spin',path.poses[0])
            if not rig.action('track',path.poses[-1],path,inject=inject):
                assert inject and rig.blocked and index == 0
                assert rig.sink.active is None and rig.motion == (0.,0.)
                assert len(rig.actions) == 2
                assert rig.injected and rig.blocked_at['wall_ns'] >= rig.injected
                assert not any(e['event']=='accept' and e['wall_ns'] >= rig.blocked_at['wall_ns']
                               for e in rig.sink.events)
                assert not any((s['v'] or s['w']) and round(s['t']*1e9) >= rig.blocked_at['ros_ns']
                               for s in rig.samples)
                return
        assert not inject
        assert rig.action('spin',rig.rejoin)
        rig.sample()
        assert rig.planner.rejoined()
        assert all(a['status']==GoalStatus.STATUS_SUCCEEDED for a in rig.actions)
        (tmp_path/'rejoin.json').write_text(json.dumps(dict(
            rejoin_m=rig.plan['rejoin_m'], minimum_return_gap_m=rig.minimum_clearance,
            position_error_m=rig.actions[-1]['position_error_m'],
            yaw_error_rad=rig.actions[-1]['yaw_error_rad'], actions=len(rig.actions))))
        assert not rig.node.count_publishers('/rover/cmd_vel')
        assert not rig.node.count_publishers('/diff_drive_controller/cmd_vel')
    finally:
        rig.close()
