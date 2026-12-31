#!/usr/bin/env python3
"""Opt-in F selector. Run in place of the D selector, with a trusted executive."""

import json
import math
from uuid import UUID

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import parameter_value_to_python

from rover_map_bridge.msg import CheckedCommand, Snapshot as Grid
from rover_navigation.authority import AuthorityError, Command
from rover_navigation.authority_ros import SelectorNode, main
from rover_navigation.autonomous import AutonomousSelector, Binding, Candidate, Renewal, Snapshot
from rover_navigation.corridor import clear_corridor
from rover_navigation.reference import planar_pose
from rover_navigation.reference_ros import rigid, stamp_ns


SPIN_LEAD_NS = 10_000_000
SPIN_WAIT_NS = 20_000_000


class AutonomousNode(SelectorNode):
    input_sources = ('manual', 'scripted')

    def __init__(self, **kwargs):
        self.policy = None
        super().__init__(**kwargs)
        if self.wait_timer is not None or self.core.budget > 250_000_000:
            raise ValueError('F requires the shared watchdog without experimental Track timing')
        self.policy = AutonomousSelector(self.core.config, self.publish_decision,
                                         timeout_s=self.core.budget / 1e9)
        self.core = self.policy.core
        self.grid = self.mirror = self.pending = None
        self.spin_wait = None
        self.last_key = (0, 0)
        self.health = {}
        self.receipts = {}
        self.timer.timer_period_ns = 10_000_000
        self.timer.reset()
        self.create_subscription(Grid, '/perception/map_snapshot', self.raw, 1)
        self.create_subscription(Grid, '/navigation/e0/applied', self.applied, 1)
        for name in ('pipeline', 'costmap'):
            self.create_subscription(DiagnosticArray, '/perception/' + name + '_status',
                                     lambda msg, name=name: self.diagnostic(name, msg), 1)
        for source in ('track', 'spin'):
            self.create_subscription(CheckedCommand, '/navigation/e0/' + source,
                                     lambda msg, source=source: self.checked(source, msg), 1)

    def observe_feedback(self, evidence):
        self.policy.observe_feedback(evidence, *self.clocks())

    def zero(self):
        # The gateway starts at zero. Stay silent until the first explicit
        # selection, including while late-joining clocks are synchronizing.
        if self.core.generation and self.get_clock().now().nanoseconds > 0:
            super().zero()

    def publish_decision(self, mono, command):
        if any(command.linear + command.angular):
            self.output.publish(self.pending.command)
        else:
            self.zero()

    def raw(self, grid):
        ros, mono = self.clocks()
        self.spin_wait = None
        self.policy.withdraw(ros, mono)
        self.grid = None
        key = grid.epoch, grid.generation
        if key <= self.last_key or (self.last_key[0] and grid.epoch != self.last_key[0]):
            self.policy.fail('map epoch or generation conflict', ros, mono)
            return
        self.last_key = key
        if grid.valid:
            self.grid = grid
            self.receipts['grid'] = mono
        self.refresh()

    def applied(self, grid):
        self.mirror = grid if grid.valid else None
        self.receipts['mirror'] = self.clocks()[1]
        self.refresh()

    def diagnostic(self, name, msg):
        self.health.pop(name, None)
        for status in msg.status:
            if status.name != 'perception/' + name or status.level != DiagnosticStatus.OK:
                continue
            values = {item.key: item.value for item in status.values}
            if values.get('state') != 'HEALTHY':
                continue
            try:
                field = 'last_valid_stamp_ns' if name == 'pipeline' else 'last_observation_stamp_ns'
                self.health[name] = (stamp_ns(msg.header.stamp), int(values[field]))
                self.receipts[name] = self.clocks()[1]
            except (KeyError, ValueError):
                pass
        self.refresh()

    def current_map(self, ros, mono):
        grid = self.grid
        if (grid is None or grid != self.mirror or len(self.health) != 2
                or grid.width != 600 or grid.height != 600 or grid.resolution != .02
                or len(grid.cells) != 360000 or grid.base_frame != self.core.config.body_frame
                or grid.pose.header.frame_id != self.core.config.odom_frame
                or len(grid.padded_footprint) < 3
                or not all(math.isfinite(x) for x in (grid.origin_x, grid.origin_y))
                or any(not math.isfinite(p.x) or not math.isfinite(p.y) or p.z != 0.
                       for p in grid.padded_footprint)):
            return False
        if any(not 0 <= mono-t <= 300_000_000 for t in self.receipts.values()):
            return False
        try:
            pose = grid.pose.pose
            planar_pose(rigid(pose.position, pose.orientation), self.core.config)
            times = [stamp_ns(grid.update_stamp), stamp_ns(grid.observation_stamp),
                     stamp_ns(grid.pose.header.stamp), *self.health['costmap'], *self.health['pipeline']]
        except ValueError:
            return False
        return all(t > 0 and 0 <= ros-t <= 300_000_000 for t in times)

    def refresh(self):
        ros, mono = self.clocks()
        self.policy.tick(ros, mono)
        if not self.current_map(ros, mono):
            self.policy.withdraw(ros, mono)
            return False
        if self.policy.snapshot is None or self.policy.snapshot.key != self.last_key:
            grid = self.grid
            snapshot = Snapshot(*self.last_key, stamp_ns(grid.update_stamp), self.receipts['grid'],
                                True, True, grid.generation, None, self.swept)
            self.policy.update_map(snapshot, ros, mono)
        return True

    def tick(self):
        if self.policy is None:
            return super().tick()
        self.refresh()
        if self.spin_wait is not None:
            msg, grant, receipt = self.spin_wait
            ros, mono = self.clocks()
            if self.policy.grant is not grant or not self.core.armed:
                self.spin_wait = None
            elif mono - receipt >= SPIN_WAIT_NS or not self.get_clock().ros_time_is_active:
                self.spin_wait = None
                self.policy.fail('spin clock confirmation expired', ros, mono)
            elif ros >= stamp_ns(msg.command.header.stamp):
                self.spin_wait = None
                self.checked('spin', msg, receipt=receipt)
        if not self.core.armed:
            self.zero()
        self.publish_status()

    def swept(self, candidate):
        msg = self.pending
        return clear_corridor(self.grid, msg.pose.pose, msg.command.twist)

    def checked(self, source, msg, *, receipt=None):
        received = self.clocks()[1]
        if source != self.core.source or not self.core.armed or not self.refresh():
            return
        goal = UUID(bytes=bytes(msg.goal_id))
        if not goal.int:
            self.policy.withdraw(*self.clocks())
            return
        binding = Binding(self.core.generation, source, goal, (msg.epoch, msg.generation))
        if not self.policy.grant or binding != self.policy.grant.binding:
            return
        if self.spin_wait is not None and self.spin_wait[1] is self.policy.grant:
            self.spin_wait = None
            self.policy.fail('conflicting selected command during spin clock wait', *self.clocks())
            return
        self.spin_wait = None
        try:
            header, twist = msg.command.header, msg.command.twist
            pose = msg.pose.pose
            if msg.pose.header.frame_id != self.core.config.odom_frame:
                raise AuthorityError('unexpected candidate frame')
            command = Command(stamp_ns(header.stamp), header.frame_id,
                              (twist.linear.x, twist.linear.y, twist.linear.z),
                              (twist.angular.x, twist.angular.y, twist.angular.z))
            if not (0 <= twist.linear.x <= .30 and abs(twist.angular.z) <= .75):
                raise AuthorityError('outside gateway envelope')
            candidate = Candidate(binding, planar_pose(rigid(pose.position, pose.orientation), self.core.config),
                                  stamp_ns(msg.pose.header.stamp), command)
            ros, mono = self.clocks()
            # A Spin publication can arrive one simulated clock tick before
            # /clock. Hold only an eligible pivot under its original grant.
            if (receipt is None and source == 'spin' and self.get_clock().ros_time_is_active
                    and 0 < command.stamp_ns - ros <= SPIN_LEAD_NS
                    and command.frame == self.core.config.body_frame
                    and twist.angular.z and not any(command.linear + command.angular[:2])):
                self.spin_wait = msg, self.policy.grant, received
                if self.policy.moving:
                    self.policy.hold(ros, mono)
                return
            self.pending = msg

            def recheck():
                now = self.clocks()
                if receipt is not None and now[1] - receipt >= SPIN_WAIT_NS:
                    self.policy.fail('spin clock confirmation expired', *now)
                return now

            if not self.policy.receive(candidate, ros, mono, recheck=recheck, receipt=receipt):
                self.policy.withdraw(*self.clocks())
        except ValueError as exc:
            self.policy.fail(str(exc), *self.clocks())
        finally:
            self.pending = None

    def control(self, request, response):
        self.policy.tick(*self.clocks())
        try:
            values = {p.name: parameter_value_to_python(p.value) for p in request.parameters}
            if len(values) != len(request.parameters):
                raise AuthorityError('duplicate protocol field')
            op = values.get('operation')
            auto = self.core.source in ('track', 'spin')
            if op == 'bind' or (auto and op == 'heartbeat'):
                raise AuthorityError('autonomy requires a goal-bound renewal')
            if op == 'renew' or (auto and op == 'arm'):
                self.authorize(values)
                response.result = SetParametersResult(successful=True, reason=json.dumps(self.core.status()))
            else:
                super().control(request, response)
            if response.result.successful:
                if op in ('select', 'terminal', 'revoke'):
                    self.spin_wait = None
                    self.policy.withdraw(*self.clocks())
                    self.policy.last_renewal = None
                status = json.loads(response.result.reason)
                status.update(map_key=self.last_key, map_ready=self.current_map(*self.clocks()),
                              fault=self.policy.fault)
                response.result.reason = json.dumps(status)
        except (KeyError, TypeError, ValueError) as exc:
            response.result = SetParametersResult(successful=False, reason=str(exc))
        return response

    def authorize(self, values):
        op = values['operation']
        fields = {'operation', 'generation', 'stamp_ns', 'action', 'epoch', 'map_generation'}
        if op == 'renew':
            fields.add('issued_ns')
        if set(values) != fields:
            raise AuthorityError('invalid F authorization fields')
        self.core._generation(values['generation'])
        stamp = values['stamp_ns']
        ros, mono = self.clocks()
        if type(stamp) is not int or not 0 < stamp <= ros or ros - stamp >= self.core.budget:
            raise AuthorityError('expired or future request')
        if not self.refresh() or (values['epoch'], values['map_generation']) != self.last_key:
            raise AuthorityError('map mismatch')
        ros, mono = self.clocks()
        if not isinstance(values['action'], str):
            raise AuthorityError('action UUID required')
        goal = UUID(values['action'])
        if op == 'arm':
            accepted = self.policy.arm(goal, ros, mono)
        else:
            issued = values['issued_ns']
            if type(issued) is not int:
                raise AuthorityError('invalid issue time')
            accepted = self.policy.renew(Renewal(self.policy.binding(goal), stamp, issued), ros, mono)
        if not accepted:
            raise AuthorityError('authorization refused')


if __name__ == '__main__':
    main(AutonomousNode)
