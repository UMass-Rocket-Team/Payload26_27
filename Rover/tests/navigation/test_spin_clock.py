"""F selector callbacks with controlled clocks and a disconnected output."""

from copy import deepcopy
from dataclasses import replace
from uuid import UUID

import pytest
import rclpy
from geometry_msgs.msg import Point
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.clock import ClockType
from rclpy.context import Context
from rclpy.parameter import Parameter
from rclpy.time import Time

from rover_map_bridge.msg import CheckedCommand, Snapshot
from rover_navigation.autonomous import Renewal
from rover_navigation.autonomous_ros import AutonomousNode
from test_authority import Fixture


MS = 1_000_000


@pytest.fixture
def spin(monkeypatch):
    context = Context()
    rclpy.init(context=context, domain_id=220)
    node = AutonomousNode(context=context, parameter_overrides=[Parameter('use_sim_time', value=True)],
                          cli_args=['--ros-args', '-r', '/rover/cmd_vel:=/test/spin_sink'])
    try:
        clock = Fixture(node.core)
        goal = UUID('082aa23c-8c14-40f0-a707-f5557779a113')
        clock.ros = clock.mono = 38_040 * MS
        monkeypatch.setattr(node, 'clocks', lambda: (clock.ros, clock.mono))
        output = []
        monkeypatch.setattr(node.output, 'publish', output.append)
        clock.select('spin')
        for _ in range(6):
            clock.step()
        stamp = Time(nanoseconds=clock.ros).to_msg()
        grid = Snapshot(epoch=1, generation=259, valid=True, width=600, height=600,
                        resolution=.02, origin_x=-6., origin_y=-6., base_frame='base_link',
                        cells=bytes(360000), update_stamp=stamp, observation_stamp=stamp)
        grid.padded_footprint = [Point(x=x, y=y) for x, y in
                                 [(-.12, -.08), (-.12, .08), (.12, .08), (.12, -.08)]]
        grid.pose.header.frame_id = 'odom'
        grid.pose.header.stamp = stamp
        grid.pose.pose.orientation.w = 1.
        node.health = {name: (clock.ros, clock.ros) for name in ('pipeline', 'costmap')}
        node.receipts = {name: clock.mono for name in node.health}
        node.raw(grid)
        node.applied(grid)
        assert node.policy.arm(goal, *node.clocks())
        clock.step()
        node.get_clock().set_ros_time_override(Time(nanoseconds=clock.ros, clock_type=ClockType.ROS_TIME))
        node.policy.feedback_history[clock.ros] = node.core.feedback
        grant = Renewal(node.policy.binding(goal), clock.ros, clock.mono)
        assert node.policy.renew(grant, *node.clocks())
        msg = CheckedCommand(epoch=1, generation=259, goal_id=list(goal.bytes), pose=grid.pose)
        msg.pose.header.stamp = Time(nanoseconds=clock.ros).to_msg()
        msg.command.header.frame_id = 'base_link'
        msg.command.header.stamp = Time(nanoseconds=clock.ros + 10 * MS).to_msg()
        msg.command.twist.angular.z = .3764225266990955
        yield node, clock, msg, output
    finally:
        node.destroy_node()
        context.shutdown()


def test_spin_one_clock_tick_ahead(spin):
    node, clock, msg, output = spin
    receipt = clock.mono
    node.checked('spin', msg)
    assert node.core.armed and not node.policy.fault, node.policy.fault
    assert not any(x.twist.angular.z for x in output)
    clock.ros += 10 * MS
    clock.mono += 10 * MS
    node.tick()
    node.tick()
    assert [x for x in output if x.twist.angular.z] == [msg.command]
    assert node.core.last_command == (38_400 * MS, receipt)


def test_hold_while_moving(spin):
    node, clock, msg, output = spin
    prior = deepcopy(msg)
    prior.command.header.stamp = Time(nanoseconds=clock.ros).to_msg()
    node.checked('spin', prior)
    node.checked('spin', msg)
    assert [x.twist.angular.z for x in output] == [prior.command.twist.angular.z, 0.]
    assert node.core.armed and node.policy.grant
    clock.ros += 10 * MS
    clock.mono += 10 * MS
    node.tick()
    assert output[-1] == msg.command


def test_new_grant_discards_waiting_command_without_rejecting_fresh_spin(spin):
    node, clock, msg, output = spin
    node.checked('spin', msg)
    clock.ros += 10 * MS
    clock.mono += 10 * MS
    assert node.policy.renew(Renewal(node.policy.grant.binding, *node.clocks()), *node.clocks())
    new = deepcopy(msg)
    new.command.twist.angular.z = -.25
    node.checked('spin', new)
    node.tick()
    assert [x for x in output if x.twist.angular.z] == [new.command]


def test_spin_wait_cannot_extend_authorization(spin):
    node, clock, msg, output = spin
    prior = deepcopy(msg)
    prior.command.header.stamp = Time(nanoseconds=clock.ros).to_msg()
    node.checked('spin', prior)
    assert node.policy.moving
    output.clear()
    clock.ros += 240 * MS
    clock.mono += 240 * MS
    msg.command.header.stamp = Time(nanoseconds=clock.ros + 10 * MS).to_msg()
    node.checked('spin', msg)
    assert node.core.armed
    clock.ros += 10 * MS
    clock.mono += 10 * MS
    node.tick()
    assert not node.core.armed
    assert not any(x.twist.angular.z for x in output)


@pytest.mark.parametrize('case', ['timeout', 'late_clock', 'rewind', 'lost_pose', 'blocked',
                                  'withdrawal', 'new_map', 'renewal', 'revoke', 'conflict'])
def test_spin_wait_never_releases_invalidated_command(spin, case):
    node, clock, msg, output = spin
    node.checked('spin', msg)
    assert node.core.armed and node.policy.grant
    clock.mono += 10 * MS
    if case == 'timeout':
        clock.mono += 10 * MS
    elif case == 'late_clock':
        clock.mono += 10 * MS
        clock.ros += 10 * MS
    elif case == 'rewind':
        clock.ros -= MS
    elif case == 'lost_pose':
        node.policy.feedback_history.clear()
    elif case == 'blocked':
        node.grid.cells = bytes([254]) * 360000
    elif case == 'withdrawal':
        node.applied(Snapshot())
    elif case == 'new_map':
        grid = deepcopy(node.grid)
        grid.generation += 1
        grid.update_stamp = Time(nanoseconds=clock.ros).to_msg()
        node.raw(grid)
        node.applied(grid)
    elif case == 'renewal':
        clock.ros += MS
        assert node.policy.renew(Renewal(node.policy.grant.binding, *node.clocks()), *node.clocks())
    elif case == 'revoke':
        request = SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg()
            for name, value in [('operation', 'revoke'), ('generation', node.core.generation),
                                ('stamp_ns', clock.ros)]])
        assert node.control(request, SetParametersAtomically.Response()).result.successful
    else:
        node.checked('spin', msg)
    node.tick()
    clock.ros += 10 * MS
    clock.mono += MS
    node.tick()
    assert not any(x.twist.angular.z for x in output)
    if case in ('timeout', 'late_clock', 'rewind', 'blocked', 'revoke', 'conflict'):
        assert not node.core.armed


def test_spin_deadline_during_swept_check(spin):
    node, clock, msg, output = spin
    node.checked('spin', msg)
    clock.ros += 10 * MS
    clock.mono += 10 * MS

    def slow_check(candidate):
        clock.mono += 10 * MS
        return True

    node.policy.snapshot = replace(node.policy.snapshot, swept_clear=slow_check)
    node.tick()
    assert not node.core.armed
    assert not any(x.twist.angular.z for x in output)


@pytest.mark.parametrize('case', ['larger_lead', 'zero', 'translation', 'invalid_frame', 'stale'])
def test_spin_wait_excludes_invalid_commands(spin, case):
    node, clock, msg, output = spin
    if case == 'larger_lead':
        msg.command.header.stamp = Time(nanoseconds=clock.ros + 10 * MS + 1).to_msg()
    elif case == 'zero':
        msg.command.twist.angular.z = 0.
    elif case == 'translation':
        msg.command.twist.linear.x = .1
    elif case == 'invalid_frame':
        msg.command.header.frame_id = 'odom'
    else:
        msg.command.header.stamp = Time(nanoseconds=clock.ros - 250 * MS).to_msg()
    node.checked('spin', msg)
    # A pre-arm stamp is dropped by the existing fence before the age check.
    assert node.core.armed == (case == 'stale')
    assert not node.policy.grant
    clock.ros += 10 * MS
    clock.mono += 10 * MS
    node.tick()
    assert not any(x.twist.angular.z for x in output)
