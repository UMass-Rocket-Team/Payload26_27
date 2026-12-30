#!/usr/bin/env python3
"""Explicit D selector and trusted test-harness protocol, not a mission API."""

import json
import math
import hashlib
import os
from pathlib import Path
import signal
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.clock import Clock, ClockChange, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from rover_navigation.authority import AuthorityError, Command, CommandAuthority
from rover_navigation import authority
from rover_navigation.reference import Evidence
from rover_navigation.reference_ros import load_config, rigid, stamp_ns


class PrototypeExecutor(SingleThreadedExecutor):
    """Give an already queued Jazzy /clock update priority over a track take."""

    def __init__(self, selector):
        super().__init__(context=selector.context)
        self.selector = selector

    def _take_subscription(self, sub):
        # A wait set is a snapshot. A tick can arrive after wait() returned.
        # Use the same depth-one subscription and TimeSource callback as Jazzy.
        # One nonblocking take, before taking the command. No polling, second
        # clock or parallel callbacks.
        node = self.selector
        if sub is node.track_input and node.core.pending_track is None:
            clock = node._time_source._clock_sub
            if clock is not None:
                with clock.handle:
                    sample = clock.handle.take_message(clock.msg_type, clock.raw)
                if sample is not None:
                    before = node.get_clock().now().nanoseconds
                    clock.callback(sample[0])
                    after = node.get_clock().now().nanoseconds
                    node.record('priority_clock', before_ns=before, ros_ns=after)
                    if after < before:
                        node.core.revoke('clock rewind', time.monotonic_ns())
                        node.zero()
        execute = super()._take_subscription(sub)
        pending = node.core.pending_track
        if execute is None or pending is None or sub is not node._time_source._clock_sub:
            return execute

        async def apply_and_confirm():
            # TimeSource has released the clock lock when its callback returns.
            # Avoid another wait-set round trip. The normal confirmation checks
            # the slot, clock, authority and deadline again before publishing.
            await execute()
            if node.notified is pending:
                node.record('inline_confirm', receipt=pending.receipt)
                node.confirm()

        return apply_and_confirm


class SelectorNode(Node):
    input_sources = ('manual', 'scripted', 'track', 'spin')

    def __init__(self, **kwargs):
        super().__init__('command_selector', **kwargs)
        navigation = Path(get_package_share_directory('rover_navigation'))
        control = Path(get_package_share_directory('rover_control'))
        reference = load_config(self.declare_parameter(
            'reference_config', str(navigation / 'config/reference.yaml')).value)
        cnc = yaml.safe_load(Path(self.declare_parameter(
            'cnc_config', str(control / 'config/cnc.yaml')).value).read_text())['command_gateway']['ros__parameters']
        if reference.body_frame != cnc['body_frame']:
            raise ValueError('selector and shared gateway body frames differ')
        wait = self.declare_parameter('experimental_track_clock_wait', False).value
        two = self.declare_parameter('experimental_two_tick_wait', False).value
        self.prototype_executor = two
        if wait and not self.get_parameter('use_sim_time').value:
            raise ValueError('track clock wait requires simulation time')
        self.core = CommandAuthority(reference, cnc['source_timeout_sec'], track_clock_wait=wait,
                                     two_tick_wait=two)
        self.trace = []
        self.wait_timer = None
        self.notified = self.invalidated = None
        if wait:
            # All callbacks use the node's default mutually exclusive group.
            self.wait_timer = self.create_timer(.002, self.expire,
                clock=Clock(clock_type=ClockType.STEADY_TIME), autostart=False)
            self.wake = self.create_guard_condition(self.confirm)
            self.jump = self.get_clock().create_jump_callback(JumpThreshold(
                min_forward=Duration(nanoseconds=1), min_backward=Duration(nanoseconds=-1)),
                post_callback=self.clock_applied)
            self.trace_root = os.environ.get('D_SELECTOR_TIMING_ROOT')
            if self.trace_root:
                files = [Path(__file__).resolve(), Path(authority.__file__).resolve()]
                identity = dict(pid=os.getpid(), enabled=wait, two_tick_wait=two,
                    files={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
                with (Path(self.trace_root)/'selector-identity.json').open('x') as f:
                    json.dump(identity, f, indent=2)
        self.output = self.create_publisher(TwistStamped, '/rover/cmd_vel', 1)
        self.status_pub = self.create_publisher(String, '/navigation/authority_status', 10)
        self.inputs = []
        for source in self.input_sources:
            self.inputs.append(self.create_subscription(TwistStamped, '/navigation/input/' + source,
                lambda msg, source=source: self.receive(source, msg), 1))
            if source == 'track':
                self.track_input = self.inputs[-1]
        self.create_service(SetParametersAtomically, '/navigation/authority', self.control)
        self.odoms, self.transforms = {}, {}
        self.create_subscription(Odometry, '/odom', self.odometry, 50)
        self.create_subscription(TFMessage, '/tf', self.transforms_received, 100)
        self.timer = self.create_timer(1.0 / cnc['publish_rate_hz'], self.tick,
                                      clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.last_status = None
        self.tick()

    def clocks(self):
        return self.get_clock().now().nanoseconds, time.monotonic_ns()

    def record(self, event, **fields):
        if self.wait_timer is not None:
            self.trace.append(dict(event=event, steady_ns=time.monotonic_ns(), **fields))

    def clock_applied(self, jump):
        # Jazzy holds the clock during the hook. Read now() only after returning.
        pending = self.core.pending_track
        if pending is None:
            if self.trace_root:
                # Observe dispatch even when a future command was rejected
                # outright. No second clock read, wakeup or authority change.
                self.record('clock_delta', delta_ns=jump.delta.nanoseconds)
            return
        if jump.delta.nanoseconds < 0 or jump.clock_change != ClockChange.ROS_TIME_NO_CHANGE:
            self.invalidated = pending
        self.record('clock_applied', delta_ns=jump.delta.nanoseconds, receipt=pending.receipt)
        self.notified = pending
        self.wake.trigger()

    def schedule_expiry(self, pending):
        self.wait_timer.timer_period_ns = max(1, pending.deadline - time.monotonic_ns())
        self.wait_timer.reset()

    def expire(self):
        dispatched = time.monotonic_ns()
        self.wait_timer.cancel()
        pending = self.core.pending_track
        if pending is None:
            return
        self.record('timer_dispatch', dispatch_ns=dispatched, deadline=pending.deadline)
        ros, mono = self.clocks()
        self.core.tick(ros, mono)
        if self.core.pending_track is pending:
            self.schedule_expiry(pending)
        else:
            self.zero()
            self.publish_status()

    def confirm(self):
        pending, self.notified = self.notified, None
        if pending is None or pending is not self.core.pending_track:
            return
        ros, mono = self.clocks()
        if pending is self.invalidated or not self.get_clock().ros_time_is_active:
            self.core.revoke('clock reset during track wait', mono)
        elif self.core.confirm(pending, ros, mono):
            # Validation itself can be preempted. Never publish on a late decision.
            decision = time.monotonic_ns()
            if decision < pending.deadline:
                self.output.publish(pending.message)
                self.record('release', receipt=pending.receipt, ros_ns=ros,
                            decision_ns=decision, stamp_ns=pending.command.stamp_ns)
                self.wait_timer.cancel()
                self.publish_status()
                return
            self.core.revoke('track clock confirmation expired', decision)
        if not self.core.armed:
            self.zero()
            self.publish_status()

    def zero(self):
        if self.wait_timer is not None:
            self.record('stop_decision', reason=self.core.reason)
            self.wait_timer.cancel()
            self.notified = self.invalidated = None
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.core.config.body_frame
        start = time.monotonic_ns()
        self.output.publish(msg)
        self.record('zero', reason=self.core.reason, publish_ns=start)

    def publish_status(self):
        value = json.dumps(self.core.status(), sort_keys=True)
        if value != self.last_status:
            self.status_pub.publish(String(data=value))
            self.get_logger().info(value)
            self.last_status = value

    def tick(self):
        self.core.tick(*self.clocks())
        if not self.core.armed:
            self.zero()
        self.publish_status()

    def receive(self, source, msg):
        receipt = time.monotonic_ns()
        was_armed = self.core.armed
        try:
            stamp = stamp_ns(msg.header.stamp)
        except ValueError:
            stamp = 0
        v, w = msg.twist.linear, msg.twist.angular
        command = Command(stamp, msg.header.frame_id, (v.x, v.y, v.z), (w.x, w.y, w.z))
        ros, mono = self.clocks()
        previous = self.core.pending_track
        if self.wait_timer is not None:
            mono = receipt
            self.record('receipt', source=source, stamp_ns=stamp, ros_ns=ros, receipt=receipt)
            if not self.get_clock().ros_time_is_active:
                self.core.revoke('invalid simulation clock', mono)
        if self.core.receive(source, command, ros, mono, message=msg):
            self.output.publish(msg)  # original header and all fields; no timer replay
            self.record('forward', receipt=receipt, stamp_ns=stamp, ros_ns=ros)
        elif previous is None and self.core.pending_track is not None:
            pending = self.core.pending_track
            self.record('pending', receipt=receipt, deadline=pending.deadline)
            self.schedule_expiry(pending)
        elif was_armed and not self.core.armed:
            self.zero()
        self.publish_status()

    def control(self, request, response):
        ros, mono = self.clocks()
        self.core.tick(ros, mono)
        try:
            values = {p.name: parameter_value_to_python(p.value) for p in request.parameters}
            if len(values) != len(request.parameters):
                raise AuthorityError('duplicate protocol field')
            operation = values.pop('operation')
            fields = {'status': set(), 'select': {'stamp_ns', 'generation', 'source'},
                      'arm': {'stamp_ns', 'generation'}, 'bind': {'stamp_ns', 'generation', 'action'},
                      'terminal': {'stamp_ns', 'generation', 'action'},
                      'heartbeat': {'stamp_ns', 'generation'}, 'revoke': {'stamp_ns', 'generation'}}
            if operation not in fields or set(values) != fields[operation]:
                raise AuthorityError('unknown operation or unexpected/missing protocol field')
            if operation == 'status':
                if values:
                    raise AuthorityError('unexpected status field')
            else:
                stamp = values.pop('stamp_ns')
                if type(stamp) is not int or not 0 < stamp <= ros or ros - stamp >= self.core.budget:
                    raise AuthorityError('expired or future control request')
                generation = values.pop('generation')
                if type(generation) is not int:
                    raise AuthorityError('integer generation required')
                if operation == 'select':
                    self.core.select(values.pop('source'), generation, ros, mono)
                elif operation == 'arm':
                    self.core.arm(generation, ros, mono)
                elif operation == 'bind':
                    self.core._generation(generation)
                    self.core.bind_action(generation, values.pop('action'))
                elif operation == 'terminal':
                    self.core.terminal(generation, values.pop('action'), mono)
                elif operation == 'heartbeat':
                    self.core.heartbeat(generation, ros, mono)
                elif operation == 'revoke':
                    self.core._generation(generation)
                    self.core.revoke('explicit revoke', mono)
                else:
                    raise AuthorityError('unknown protocol operation')
                if values:
                    raise AuthorityError('unexpected protocol field')
            response.result = SetParametersResult(successful=True, reason=json.dumps(self.core.status()))
        except (ValueError, KeyError, TypeError) as exc:
            if self.core.pending_track is not None:
                self.core.revoke('invalid control during track wait', mono)
            response.result = SetParametersResult(successful=False, reason=str(exc))
        if not self.core.armed:
            self.zero()
        self.publish_status()
        return response

    def destroy_node(self):
        if self.wait_timer is not None:
            self.jump.unregister()
            self.wait_timer.cancel()
            if self.core.pending_track is not None:
                self.core.revoke('shutdown', time.monotonic_ns())
                if self.context.ok():
                    self.zero()
            if self.trace_root:
                with (Path(self.trace_root)/'selector-timing.json').open('x') as f:
                    json.dump(self.trace, f)
        return super().destroy_node()

    def odometry(self, msg):
        try:
            key = stamp_ns(msg.header.stamp)
            self.odoms[key] = msg, time.monotonic_ns()
            self.match(key)
            while len(self.odoms) > 100:
                self.odoms.pop(next(iter(self.odoms)))
        except ValueError as exc:
            self.core.revoke('invalid odometry stamp: ' + str(exc), time.monotonic_ns())
            self.zero()

    def transforms_received(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) != (self.core.config.odom_frame, self.core.config.body_frame):
                continue
            try:
                key = stamp_ns(tf.header.stamp)
                self.transforms[key] = tf
                self.match(key)
                while len(self.transforms) > 100:
                    self.transforms.pop(next(iter(self.transforms)))
            except ValueError as exc:
                self.core.revoke('invalid TF stamp: ' + str(exc), time.monotonic_ns())
                self.zero()

    def match(self, key):
        if key not in self.odoms or key not in self.transforms:
            return
        odom, receipt = self.odoms.pop(key)
        tf = self.transforms.pop(key)
        v, w = odom.twist.twist.linear, odom.twist.twist.angular
        evidence = Evidence(key, receipt, 'canonical-process-epoch', odom.header.frame_id, odom.child_frame_id,
                            rigid(odom.pose.pose.position, odom.pose.pose.orientation),
                            (v.x, v.y, v.z), (w.x, w.y, w.z), key, tf.header.frame_id,
                            tf.child_frame_id, rigid(tf.transform.translation, tf.transform.rotation))
        was_armed = self.core.armed
        if not all(math.isfinite(x) for x in (*odom.pose.covariance, *odom.twist.covariance)):
            self.core.revoke('nonfinite odometry covariance', time.monotonic_ns())
        else:
            self.observe_feedback(evidence)
        if was_armed and not self.core.armed:
            self.zero()
        self.publish_status()

    def observe_feedback(self, evidence):
        self.core.observe(evidence, *self.clocks())


class AuthorityClient:
    """Asynchronous helper for the trusted D validation harness/action bridge."""
    def __init__(self, node):
        self.node = node
        self.client = node.create_client(SetParametersAtomically, '/navigation/authority')

    def request(self, operation, generation=None, *, stamp_ns=None, **fields):
        values = dict(operation=operation)
        if operation != 'status':
            stamp = self.node.get_clock().now().nanoseconds if stamp_ns is None else stamp_ns
            values.update(generation=generation, stamp_ns=stamp, **fields)
        return self.client.call_async(SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]))


def main(selector_type=SelectorNode):
    def stop(signum, frame):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, stop)
    node = selector_type()
    executor = PrototypeExecutor(node) if node.prototype_executor else None
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.core.revoke('shutdown', time.monotonic_ns())
        if node.context.ok():
            node.zero()
        if executor is not None:
            executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
