#!/usr/bin/env python3
"""Explicit D selector and trusted test-harness protocol, not a mission API."""

import json
import math
from pathlib import Path
import signal
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from rover_navigation.authority import AuthorityError, Command, CommandAuthority
from rover_navigation.reference import Evidence
from rover_navigation.reference_ros import load_config, rigid, stamp_ns


class SelectorNode(Node):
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
        self.core = CommandAuthority(reference, cnc['source_timeout_sec'])
        self.output = self.create_publisher(TwistStamped, '/rover/cmd_vel', 1)
        self.status_pub = self.create_publisher(String, '/navigation/authority_status', 10)
        self.inputs = []
        for source in ('manual', 'scripted', 'track', 'spin'):
            self.inputs.append(self.create_subscription(TwistStamped, '/navigation/input/' + source,
                lambda msg, source=source: self.receive(source, msg), 1))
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

    def zero(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.core.config.body_frame
        self.output.publish(msg)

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
        was_armed = self.core.armed
        try:
            stamp = stamp_ns(msg.header.stamp)
        except ValueError:
            stamp = 0
        v, w = msg.twist.linear, msg.twist.angular
        command = Command(stamp, msg.header.frame_id, (v.x, v.y, v.z), (w.x, w.y, w.z))
        if self.core.receive(source, command, *self.clocks()):
            self.output.publish(msg)  # original header and all fields; no timer replay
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
            response.result = SetParametersResult(successful=False, reason=str(exc))
        if not self.core.armed:
            self.zero()
        self.publish_status()
        return response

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
            self.core.observe(evidence, *self.clocks())
        if was_armed and not self.core.armed:
            self.zero()
        self.publish_status()


class AuthorityClient:
    """Asynchronous helper for the trusted D validation harness/action bridge."""
    def __init__(self, node):
        self.node = node
        self.client = node.create_client(SetParametersAtomically, '/navigation/authority')

    def request(self, operation, generation=None, **fields):
        values = dict(operation=operation)
        if operation != 'status':
            values.update(generation=generation, stamp_ns=self.node.get_clock().now().nanoseconds, **fields)
        return self.client.call_async(SetParametersAtomically.Request(parameters=[
            Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]))


def main():
    def stop(signum, frame):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, stop)
    node = SelectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.core.revoke('shutdown', time.monotonic_ns())
        if node.context.ok():
            node.zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
