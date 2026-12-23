"""Actual Jazzy selector node/protocol tests; no gateway or simulated motion."""

import json
import time

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically

from rover_navigation.authority_ros import SelectorNode


@pytest.fixture
def selector():
    context = Context()
    rclpy.init(context=context, domain_id=220)
    node = SelectorNode(context=context)
    client_node = rclpy.create_node('d_protocol_test', context=context)
    client = client_node.create_client(SetParametersAtomically, '/navigation/authority')
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(client_node)
    yield node, client_node, client, executor
    executor.shutdown()
    client_node.destroy_node()
    node.destroy_node()
    context.shutdown()


def call(fixture, **values):
    node, client_node, client, executor = fixture
    deadline = time.monotonic()+3
    while not client.service_is_ready() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=.01)
    assert client.service_is_ready()
    request = SetParametersAtomically.Request(parameters=[
        Parameter(name, value=value).to_parameter_msg() for name,value in values.items()])
    future = client.call_async(request)
    while not future.done() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=.01)
    assert future.done()
    return future.result().result


def test_actual_protocol_defaults_and_select(selector):
    response = call(selector, operation='status')
    assert response.successful
    assert json.loads(response.reason)['armed'] is False
    node = selector[0]
    response = call(selector, operation='select', generation=0, source='manual',
                    stamp_ns=node.get_clock().now().nanoseconds)
    assert response.successful
    assert node.core.source == 'manual'
    assert not node.core.armed


@pytest.mark.parametrize('change', [
    {'extra': 'invalid'}, {'operation': 'unknown'}, {'generation': True},
    {'generation': 42}, {'stamp_ns': 0}, {'stamp_ns': 1}, {'stamp_ns': 2**62},
    {'source': 'unknown'},
])
def test_invalid_protocol_has_no_partial_side_effect(selector, change):
    node = selector[0]
    values = dict(operation='select', generation=0, source='manual',
                  stamp_ns=node.get_clock().now().nanoseconds)
    values.update(change)
    response = call(selector, **values)
    assert not response.successful
    assert node.core.source == 'disarmed'
    assert node.core.generation == 0
    assert not node.core.armed


def test_terminal_cannot_forge_acknowledgment(selector):
    node = selector[0]
    response = call(selector, operation='terminal', generation=1, action='unobserved-goal',
                    stamp_ns=node.get_clock().now().nanoseconds)
    assert not response.successful
    assert not node.core.armed
