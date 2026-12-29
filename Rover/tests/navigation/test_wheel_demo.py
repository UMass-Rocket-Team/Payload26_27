"""Disarmed wheel-demo contract and sequence checks."""
from copy import deepcopy
from types import SimpleNamespace

import pytest

from run_wheel_demo import Demo, RAW, RouteTracker, check_graph, feedback_checks
from score_wheel_demo import actions, stationary


@pytest.mark.parametrize('wall,ros', [(300_000_001, 10_000_000), (20_000_000, 300_000_001)])
def test_expired_queue_stops_relay(monkeypatch, wall, ros):
    cancelled = []
    monkeypatch.setattr('run_wheel_demo.time.monotonic_ns', lambda: 100 + wall)
    demo = SimpleNamespace(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100+ros))),
        relay_timer=SimpleNamespace(cancel=lambda: cancelled.append(True)),
        pending=[(b'old', [100, 100])])
    with pytest.raises(RuntimeError, match='expired wheel sample'):
        Demo.forward(demo)
    assert cancelled and len(demo.pending) == 1


@pytest.mark.parametrize('ack', [None, (106, 100), (100, 100), (90, 110), (90, 111)])
def test_delayed_sample_cannot_start_dwell(ack):
    tracker = RouteTracker(SimpleNamespace(config=SimpleNamespace(stationary_dwell_s=.2)),
                           None, SimpleNamespace(settle_timeout_s=3))
    tracker.phase = 'STOPPING'
    tracker.stop_ack = ack
    tracker._stationary_since = 100, 110
    later = SimpleNamespace(stamp_ns=200_000_100, receipt_ns=200_000_110)
    assert not tracker._settled(later)
    assert tracker._stationary_since is None
    tracker.stop_ack = 99, 109
    tracker._stationary_since = 100, 110
    assert tracker._settled(later)
    tracker._stop(0)
    assert tracker.stop_ack is None and tracker._stationary_since is None


def test_route_sequence():
    assert actions('route') == [('follow_path',0),('spin',0),('follow_path',1),('spin',1),
                                ('follow_path',2),('spin',2),('follow_path',3),('spin',3),('follow_path',4)]
    assert actions('lane1') == actions('lane2') == [('follow_path',0)]
    assert actions('left') == actions('right') == [('spin',0)]


@pytest.mark.parametrize('bad', ['missing', 'stamp', 'stale', 'future', 'duplicate','relay', 'gap'])
def test_feedback_rejection(bad):
    raw = [[t] for t in (10,20,30)]
    poses = [dict(ros_ns=t, matched_ros_ns=t, receipt_ns=t, ready_ns=t) for t, in raw]
    tf = deepcopy(raw)
    wire = [10,20,30]
    args = [raw, raw, wire, tf, poses, [0,0], [40,40]]
    assert feedback_checks(*args)['matched'] == 3
    if bad == 'missing':
        tf.pop()
    if bad == 'stamp':
        tf[1][0] += 1
    if bad == 'stale':
        poses[-1]['ready_ns'] += 300_000_001
    if bad == 'future':
        poses[1]['matched_ros_ns'] -= 1
    if bad == 'duplicate':
        tf.append(tf[-1])
    if bad == 'relay':
        wire.pop()
    if bad == 'gap':
        args[-1][1] += 300_000_001
    with pytest.raises(AssertionError):
        feedback_checks(*args)


def test_stationary_needs_real_samples():
    assert not stationary([])
    assert stationary([dict(linear=[.01,0,0], angular=[0,0,.03])])
    assert not stationary([dict(linear=[.01,.001,0], angular=[0,0,0])])


def test_exclusive_owners():
    names = {RAW:'diff_drive_controller','/tf':'diff_drive_controller',
        '/odom':'component_d_sim_harness','/clock':'rover_clock_bridge','/joint_states':'joint_state_broadcaster',
        '/rover/cmd_vel':'command_selector','/diff_drive_controller/cmd_vel':'command_gateway',
        '/navigation/input/track':'controller_server','/navigation/input/spin':'behavior_server'}
    graph = {k:[dict(name=v, gid=list(range(16)), reliability='RELIABLE')] for k,v in names.items()}
    graph.update({'/imu/data':[], '/lidar/points':[]})
    check_graph(graph)
    for name in graph:
        with pytest.raises(AssertionError):
            check_graph({**graph, name:[*graph[name],dict(name='other')]})
