"""C guard/action ordering tests, independent of ROS or physical motion."""

from dataclasses import replace
import math
from pathlib import Path

import pytest

from rover_navigation.reference import Evidence, ReferenceError, RigidPose
from rover_navigation.route import bind_route, generate_route
from rover_navigation.tracking import SegmentTracker, load_tracking_config


ROOT = Path(__file__).resolve().parents[2]


def observe(tracker, t, x=0., y=0., yaw=0., v=0., w=0.):
    pose = RigidPose((x, y, 0.), (0., 0., math.sin(yaw/2), math.cos(yaw/2)))
    sample = Evidence(t, t, 'route-test-localization', 'odom', 'base_link', pose,
                      (v, 0., 0.), (0., 0., w), t, 'odom', 'base_link', pose)
    tracker.observe(sample, ros_ns=t, monotonic_ns=t)


@pytest.fixture
def prepared(route_config, make_session):
    def make(lanes=2, prototype=False):
        session, _, clocks = make_session(0, 0, 0)
        p = replace(route_config.parameters, lane_length_m=0.2, lane_count=lanes, lane_spacing_m=0.1)
        bound = bind_route(session, generate_route('unit-tracking', p, route_config.limits), **clocks)
        tracker = SegmentTracker(session, bound, load_tracking_config(ROOT / 'config/navigation/tracking.yaml'),
                                 prototype_final_stop=prototype)
        for t in (20_300_000_000, 20_400_000_000, 20_500_000_000):
            observe(tracker, t)
        return tracker, t
    return make


@pytest.mark.parametrize('case', ['pass','default','no_ack','fault','cancel','excursion','angular',
                                  'pose','timeout','failed','late_action','no_feedback','pre_ack'])
def test_prototype_stop(prepared, case):
    tracker, t = prepared(1, case != 'default')
    tracker.begin(ros_ns=t, monotonic_ns=t)
    token = tracker.active_token
    if case == 'cancel':
        tracker.cancel(monotonic_ns=t)
    tracker.action_terminal(token, case != 'failed', monotonic_ns=(
        tracker._deadline+1 if case == 'late_action' else t))
    if case != 'no_ack':
        tracker.acknowledge_stop(t+100_000_000 if case == 'pre_ack' else t, t)
    if case == 'fault':
        tracker.fault('lost', t)
    if case in ('timeout','no_feedback'):
        tracker.tick(ros_ns=t, monotonic_ns=t+3_000_000_001)
    if case != 'no_feedback':
        for i, speed in enumerate((.010297, .013837, .015), 1):
            observe(tracker, t+i*100_000_000, x=.1 if case == 'pose' else .2,
                    v=.015001 if case == 'excursion' and i == 2 else speed,
                    w=.031 if case == 'angular' and i == 2 else 0.)
    assert (tracker.phase == 'COMPLETE') == (case == 'pass')
    assert bool(tracker.accepted_dwell) == (case == 'pass')


@pytest.mark.parametrize('event', ['cancel', 'abort', 'missing_feedback', 'authority_loss'])
def test_stationary_inside_goal_does_not_complete_active_track(prepared, event):
    tracker, t = prepared(1, True)
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    t = settle(tracker, t, .2)
    assert tracker.phase == 'TRACK' and tracker.active_token == request.token
    assert not tracker.take_requests() and tracker.accepted_dwell is None
    if event == 'cancel':
        tracker.cancel(monotonic_ns=t)
    elif event == 'abort':
        tracker.action_terminal(request.token, False, monotonic_ns=t)
    elif event == 'missing_feedback':
        tracker.tick(ros_ns=t+300_000_001, monotonic_ns=t+300_000_001)
    else:
        tracker.fault('authority lost', t)
    assert tracker.phase == ('CANCELLING' if event == 'cancel' else 'FAULT')
    assert any(r.kind == 'stop' for r in tracker.take_requests())
    assert tracker.accepted_dwell is None


def test_prototype_scope(prepared):
    with pytest.raises(ValueError, match='single lane'):
        prepared(2, True)
    tracker, t = prepared(1, True)
    observe(tracker, t+1, v=.011)
    with pytest.raises(ReferenceError, match='stationary'):
        tracker.begin(ros_ns=t+1, monotonic_ns=t+1)


def settle(tracker, t, x, y=0., yaw=0.):
    for dt in (100_000_000, 200_000_000, 300_000_000):
        observe(tracker, t + dt, x=x, y=y, yaw=yaw)
    return t + 300_000_000


def test_explicit_begin_and_initial_stationary_guard(prepared):
    tracker, t = prepared()
    assert tracker.phase == 'IDLE' and tracker.take_requests() == ()
    observe(tracker, t + 1, v=0.02)
    with pytest.raises(ReferenceError, match='stationary'):
        tracker.begin(ros_ns=t+1, monotonic_ns=t+1)
    t = settle(tracker, t+1, 0.)
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    assert request.kind == 'follow_path'
    assert request.timeout_s == pytest.approx(2*0.2/0.15 + 5)
    with pytest.raises(ReferenceError, match='explicit begin'):
        tracker.begin(ros_ns=t, monotonic_ns=t)


def test_track_stop_ack_dwell_actual_spin_angle_and_settle(prepared):
    tracker, t = prepared()
    tracker.begin(ros_ns=t, monotonic_ns=t)
    track, = tracker.take_requests()
    tracker.action_terminal(track.token, True, monotonic_ns=t)
    assert [r.kind for r in tracker.take_requests()] == ['stop']
    assert tracker.phase == 'STOPPING'
    observe(tracker, t+100_000_000, x=0.2, yaw=0.03, v=0.02)
    observe(tracker, t+200_000_000, x=0.2, yaw=0.03)
    observe(tracker, t+300_000_000, x=0.2, yaw=0.03)
    assert tracker.take_requests() == ()  # action result and 0.1 s rest do not authorize Spin
    t += 400_000_000
    observe(tracker, t, x=0.2, yaw=0.03)
    spin, = tracker.take_requests()
    assert spin.kind == 'spin' and tracker.phase == 'SPIN'
    assert spin.angle_rad == pytest.approx(math.pi/2 - 0.03)
    assert spin.angle_rad != math.pi/2
    tracker.action_terminal(track.token, True, monotonic_ns=t)  # late previous result
    assert tracker.active_token == spin.token and tracker.phase == 'SPIN'
    tracker.action_terminal(spin.token, True, monotonic_ns=t)
    assert [r.kind for r in tracker.take_requests()] == ['stop']
    t = settle(tracker, t, 0.2, yaw=math.pi/2)
    next_track, = tracker.take_requests()
    assert next_track.kind == 'follow_path' and next_track.segment_index == 1
    assert tracker.phase == 'TRACK'


@pytest.mark.parametrize('x,yaw', [(0.10, 0.), (0.2, 0.10)])
def test_successful_action_cannot_bypass_endpoint_or_heading(prepared, x, yaw):
    tracker, t = prepared(1)
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    tracker.action_terminal(request.token, True, monotonic_ns=t)
    tracker.take_requests()
    settle(tracker, t, x, yaw=yaw)
    assert tracker.phase == 'FAULT'
    assert 'outside tolerance' in tracker.reason
    assert not any(r.kind in ('spin', 'follow_path') for r in tracker.take_requests())


def test_complete_only_after_final_pose_and_new_stop_dwell(prepared):
    tracker, t = prepared(1)
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    tracker.action_terminal(request.token, True, monotonic_ns=t)
    assert tracker.phase == 'STOPPING' and not tracker.stop_verified
    settle(tracker, t, 0.2)
    assert tracker.phase == 'COMPLETE' and tracker.stop_verified
    assert [r.kind for r in tracker.take_requests()] == ['stop']


def test_cancel_waits_for_terminal_ack_then_stopped_feedback(prepared):
    tracker, t = prepared()
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    tracker.cancel(monotonic_ns=t)
    assert tracker.phase == 'CANCELLING'
    assert [r.kind for r in tracker.take_requests()] == ['cancel', 'stop']
    t = settle(tracker, t, 0.)
    assert tracker.phase == 'CANCELLING' and not tracker.stop_verified
    tracker.action_terminal(request.token, False, monotonic_ns=t)
    assert tracker.phase == 'STOPPING'
    settle(tracker, t, 0.)
    assert tracker.phase == 'CANCELLED' and tracker.stop_verified
    assert not any(r.kind in ('spin', 'follow_path') for r in tracker.take_requests())


def test_cancel_during_settle_never_starts_pivot(prepared):
    tracker, t = prepared()
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    tracker.action_terminal(request.token, True, monotonic_ns=t)
    tracker.cancel(monotonic_ns=t)
    settle(tracker, t, 0.2)
    assert tracker.phase == 'CANCELLED'
    assert not any(r.kind == 'spin' for r in tracker.take_requests())


@pytest.mark.parametrize('kind', ['stale', 'rewind', 'action_failure'])
def test_faults_cancel_and_inhibit_without_false_completion(prepared, kind):
    tracker, t = prepared()
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    if kind == 'stale':
        tracker.tick(ros_ns=t+300_000_001, monotonic_ns=t+300_000_001)
    elif kind == 'rewind':
        observe(tracker, t-1)
    else:
        tracker.action_terminal(request.token, False, monotonic_ns=t)
    assert tracker.phase == 'FAULT' and tracker.reason
    assert any(r.kind == 'stop' for r in tracker.take_requests())
    tracker.action_terminal(request.token, True, monotonic_ns=t+300_000_001)
    assert tracker.phase == 'FAULT'


def test_cancel_ack_deadline_cannot_release_next_action(prepared):
    tracker, t = prepared()
    tracker.begin(ros_ns=t, monotonic_ns=t)
    tracker.take_requests()
    tracker.cancel(monotonic_ns=t)
    for i in range(1, 33):
        now = t + i*100_000_000
        observe(tracker, now)
        tracker.tick(ros_ns=now, monotonic_ns=now)
    assert tracker.phase == 'FAULT' and 'deadline' in tracker.reason
    assert not any(r.kind in ('follow_path', 'spin') for r in tracker.take_requests())


def test_stationary_dwell_does_not_advance_on_tick_only(prepared):
    tracker, t = prepared(1)
    tracker.begin(ros_ns=t, monotonic_ns=t)
    request, = tracker.take_requests()
    tracker.action_terminal(request.token, True, monotonic_ns=t)
    observe(tracker, t+1, x=0.2)
    tracker.tick(ros_ns=t+200_000_001, monotonic_ns=t+200_000_001)
    assert tracker.phase == 'STOPPING' and not tracker.stop_verified


@pytest.mark.parametrize('field,value', [('controller_rate_hz', 0), ('translation_mps', float('nan')),
                                       ('spin_radps', True), ('heading_tolerance_deg', 180),
                                       ('minimum_approach_mps', 0.2), ('spin_min_radps', 0.6)])
def test_invalid_tracking_config(field, value):
    config = load_tracking_config(ROOT / 'config/navigation/tracking.yaml')
    with pytest.raises(ValueError):
        replace(config, **{field: value})


@pytest.mark.parametrize('text', ['[]', '{}', 'unexpected: 1', 'lookahead_m: ['])
def test_strict_tracking_configuration(tmp_path, text):
    path = tmp_path / 'tracking.yaml'
    path.write_text(text)
    with pytest.raises(ValueError):
        load_tracking_config(path)
