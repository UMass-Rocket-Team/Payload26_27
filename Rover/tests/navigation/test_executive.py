"""Disconnected F gate. Time, action results, map checks and motion are synthetic."""

from concurrent.futures import Future
from dataclasses import replace
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest

from rover_navigation.authority import Command
from rover_navigation.autonomous import AutonomousSelector, Candidate, Renewal, Snapshot
from rover_navigation.executive import Detour, Executive
from rover_navigation.executive_ros import ExecutiveAuthority
from rover_navigation.reference import Evidence, Pose2, ReferenceError, RigidPose
from rover_navigation.route import bind_route, generate_route
from rover_navigation.tracking import load_tracking_config


MS = 1_000_000
ROOT = Path(__file__).resolve().parents[2]


class Rig:
    def __init__(self, session, route, clocks):
        self.ros = self.mono = clocks['ros_ns']
        self.output = []
        self.selector = AutonomousSelector(session.config, lambda t, cmd: self.output.append((t, cmd)))
        config = load_tracking_config(ROOT / 'config/navigation/tracking.yaml')
        self.nav = Executive(session, route, config, self.selector)
        self.pose = Pose2(0., 0., 0.)
        self.generation = self.revision = 0
        self.clear = self.swept = self.matched = self.healthy = True

    @property
    def now(self):
        return self.ros, self.mono

    def step(self, ms=50, *, pose=None, v=0., w=0., executive=True, refresh=True,
             ready=True, ros_ms=None, tf_offset=0):
        self.ros += MS * (ms if ros_ms is None else ros_ms)
        self.mono += MS * ms
        if pose is not None:
            self.pose = pose
        p = self.pose
        rigid = RigidPose((p.x, p.y, 0.), (0., 0., math.sin(p.yaw/2), math.cos(p.yaw/2)))
        sample = Evidence(self.ros, self.mono, 'route-test-localization', 'odom', 'base_link',
                          rigid, (v, 0., 0.), (0., 0., w), self.ros + tf_offset,
                          'odom', 'base_link', rigid)
        grid = self.selector.snapshot
        if refresh:
            self.generation += 1
            clear, swept = self.clear, self.swept
            grid = Snapshot(1, self.generation, *self.now, self.matched, self.healthy, self.revision,
                            lambda goal, pose, detour, leg: clear, lambda candidate: swept)
        self.selector.observe(sample, grid, *self.now)
        if executive:
            self.nav.step(*self.now, servers_ready=ready)

    def advance(self, steps, **kwargs):
        for _ in range(steps):
            self.step(**kwargs)

    def begin(self):
        self.advance(11)
        self.nav.start(*self.now)
        self.advance(5)
        assert self.nav.state == 'TRACK'

    def candidate(self):
        goal = self.nav.goal
        v, w = (.15, 0.) if goal.source == 'track' else (0., .5)
        command = Command(self.ros, 'base_link', (v, 0., 0.), (0., 0., w))
        return Candidate(self.selector.binding(goal.uuid), self.pose, self.ros, command)

    def send(self):
        return self.selector.receive(self.candidate(), *self.now)

    def finish(self):
        goal = self.nav.goal
        self.step(pose=goal.target)
        self.nav.terminal(goal.uuid, True, *self.now)
        assert self.nav.state == 'SETTLE'
        self.advance(4)
        assert self.nav.state == 'SETTLE'
        self.step()
        if self.nav.state == 'ARMING':
            self.advance(5)

    def obstruct(self):
        self.begin()
        self.step()
        assert self.send()
        self.clear = False
        self.step()
        assert self.nav.cancellations == [self.nav.goal.uuid]
        assert self.nav.state == 'SETTLE'
        assert self.output[-1][1].linear == (0.,)*3
        self.clear = True
        self.nav.terminal(self.nav.goal.uuid, False, *self.now)
        self.advance(5)
        assert self.nav.state == 'PLAN_DETOUR'

    def detour(self):
        self.obstruct()
        request = self.nav.plan
        corners = (Pose2(.2, .2, 0.), Pose2(.55, .2, 0.), Pose2(.75, 0., 0.))
        self.nav.planned(request, Detour(request, 1, corners, .75), *self.now)
        self.advance(5)
        assert self.nav.state == 'ALIGN_DETOUR'


@pytest.fixture
def rig(make_session, route_config, request):
    session, _, clocks = make_session(0., 0., 0.)
    params = replace(route_config.parameters, lane_count=getattr(request, 'param', 1))
    route = bind_route(session, generate_route('f-test', params, route_config.limits), **clocks)
    return Rig(session, route, clocks)


def test_readiness_never_arms(rig):
    rig.advance(12, ready=False)
    assert rig.nav.state == 'DISARMED'
    rig.advance(10)
    with pytest.raises(ReferenceError):
        rig.nav.start(*rig.now)
    rig.step()
    assert rig.nav.state == 'READY'
    assert not rig.output and not rig.selector.core.armed
    rig.nav.start(*rig.now)
    rig.advance(4)
    assert not rig.selector.core.armed
    rig.step()
    assert rig.selector.core.armed


@pytest.fixture
def remote(rig, monkeypatch):
    """Control service replies independently of the executive's two clocks."""
    client = Mock()
    client.client.service_is_ready.return_value = True
    requests = []

    def request(op, *args, **fields):
        future = Future()
        requests.append((op, future))
        return future

    client.request.side_effect = request
    monkeypatch.setattr('rover_navigation.executive_ros.AuthorityClient', lambda node: client)
    rig.selector = ExecutiveAuthority(Mock(), rig.selector.core.config, lambda: rig.now)
    rig.nav.selector = rig.selector
    rig.advance(11)
    assert rig.nav.state == 'DISARMED'
    assert [op for op, _ in requests] == ['status']
    return rig, requests


def reply(future, **fields):
    status = dict(source='disarmed', generation=0, armed=False, pending_action=None,
                  fault=None, map_ready=True)
    status.update(fields)
    future.set_result(SimpleNamespace(result=SimpleNamespace(successful=True, reason=json.dumps(status))))


@pytest.mark.parametrize('fields', [dict(armed=True), dict(map_ready=False), dict(generation=1),
                                   dict(pending_action=[1, 'old']), dict(fault='invalid clock')])
def test_remote_start_requires_disarmed_ready_selector(remote, fields):
    rig, requests = remote
    reply(requests[0][1], **fields)
    rig.step()
    assert rig.nav.state == 'DISARMED'
    assert not rig.selector.requests


def test_remote_start_retries_only_read_only_status(remote):
    rig, requests = remote
    rig.advance(5)
    assert requests[0][1].cancelled()
    assert [op for op, _ in requests] == ['status', 'status']
    reply(requests[-1][1])
    rig.step()
    assert rig.nav.state == 'READY'
    rig.nav.start(*rig.now)
    assert [op for op, _ in requests] == ['status', 'status', 'select']


def test_remote_start_limits_status_polling(remote):
    rig, requests = remote
    reply(requests[0][1], map_ready=False)
    rig.step(10)
    rig.step(10)
    assert len(requests) == 1
    rig.step(30)
    assert [op for op, _ in requests] == ['status', 'status']
    assert rig.nav.state == 'DISARMED'


def test_remote_start_rechecks_stale_status(remote):
    rig, requests = remote
    reply(requests[0][1])
    rig.step()
    assert rig.nav.state == 'READY'
    rig.advance(4)
    with pytest.raises(ReferenceError):
        rig.nav.start(*rig.now)
    assert rig.nav.state == 'DISARMED'
    assert [op for op, _ in requests] == ['status', 'status']
    assert not rig.selector.requests


def test_late_selection_callback_without_timer_dispatch(remote):
    rig, requests = remote
    reply(requests[0][1])
    rig.step()
    rig.nav.start(*rig.now)
    # A delayed callback can run before the executive gets its next tick.
    rig.mono += 250 * MS
    reply(requests[1][1], source='track', generation=1)
    assert rig.selector.fault == 'selection acknowledgement expired'
    assert not rig.selector.selection_confirmed
    assert not rig.selector.core.armed


@pytest.mark.parametrize('delay', [249, 250, 576])
def test_remote_selection_deadline(remote, delay):
    rig, requests = remote
    reply(requests[0][1])
    rig.step()
    rig.nav.start(*rig.now)
    rig.clear = False
    rig.advance(4)
    assert rig.nav.state == 'ARMING'
    assert not rig.nav.issued and not rig.nav.plan
    assert [op for op, _ in requests] == ['status', 'select']
    rig.step(delay - 200)
    reply(requests[1][1], source='track', generation=1)
    rig.step()
    if delay < 250:
        assert rig.nav.state == 'ARMING'
        assert rig.selector.selection_confirmed
        assert not rig.selector.core.armed
    else:
        assert rig.nav.state == 'FAULT'
        assert rig.nav.reason == 'selection acknowledgement expired'
        assert not rig.selector.selection_confirmed
    assert not rig.nav.issued and not rig.selector.core.armed
    assert [op for op, _ in requests] == ['status', 'select']


@pytest.mark.parametrize('traffic', [True, False])
def test_dead_executive(rig, traffic):
    rig.begin()
    rig.step()
    assert rig.send()
    selector = rig.selector
    grant = selector.grant
    for _ in range(4):
        rig.step(executive=False, refresh=False)
        if traffic:
            assert rig.send()
    rig.ros += 50*MS
    rig.mono += 50*MS
    if traffic:
        assert not rig.send()
    else:
        selector.tick(*rig.now)
    assert not selector.core.armed
    assert selector.fault == 'authorization heartbeat expired'
    assert rig.output[-1][0] - grant.issued_ns == 250*MS
    assert rig.output[-1][1].linear == (0.,)*3
    assert not selector.renew(replace(grant, stamp_ns=rig.ros, issued_ns=rig.mono), *rig.now)
    assert not rig.send()
    rig.nav.step(*rig.now)
    assert rig.nav.state == 'FAULT'


def test_delayed_renewal_cannot_extend_budget(rig):
    rig.begin()
    rig.step()
    assert rig.send()
    selector = rig.selector
    rig.step(executive=False, refresh=False)
    delayed = Renewal(selector.binding(rig.nav.goal.uuid), *rig.now)
    rig.advance(2, executive=False, refresh=False)
    assert selector.renew(delayed, *rig.now)
    assert not selector.renew(delayed, *rig.now)
    assert rig.send()
    rig.advance(3, executive=False, refresh=False)
    assert selector.fault == 'executive authorization expired'
    assert rig.output[-1][0] == delayed.issued_ns + 250*MS


def test_lease_expires_during_swept_check(rig):
    rig.begin()
    rig.step()
    assert rig.send()
    issued = rig.selector.grant.issued_ns
    rig.step(executive=False, refresh=False)
    assert not rig.selector.receive(rig.candidate(), *rig.now,
                                    recheck=lambda: (rig.ros, issued + 250*MS))
    assert rig.selector.fault == 'authorization heartbeat expired'
    assert rig.output[-1][0] == issued + 250*MS
    assert rig.output[-1][1].linear == (0.,)*3


def test_map_withdrawal_and_delayed_candidates(rig):
    rig.begin()
    rig.step()
    old = rig.candidate()
    assert rig.send()
    rig.step(executive=False)
    assert rig.output[-1][1].linear == (0.,)*3
    assert not rig.send()
    rig.nav.step(*rig.now)
    current = rig.candidate()
    for field, value in [('goal', uuid4()), ('generation', 0), ('source', 'spin'),
                         ('map_key', old.binding.map_key)]:
        wrong = replace(current, binding=replace(current.binding, **{field: value}))
        assert not rig.selector.receive(wrong, *rig.now)
    assert rig.send()
    assert rig.output[-1][1] == current.command


@pytest.mark.parametrize('failure', ['map', 'tf', 'rewind', 'pause', 'swept', 'server',
                                     'mirror', 'pipeline'])
def test_faults_latch(rig, failure):
    rig.begin()
    rig.step()
    assert rig.send()
    if failure == 'map':
        rig.advance(7, refresh=False)
    elif failure == 'tf':
        rig.step(tf_offset=-1)
    elif failure == 'rewind':
        rig.step(ros_ms=-1)
    elif failure == 'pause':
        rig.advance(5, refresh=False, ros_ms=0)
    elif failure in ('mirror', 'pipeline'):
        rig.matched = failure != 'mirror'
        rig.healthy = failure != 'pipeline'
        rig.step()
    elif failure == 'swept':
        rig.swept = False
        rig.step()
        assert not rig.send()
        rig.nav.step(*rig.now)
    else:
        rig.step(ready=False)
    assert rig.nav.state == 'FAULT'
    assert not rig.selector.core.armed
    assert rig.output[-1][1].linear == (0.,)*3
    if failure == 'rewind':
        with pytest.raises(ReferenceError):
            rig.nav.tracker.session.current(ros_ns=rig.ros, monotonic_ns=rig.mono)
    rig.advance(12)
    assert rig.nav.state == 'FAULT'


def test_detour_and_continuation(rig):
    rig.detour()
    original = rig.nav.tracker.route
    for index in range(7):
        assert rig.nav.goal.source == ('spin' if index % 2 == 0 else 'track')
        rig.step()
        assert rig.send()
        rig.finish()
    assert rig.nav.state == 'TRACK'
    assert rig.nav.bypassed == [(original.segments[0].nominal.segment_id, 0., .75)]
    assert rig.nav.goal.start == Pose2(.75, 0., 0.)
    assert rig.nav.tracker.route is original
    assert len({g.uuid for g in rig.nav.issued}) == 9
    rig.finish()
    assert rig.nav.state == 'COMPLETE'
    assert not rig.selector.core.armed


def test_blocked_first_leg(rig):
    rig.detour()
    rig.finish()
    rig.step()
    assert rig.send()
    rig.clear = False
    rig.step()
    assert not rig.send()
    rig.nav.terminal(rig.nav.goal.uuid, False, *rig.now)
    rig.advance(5)
    assert rig.nav.state == 'BLOCKED'
    assert not rig.nav.bypassed and len(rig.nav.issued) == 3


@pytest.mark.parametrize('changed', [True, False])
def test_bounded_retry(rig, changed):
    rig.obstruct()
    rig.nav.planned(rig.nav.plan, None, *rig.now)
    rig.advance(20)
    assert rig.nav.state == 'WAIT_MAP'
    if changed:
        rig.revision += 1
        rig.step()
        assert rig.nav.state == 'PLAN_DETOUR'
        rig.nav.planned(rig.nav.plan, None, *rig.now)
    else:
        rig.advance(40)
    assert rig.nav.state == 'BLOCKED'
    assert not rig.nav.bypassed


@pytest.mark.parametrize('phase', ['track', 'spin', 'plan', 'settling', 'manual', 'arming'])
def test_cancel_and_takeover(rig, phase):
    if phase == 'spin':
        rig.detour()
    elif phase == 'plan':
        rig.obstruct()
    elif phase == 'arming':
        rig.advance(11)
        rig.nav.start(*rig.now)
    else:
        rig.begin()
        if phase == 'settling':
            rig.nav.terminal(rig.nav.goal.uuid, True, *rig.now)
    rig.nav.cancel(*rig.now, takeover=phase == 'manual')
    if rig.selector.core.pending_action:
        rig.nav.terminal(rig.nav.goal.uuid, False, *rig.now)
    rig.advance(12)
    assert rig.nav.state == ('SUSPENDED' if phase == 'manual' else 'CANCELLED')
    assert not rig.selector.core.armed
    assert not rig.send()


@pytest.mark.parametrize('phase', ['track', 'spin'])
def test_no_progress(rig, phase):
    if phase == 'spin':
        rig.detour()
    else:
        rig.begin()
    for _ in range(60):
        rig.step()
        rig.send()
    assert rig.nav.state == 'FAULT'
    assert rig.nav.reason == 'no progress'


def test_missing_terminal_ack(rig):
    rig.begin()
    rig.nav.cancel(*rig.now)
    rig.advance(60)
    assert rig.nav.state == 'FAULT'
    assert not rig.selector.core.armed


@pytest.mark.parametrize('rig', [2], indirect=True)
def test_ordered_nominal_route_and_late_result(rig):
    rig.begin()
    first = rig.nav.goal
    for source in ('track', 'spin', 'track', 'spin', 'track'):
        assert rig.nav.goal.source == source
        if rig.nav.goal is not first:
            rig.nav.terminal(first.uuid, True, *rig.now)
            assert rig.selector.core.armed
        rig.finish()
    assert rig.nav.state == 'COMPLETE'
    assert not rig.nav.bypassed


def test_blocked_before_dispatch(rig):
    rig.advance(11)
    rig.nav.start(*rig.now)
    rig.clear = False
    rig.advance(5)
    assert not rig.nav.issued and not rig.nav.cancellations
    rig.advance(5)
    assert rig.nav.state == 'PLAN_DETOUR'


def test_frozen_progress_and_changed_map_during_plan(rig):
    rig.begin()
    rig.step(pose=Pose2(.25, 0., 0.))
    rig.clear = False
    rig.step()
    rig.nav.terminal(rig.nav.goal.uuid, False, *rig.now)
    rig.advance(5, pose=Pose2(.28, 0., 0.))
    request = rig.nav.plan
    assert request.progress == .25 and request.pose.x == .28
    rig.step()
    rig.nav.planned(request, None, *rig.now)
    assert rig.nav.state == 'FAULT'
    assert not rig.nav.bypassed


def test_stop_requires_both_clocks_and_continuous_dwell(rig):
    rig.begin()
    rig.step(pose=rig.nav.goal.target)
    rig.nav.terminal(rig.nav.goal.uuid, True, *rig.now)
    rig.advance(5, ros_ms=25)
    assert rig.nav.state == 'SETTLE'
    rig.step(w=.031)
    rig.advance(4)
    assert rig.nav.state == 'SETTLE'
    rig.step()
    assert rig.nav.state == 'COMPLETE'


def test_timer_dispatch_after_deadline(rig):
    rig.begin()
    rig.step()
    assert rig.send()
    grant = rig.selector.grant
    rig.ros += 251*MS
    rig.mono += 251*MS
    rig.selector.tick(*rig.now)
    assert rig.output[-1][0] - grant.issued_ns == 251*MS
    assert not rig.send()
    assert not rig.selector.core.armed


def test_duplicate_on_current_grant(rig):
    rig.begin()
    rig.step()
    candidate = rig.candidate()
    assert rig.send()
    rig.step(refresh=False)
    assert not rig.selector.receive(candidate, *rig.now)
    assert rig.selector.fault == 'duplicate or regressing selected stamp'
    assert rig.output[-1][1].linear == (0.,)*3


def test_rejoin_outside_tolerance_cannot_commit_bypass(rig):
    rig.detour()
    for _ in range(6):
        rig.finish()
    rig.step(pose=Pose2(.75, .051, 0.))
    rig.nav.terminal(rig.nav.goal.uuid, True, *rig.now)
    rig.advance(5)
    assert rig.nav.state == 'FAULT'
    assert not rig.nav.bypassed
    assert not rig.selector.core.armed


def test_slow_plan_times_out_while_stopped(rig):
    rig.obstruct()
    request = rig.nav.plan
    rig.advance(40)
    assert rig.nav.state == 'FAULT'
    rig.nav.planned(request, None, *rig.now)
    assert rig.nav.state == 'FAULT'
    assert not rig.selector.core.armed


def suspend_lane(rig):
    rig.begin()
    rig.step(pose=Pose2(.3, 0., 0.))
    assert rig.send()
    rig.nav.cancel(*rig.now, takeover=True)
    rig.nav.terminal(rig.nav.goal.uuid, False, *rig.now)
    rig.advance(5)
    assert rig.nav.state == 'SUSPENDED'
    assert rig.selector.core.source == 'manual'


def test_explicit_resume_preserves_segment_and_origin(rig):
    suspend_lane(rig)
    previous = rig.nav.goal
    route = rig.nav.tracker.route
    core = rig.selector.core
    assert not core.receive('manual', Command(rig.ros, 'base_link', (0.,)*3, (0.,)*3), *rig.now)
    core.arm(core.generation, *rig.now)
    rig.step(v=.02)
    assert core.receive('manual', Command(rig.ros, 'base_link', (.02, 0., 0.), (0.,)*3), *rig.now)
    with pytest.raises(ReferenceError):
        rig.nav.resume(*rig.now)
    core.revoke('manual release', rig.mono)
    rig.step()
    assert not core.receive('manual', Command(rig.ros, 'base_link', (0.,)*3, (0.,)*3), *rig.now)
    rig.advance(9)
    with pytest.raises(ReferenceError):
        rig.nav.resume(*rig.now)
    rig.advance(2)
    assert rig.nav.state == 'SUSPENDED' and not core.armed
    rig.nav.resume(*rig.now)
    assert rig.nav.state == 'ARMING' and not core.armed
    rig.advance(5)
    assert rig.nav.state == 'TRACK' and rig.nav.goal.uuid != previous.uuid
    assert rig.nav.goal.segment_id == previous.segment_id
    assert rig.nav.tracker.route is route and rig.nav.progress == .3
    rig.nav.terminal(previous.uuid, True, *rig.now)
    assert rig.nav.state == 'TRACK' and not rig.nav.bypassed
    rig.finish()
    assert rig.nav.state == 'COMPLETE'


@pytest.mark.parametrize('failure', ['held', 'off_route', 'moved_ahead', 'blocked', 'stale', 'rewind'])
def test_resume_rejects_invalid_handover(rig, failure):
    suspend_lane(rig)
    core = rig.selector.core
    velocity = .1 if failure == 'held' else 0.
    assert not core.receive('manual', Command(rig.ros, 'base_link', (velocity, 0., 0.), (0.,)*3), *rig.now)
    if failure == 'off_route':
        rig.step(pose=Pose2(.3, .06, 0.))
    if failure == 'moved_ahead':
        rig.step(pose=Pose2(.4, 0., 0.))
    if failure == 'blocked':
        rig.clear = False
    rig.advance(12)
    if failure == 'stale':
        rig.advance(7, refresh=False)
    if failure == 'rewind':
        rig.step(ros_ms=-1)
    with pytest.raises(ReferenceError):
        rig.nav.resume(*rig.now)
    assert not core.armed and len(rig.nav.issued) == 1
