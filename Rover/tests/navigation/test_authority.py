"""D deterministic boundary tests, with synthetic matched stopped evidence."""

from dataclasses import replace
import math

import pytest

from rover_navigation.authority import AuthorityError, Command, CommandAuthority
from rover_navigation.reference import Evidence, RigidPose


@pytest.fixture
def rig(make_session):
    session, _, _ = make_session(0, 0, 0)
    core = CommandAuthority(session.config, .25)
    return Fixture(core)


class Fixture:
    def __init__(self, core):
        self.core = core
        self.ros = self.mono = 10_000_000_000
        self.pose = RigidPose((0., 0., 0.), (0., 0., 0., 1.))

    def step(self, dt=.05, velocity=0., heartbeat=False):
        self.ros += round(dt*1e9)
        self.mono += round(dt*1e9)
        sample = Evidence(self.ros, self.mono, 'fixture', 'odom', 'base_link', self.pose,
                          (velocity, 0., 0.), (0., 0., 0.), self.ros, 'odom', 'base_link', self.pose)
        self.core.observe(sample, self.ros, self.mono)
        if heartbeat and self.core.armed:
            self.core.heartbeat(self.core.generation, self.ros, self.mono)

    def select(self, source):
        return self.core.select(source, self.core.generation, self.ros, self.mono)

    def arm(self, source='track', token='goal-1'):
        generation = self.select(source)
        for _ in range(6):
            self.step()
        if source == 'manual':
            self.receive(v=0)
        self.core.arm(generation, self.ros, self.mono)
        if source in ('track', 'spin'):
            self.core.bind_action(generation, token)
        self.step(heartbeat=True)
        return generation

    def command(self, v=.15, w=0.):
        return Command(self.ros, 'base_link', (v, 0., 0.), (0., 0., w))

    def receive(self, source=None, v=.15, w=0., command=None):
        return self.core.receive(source or self.core.source, command or self.command(v, w), self.ros, self.mono)


def test_startup_and_explicit_arm(rig):
    assert not rig.core.armed
    assert not rig.receive('manual')
    rig.select('track')
    with pytest.raises(AuthorityError):
        rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    for _ in range(6):
        rig.step()
    assert not rig.core.armed
    rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    rig.step()
    assert not rig.receive()  # no action bound
    assert not rig.core.armed


@pytest.mark.parametrize('source', ['manual', 'scripted', 'track', 'spin'])
def test_selected_only_original_object_once(rig, source):
    rig.arm(source)
    command = rig.command(0 if source == 'spin' else .15, .5)
    for other in set(('manual', 'scripted', 'track', 'spin')) - {source}:
        assert not rig.receive(other, command=command)
    assert rig.receive(command=command)
    assert rig.core.last_command == (command.stamp_ns, rig.mono)
    assert not rig.receive(command=command)
    assert not rig.core.armed


@pytest.mark.parametrize('change', [
    {'stamp_ns': 0}, {'stamp_ns': -1},
    {'frame': ''}, {'frame': 'odom'},
    {'linear': (math.nan, 0., 0.)}, {'linear': (math.inf, 0., 0.)},
    {'linear': (.1, .1, 0.)}, {'linear': (.1, 0., .1)},
    {'angular': (.1, 0., 0.)}, {'angular': (0., .1, 0.)},
    {'angular': (0., 0., math.nan)}, {'linear': (0.,)},
])
def test_invalid_selected_latches_stop(rig, change):
    rig.arm()
    assert not rig.receive(command=replace(rig.command(), **change))
    assert not rig.core.armed
    rig.step()
    assert not rig.receive()


def test_future_and_exact_expiry(rig):
    rig.arm()
    assert not rig.receive(command=replace(rig.command(), stamp_ns=rig.ros+1))
    assert not rig.core.armed
    rig.core.terminal(rig.core.generation, 'goal-1', rig.mono)
    rig.arm()
    assert not rig.receive(command=replace(rig.command(), stamp_ns=rig.ros-rig.core.budget))


def test_old_phase_queued_packets_do_not_refresh(rig):
    rig.arm()
    old = rig.command()
    generation = rig.core.generation
    rig.select('spin')
    assert not rig.receive('track', command=old)
    with pytest.raises(AuthorityError):
        rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    with pytest.raises(AuthorityError):
        rig.core.terminal(generation, 'wrong-goal', rig.mono)
    rig.core.terminal(generation, 'goal-1', rig.mono)
    for _ in range(6):
        rig.step()
    rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    rig.core.bind_action(rig.core.generation, 'goal-2')
    assert not rig.receive('spin', command=old)
    assert rig.core.last_command is None
    rig.step(heartbeat=True)
    assert rig.receive('spin', v=0, w=.5)


def test_manual_takeover_requires_terminal_stopped_neutral_deliberate_arm(rig):
    old_generation = rig.arm()
    assert rig.receive()
    rig.select('manual')
    for _ in range(6):
        rig.step(velocity=.1)
        assert not rig.receive('manual', v=.2)
    with pytest.raises(AuthorityError):
        rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    rig.core.terminal(old_generation, 'goal-1', rig.mono)
    for _ in range(6):
        rig.step()
    with pytest.raises(AuthorityError):
        rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    rig.receive('manual', v=0)
    rig.core.arm(rig.core.generation, rig.ros, rig.mono)
    rig.step(heartbeat=True)
    assert rig.receive('manual', v=.1)
    assert not rig.receive('track')
    assert rig.core.source == 'manual'


@pytest.mark.parametrize('failure', ['source', 'lease', 'pose', 'pause', 'rewind'])
def test_independent_failures_no_timeout_stacking(rig, failure):
    rig.arm()
    assert rig.receive()
    started = rig.mono
    for _ in range(6):
        if failure == 'pause':
            rig.mono += 50_000_000
            rig.core.tick(rig.ros, rig.mono)
        elif failure == 'pose':
            rig.ros += 60_000_000
            rig.mono += 60_000_000
            rig.core.tick(rig.ros, rig.mono)
            if rig.core.armed:
                rig.core.heartbeat(rig.core.generation, rig.ros, rig.mono)
                rig.receive()
        elif failure == 'rewind':
            rig.ros -= 1
            rig.mono += 1
            rig.core.tick(rig.ros, rig.mono)
        else:
            rig.step(heartbeat=failure == 'source')
            if failure == 'lease' and rig.core.armed:
                rig.receive()
        if not rig.core.armed:
            break
    assert not rig.core.armed
    if failure in ('source', 'lease', 'pause'):
        assert rig.mono-started <= 250_000_000
    assert not rig.receive()


def test_action_terminal_revokes_even_with_fresh_traffic(rig):
    generation = rig.arm()
    assert rig.receive()
    rig.core.terminal(generation, 'goal-1', rig.mono)
    rig.step()
    assert not rig.receive()
    assert not rig.core.armed
    with pytest.raises(AuthorityError):
        rig.core.heartbeat(generation, rig.ros, rig.mono)


def test_stopped_dwell_needs_new_data_and_action_ack(rig):
    generation = rig.arm()
    rig.select('scripted')
    for _ in range(10):
        rig.core.tick(rig.ros, rig.mono+1)
    with pytest.raises(AuthorityError):
        rig.core.arm(rig.core.generation, rig.ros, rig.mono+1)
    rig.core.terminal(generation, 'goal-1', rig.mono)
    for _ in range(6):
        rig.step()
    assert not rig.core.armed


@pytest.mark.parametrize('source,v,w', [('track', -.1, 0.), ('spin', .1, .5)])
def test_phase_semantics(rig, source, v, w):
    rig.arm(source)
    assert not rig.receive(v=v, w=w)
    assert not rig.core.armed


def test_stale_control_and_invalid_modes(rig):
    generation = rig.select('track')
    with pytest.raises(AuthorityError):
        rig.core.select('manual', generation-1, rig.ros, rig.mono)
    with pytest.raises(AuthorityError):
        rig.core.select('garbage', generation, rig.ros, rig.mono)
    assert rig.core.source == 'track'


def test_source_acquisition_age_does_not_stack_receipt_timeout(rig):
    rig.arm('scripted')
    rig.step(.17, heartbeat=True)
    stale_but_valid = replace(rig.command(), stamp_ns=rig.ros-200_000_000)
    assert rig.receive(command=stale_but_valid)
    rig.step(heartbeat=True)
    assert not rig.core.armed  # 50 ms later, not another 250 ms of motion


def test_invalid_feedback_cannot_rearm_from_timer_or_commands(rig):
    rig.arm('scripted')
    invalid = replace(rig.core.feedback, linear=(math.nan, 0., 0.))
    rig.core.observe(invalid, rig.ros, rig.mono)
    assert not rig.core.armed
    for _ in range(8):
        rig.step()
        assert not rig.receive()
    assert not rig.core.armed


@pytest.mark.parametrize('timeout', [0., -1., math.inf, math.nan])
def test_invalid_configuration(make_session, timeout):
    session, _, _ = make_session(0, 0, 0)
    with pytest.raises(ValueError):
        CommandAuthority(session.config, timeout)
