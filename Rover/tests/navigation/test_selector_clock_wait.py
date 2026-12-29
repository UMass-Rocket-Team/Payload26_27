"""Opt-in selector timing. All armed state is synthetic, with an isolated sink."""
import asyncio
from dataclasses import replace
import json
import os
from pathlib import Path
import time

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from rover_navigation.authority import CommandAuthority
from rover_navigation.authority_ros import PrototypeExecutor, SelectorNode
from test_authority import Fixture

TICK = 1_000_000


@pytest.fixture
def track(make_session):
    session, _, _ = make_session(0, 0, 0)
    f = Fixture(CommandAuthority(session.config, .25, track_clock_wait=True))
    f.arm()
    return f


def defer(f):
    msg = object()
    command = replace(f.command(), stamp_ns=f.ros+TICK)
    assert not f.core.receive('track', command, f.ros, f.mono, message=msg)
    p = f.core.pending_track
    assert p and p.message is msg and p.command == command
    return p


@pytest.mark.parametrize('delay,advance', [(581250, 1), (0, 1), (1999999, 2)])
def test_catch_up_once(track, delay, advance):
    c = track.core
    lease = c.lease
    p = defer(track)
    assert not c.confirm(p, track.ros, track.mono)
    c.heartbeat(c.generation,track.ros,track.mono)
    assert c.last_command is None and c.lease == lease
    assert c.confirm(p,track.ros+advance*TICK,track.mono+delay)
    assert not c.confirm(p,track.ros+advance*TICK,track.mono+delay)
    assert c.last_command == (p.command.stamp_ns,p.receipt) and c.lease == lease
    assert c.pending_track is None


@pytest.mark.parametrize('delay', [2000000, 2000001, 25000000])
def test_deadline_even_if_timer_late(track,delay):
    p = defer(track)
    assert not track.core.confirm(p,track.ros+TICK,track.mono+delay)
    assert not track.core.armed and 'expired' in track.core.reason


@pytest.mark.parametrize('delta', [-1, 0, TICK])
def test_only_exactly_future_tick_waits(track,delta):
    accepted = track.receive(command=replace(track.command(),stamp_ns=track.ros+delta))
    assert accepted == (delta<=0)
    assert bool(track.core.pending_track) == (delta==TICK)


@pytest.mark.parametrize('delta', [1,999999,1000001,2000000])
def test_other_future_stamps(track,delta):
    assert not track.receive(command=replace(track.command(),stamp_ns=track.ros+delta))
    assert not track.core.armed and track.core.pending_track is None


@pytest.mark.parametrize('change', [dict(stamp_ns=0),dict(frame='wrong'),dict(linear=(-1.,0.,0.)),
    dict(linear=(float('nan'),0.,0.)),dict(linear=(0.,0.,0.))])
def test_never_defer_ineligible_or_stop(track,change):
    command = replace(track.command(),stamp_ns=track.ros+TICK)
    assert not track.receive(command=replace(command,**change))
    assert not track.core.armed and track.core.pending_track is None


@pytest.mark.parametrize('source', ['manual','spin','scripted'])
def test_other_sources_immediately_reject_future(track,source):
    f = Fixture(CommandAuthority(track.core.config,.25,track_clock_wait=True))
    f.arm(source)
    assert not f.receive(command=replace(f.command(0,.1),stamp_ns=f.ros+TICK))
    assert not f.core.armed and f.core.pending_track is None


@pytest.mark.parametrize('fault', ['duplicate','different','stop','malformed','revoke','cancel','terminal',
    'handover','shutdown','missing_tick','ros_rewind','steady_rewind','invalid_clock','stale_feedback',
    'heartbeat','command_timeout','fence','generation','source','action','stale_ros','ordering'])
def test_invalidation(track,fault):
    f,c = track,track.core
    p = defer(f)
    ros,mono = f.ros+TICK, f.mono+581250
    if fault=='duplicate': f.receive(command=p.command)
    if fault=='different': f.receive()
    if fault=='stop': f.receive(v=0.)
    if fault=='malformed': f.receive(command=replace(f.command(),stamp_ns=0))
    if fault in ('revoke','cancel','shutdown'): c.revoke(fault,mono)
    if fault=='terminal': c.terminal(c.generation,'goal-1',mono)
    if fault=='handover': f.select('manual')
    if fault=='missing_tick': c.tick(f.ros,p.deadline)
    if fault=='ros_rewind': ros=f.ros-1
    if fault=='steady_rewind': mono=f.mono-1
    if fault=='invalid_clock': ros=0
    if fault=='stale_feedback': c.feedback=replace(c.feedback,receipt_ns=1)
    if fault=='heartbeat': c.lease=mono-c.budget
    if fault=='command_timeout': c.last_command=(f.ros,mono-c.budget)
    if fault=='fence': c.fence_ros+=1
    if fault=='generation': c.generation+=1
    if fault=='source': c.source='spin'
    if fault=='action': c.pending_action=(c.generation,'other')
    if fault=='stale_ros': ros=p.command.stamp_ns+c.budget
    if fault=='ordering': c.last_command=(p.command.stamp_ns,f.mono)
    assert not c.confirm(p,ros,mono)
    assert not c.armed and c.pending_track is None


def test_old_event_cannot_release_new_slot(track):
    f,c=track,track.core
    old=defer(f)
    assert not f.receive('manual') and c.pending_track is old
    c.terminal(c.generation,'goal-1',f.mono)
    f.arm(token='new')
    new=defer(f)
    assert not c.confirm(old,f.ros+TICK,f.mono+200)
    assert c.confirm(new,f.ros+TICK,f.mono+300)


def test_watchdog_not_restarted_at_release(track):
    c = track.core
    p = defer(track)
    ros = p.command.stamp_ns
    assert c.confirm(p, ros, p.receipt+581250)
    # Independently refresh the heartbeat and feedback, but no new command.
    track.step(.10, heartbeat=True)
    track.step(.10, heartbeat=True)
    c.tick(track.ros, p.receipt+c.budget)
    assert not c.armed and c.reason == 'selected source expired'


def test_no_action_or_default(track):
    f = Fixture(CommandAuthority(track.core.config,.25))
    f.arm()
    for rig in [f,track]:
        if rig is track:
            rig.core.pending_action=None
        assert not rig.receive(command=replace(rig.command(), stamp_ns=rig.ros+TICK))
        assert rig.core.pending_track is None and not rig.core.armed


@pytest.fixture
def isolated(request):
    context=Context()
    rclpy.init(context=context,domain_id=220)
    node=SelectorNode(context=context, cli_args=['--ros-args','-r','/rover/cmd_vel:=/test/selector_sink'],
        parameter_overrides=[Parameter('use_sim_time',value=True),
                             Parameter('experimental_track_clock_wait',value=True),
                             Parameter('experimental_two_tick_wait',value=getattr(request, 'param', False))])
    observer=rclpy.create_node('selector_fixture',context=context)
    executor=PrototypeExecutor(node) if node.prototype_executor else SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(observer)
    sink=[]
    observer.create_subscription(TwistStamped,'/test/selector_sink',sink.append,100)
    clock=observer.create_publisher(Clock,'/clock',10)
    commands=observer.create_publisher(TwistStamped,'/navigation/input/track',1)
    def until(predicate):
        deadline=time.monotonic()+2
        while not predicate() and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.01)
        assert predicate()
    def update(stamp):
        msg=Clock()
        msg.clock.sec,msg.clock.nanosec=divmod(stamp,10**9)
        clock.publish(msg)
    try:
        until(lambda: clock.get_subscription_count()>0 and node.output.get_subscription_count()>0
              and commands.get_subscription_count()>0)
        update(10_350_000_000)
        until(lambda: node.get_clock().now().nanoseconds==10_350_000_000)
        # Synthetic matched evidence and a bound action, never a gateway.
        f=Fixture(node.core)
        node.core.last_ros=node.core.last_mono=None
        f.mono=time.monotonic_ns()-351_000_000
        f.arm()
        assert f.ros==node.get_clock().now().nanoseconds
        node.trace.clear()
        msg=TwistStamped()
        msg.header.frame_id='base_link'
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(f.ros+TICK,10**9)
        msg.twist.linear.x=.15
        yield node,update,until,msg,sink,commands
    finally:
        executor.shutdown()
        if node.core.pending_track is not None:
            node.core.revoke('shutdown',time.monotonic_ns())
        if os.environ.get('SELECTOR_FIXTURE_OUTPUT'):
            with (Path(os.environ['SELECTOR_FIXTURE_OUTPUT'])/(request.node.name+'.json')).open('x') as f:
                json.dump(node.trace,f,indent=2)
        node.destroy_node()
        observer.destroy_node()
        context.shutdown()


@pytest.mark.parametrize('isolated', [True], indirect=True)
def test_goal_entry_zero_preserves_bound_action_until_revoke(isolated):
    node, update, until, msg, sink, commands = isolated
    action = node.core.pending_action
    msg.twist.linear.x = 0.
    msg.header.stamp.nanosec -= TICK
    commands.publish(msg)
    until(lambda: msg in sink)
    assert node.core.armed and node.core.pending_action == action and action is not None
    assert node.core.pending_track is None
    assert [e['event'] for e in node.trace if e['event'] == 'forward'] == ['forward']
    node.core.revoke('lost authority', time.monotonic_ns())
    node.receive('track', msg)
    assert not node.core.armed
    assert len([e for e in node.trace if e['event'] == 'forward']) == 1


@pytest.mark.parametrize('isolated', [True], indirect=True)
@pytest.mark.parametrize('ticks', [7, 4, 0, -1])
def test_clock_arrives_between_wait_and_track_take(isolated, ticks):
    node, update, until, msg, sink, commands = isolated
    msg.header.stamp.nanosec += 6*TICK
    commands.publish(msg)
    if ticks:
        update(10_350_000_000 + ticks*TICK)
    # Hold dispatch until both DDS samples can queue. Force track to be
    # selected first, as if the clock wasn't ready in the wait-set snapshot.
    time.sleep(.01)
    assert node.get_clock().now().nanoseconds == 10_350_000_000
    asyncio.run(node.executor._take_subscription(node.track_input)())
    until(lambda: bool(sink))
    priority = [e for e in node.trace if e['event'] == 'priority_clock']
    assert len(priority) == int(bool(ticks))
    receipt, = [e for e in node.trace if e['event'] == 'receipt']
    assert receipt['ros_ns'] == 10_350_000_000 + ticks*TICK
    assert [m for m in sink if m.twist.linear.x] == ([msg] if ticks == 7 else [])
    assert node.core.armed == (ticks == 7)
    assert node.core.pending_track is None


@pytest.mark.parametrize('isolated', [True], indirect=True)
@pytest.mark.parametrize('case', ['release','lost','late','conflict','revoke','three','partial'])
def test_prototype_sink(isolated, case):
    node, update, until, msg, sink, _ = isolated
    msg.header.stamp.nanosec += (2 if case == 'three' else 1)*TICK
    node.receive('track', msg)
    if case != 'three':
        assert node.core.pending_track.message is msg
    if case == 'late':
        time.sleep(.003)
    if case == 'revoke':
        node.core.revoke('operator', time.monotonic_ns())
        node.zero()
    if case == 'conflict':
        node.receive('track', msg)
    if case != 'lost':
        update(10_351_000_000 if case == 'partial' else 10_352_000_000)
    until(lambda: bool(sink))
    assert [m for m in sink if m.twist.linear.x] == ([msg] if case == 'release' else [])
    assert node.core.pending_track is None and node.core.armed == (case == 'release')
    if case == 'release':
        release, = [r for r in node.trace if r['event']=='release']
        inline, = [r for r in node.trace if r['event']=='inline_confirm']
        assert inline['receipt'] == release['receipt']
        assert inline['steady_ns'] <= release['decision_ns']
        assert release['ros_ns'] >= release['stamp_ns']
        assert 0 <= release['decision_ns']-release['receipt'] < 2*TICK


def test_trace_catches_up_after_two_tick_rejection_without_release(isolated, tmp_path):
    node,update,until,msg,sink,_=isolated
    node.trace_root=str(tmp_path)
    msg.header.stamp.nanosec+=TICK
    node.receive('track',msg)
    assert not node.core.armed and node.core.pending_track is None
    assert node.core.rejected_timing['age_ns']==-2*TICK
    update(10_352_000_000)
    until(lambda: any(r['event']=='clock_delta' for r in node.trace) and bool(sink))
    assert [r['delta_ns'] for r in node.trace if r['event']=='clock_delta']==[2*TICK]
    assert not any(r['event'] in ('forward','pending','release') for r in node.trace)
    assert not any(m.twist.linear.x for m in sink)


@pytest.mark.parametrize('order',['command_first','clock_first','timeout','late','conflict','rewind'])
def test_ros_clock_and_sink(isolated,order):
    node,update,until,msg,sink,commands=isolated
    stamp=10_351_000_000
    if order=='clock_first':
        update(stamp)
        until(lambda: node.get_clock().now().nanoseconds==stamp)
    if order=='command_first':
        commands.publish(msg)
        until(lambda: node.core.pending_track is not None or not node.core.armed)
        assert node.core.pending_track.message == msg
    else:
        node.receive('track',msg)
    if order not in ('clock_first','command_first'):
        assert node.core.pending_track.message is msg
    if order=='command_first': update(stamp)
    if order=='rewind': update(stamp-2*TICK)
    if order=='late':
        time.sleep(.004)  # deliberate executor delay in the isolated fixture
        update(stamp)
    if order=='conflict': node.receive('track',msg)
    if order in ('command_first','clock_first'):
        until(lambda: any(m.twist.linear.x for m in sink) or not node.core.armed)
        assert [m for m in sink if m.twist.linear.x]==[msg],node.trace
        assert node.core.armed and node.core.pending_track is None
        assert len([r for r in node.trace if r['event'] in ('release','forward')])==1
    else:
        until(lambda: not node.core.armed and any(r['event']=='zero' for r in node.trace))
        until(lambda: bool(sink))
        assert not any(m.twist.linear.x for m in sink)
        assert node.core.pending_track is None
        if order=='timeout':
            assert any(r['event']=='timer_dispatch' for r in node.trace)
