"""Kill the actual F executive process while Jazzy FollowPath continues."""

import json
import multiprocessing
import os
import signal
import time

from geometry_msgs.msg import Twist
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from unique_identifier_msgs.msg import UUID as GoalID

from rover_navigation.autonomous import AutonomousSelector, Snapshot
from rover_navigation.executive import Executive
from rover_navigation.reference_ros import to_ros_path
from rover_navigation.route import bind_route, generate_route
from rover_navigation.route_config import load_route_config

from test_executive_ros import ExecutiveRig, NAMESPACE, ROOT
from sink import clear_corridor


def executive_process(pipe):
    """Calculate requests from a copy of the selector state. Only the
    receiving process can grant authority or publish to the sink.
    """
    pipe.send('ready')
    session, route, config, initial = pipe.recv()
    view = AutonomousSelector(session.config, lambda *_: None)
    nav = Executive(session, route, config, view)
    nav.last_sample = initial
    while True:
        core, map_fields, grant, last_renewal, clocks, clear = pipe.recv()
        view.core = core
        view.snapshot = Snapshot(*map_fields, lambda *_: clear, lambda _: False)
        view.grant, view.last_renewal = grant, last_renewal
        nav.step(*clocks)
        if nav.state == 'READY':
            nav.start(*clocks)
        pipe.send((nav.state, nav.reason, nav.goal, view.grant))


class ProcessRig(ExecutiveRig):
    def __init__(self, folder):
        self.worker = self.pipe = None
        self.outstanding = False
        self.disconnected = False
        self.started = False
        self.killed_ns = None
        self.renewals = []
        super().__init__(folder)

    def prepare(self):
        self.start()
        context = multiprocessing.get_context('spawn')
        self.pipe, remote = context.Pipe()
        self.worker = context.Process(target=executive_process, args=(remote,))
        self.worker.start()
        remote.close()
        self.until(self.pipe.poll, 5)
        assert self.pipe.recv() == 'ready'
        self.observing = True
        self.settle()
        self.session.start('process', **self.clocks())
        cfg = load_route_config(ROOT / 'config/navigation/lawnmower_fixture.yaml')
        self.route = bind_route(self.session, generate_route('process', cfg.parameters, cfg.limits),
                                **self.clocks())
        self.client = ActionClient(self.node, FollowPath, NAMESPACE + '/follow_path')
        self.until(self.client.server_is_ready, 5)
        self.selector = AutonomousSelector(self.session.config, self.record)
        self.sink.map_changed = self.sync_map
        self.sink.authorize = self.authorize
        self.timer_f = self.node.create_timer(.01, self.timer_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.pipe.send((self.session, self.route, self.tracking, self.evidence))
        self.started = True

    def exchange(self):
        selector = self.selector
        core = selector.core
        if not self.outstanding:
            grid = selector.snapshot
            fields = (*grid.key, grid.stamp_ns, grid.receipt_ns, grid.matched, grid.healthy, grid.relevant_revision)
            self.pipe.send((core, fields, selector.grant, selector.last_renewal, self.now_pair(),
                            self.path_clear_for_lane()))
            self.outstanding = True
        if not self.pipe.poll():
            return
        state, reason, goal, grant = self.pipe.recv()
        self.outstanding = False
        assert state in ('DISARMED', 'ARMING', 'TRACK'), (state, reason)
        if state == 'ARMING' and core.source == 'disarmed':
            core.select('track', core.generation, *self.now_pair())
        if state == 'TRACK' and not core.armed:
            assert selector.arm(goal.uuid, *self.now_pair())
            self.sink.source = 'track'
            path = to_ros_path(self.session, self.route.segments[0].path, **self.clocks())
            request = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='stopped')
            self.pending = self.client.send_goal_async(request, goal_uuid=GoalID(uuid=list(goal.uuid.bytes)))
            return
        if grant and grant != selector.grant and grant.binding.map_key == selector.snapshot.key:
            assert selector.renew(grant, *self.now_pair())
            self.renewals.append(grant.issued_ns)

    def path_clear_for_lane(self):
        cmd = Twist()
        cmd.linear.x = self.tracking.translation_mps
        return clear_corridor(self.sink.grid, self.odom_sample.pose.pose, cmd)

    def advance(self):
        if not self.started:
            return
        self.observe_feedback()
        self.sync_map()
        if not self.disconnected and self.sink.current_map() and self.matched():
            try:
                self.exchange()
            except (BrokenPipeError, EOFError, ConnectionResetError):
                # Loss of the executive cannot refresh or extend the lease.
                self.disconnected = True
        if self.pending and self.pending.done():
            self.handle = self.pending.result()
            self.pending = None
            assert self.handle.accepted
            self.result = self.handle.get_result_async()

    def close(self):
        self.started = False
        if self.worker:
            if self.worker.is_alive():
                self.worker.kill()
            self.worker.join(3)
            self.pipe.close()
            self.sink.source = None
            if self.handle and not self.result.done():
                self.handle.cancel_goal_async()
                self.until(self.result.done, 3)
            (self.folder / 'process.json').write_text(json.dumps(dict(
                executive_pid=self.worker.pid, selector_pid=os.getpid(),
                exitcode=self.worker.exitcode, killed_ns=self.killed_ns, renewals=self.renewals,
                outputs=self.outputs, candidates=self.receipts, timers=self.timers,
                fault=self.selector.fault), indent=2))
        super().close()


def test_executive_process_termination(tmp_path):
    rig = ProcessRig(tmp_path)
    try:
        rig.prepare()
        rig.until(lambda: rig.handle and rig.active and len(rig.renewals) >= 3, 6)
        rig.worker.kill()
        rig.worker.join(1)
        rig.killed_ns = time.monotonic_ns()
        assert rig.worker.exitcode == -signal.SIGKILL
        rig.until(lambda: rig.selector.fault is not None, 1)
        last = rig.renewals[-1]
        # Either the issue-time fence or the receipt watchdog can fire first.
        assert rig.selector.fault in ('executive authorization expired', 'authorization heartbeat expired')
        assert rig.disconnected and rig.active is None and not rig.selector.core.armed
        rig.pump(.35)
        assert not rig.result.done()
        assert any(c['ns'] >= last + 250_000_000 for c in rig.receipts)
        assert not any(c['accepted'] and c['ns'] >= last + 250_000_000 for c in rig.receipts)
        assert not any((o['v'] or o['w']) and o['ns'] >= last + 250_000_000 for o in rig.outputs)
        assert not rig.node.count_publishers('/rover/cmd_vel')
        assert not rig.node.count_publishers('/diff_drive_controller/cmd_vel')
    finally:
        rig.close()
