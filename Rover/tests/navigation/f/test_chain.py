"""Full disconnected F chain. Only gateway output drives the synthetic pose."""

import json
import os
import time

import pytest

from rover_navigation.executive_ros import ExecutiveAuthority
from test_executive_ros import ExecutiveRig
from test_gateway import GatewayEndpoints


class ChainRig(GatewayEndpoints, ExecutiveRig):
    def __init__(self, folder):
        # Keep the controller, Spin and local costmap mirror on one test cadence.
        rate = os.environ.get('F_TEST_RATE')
        if rate is not None:
            if rate != '40':
                raise ValueError('F_TEST_RATE must be 40 or unset')
            self.profile_options = {'controller_rate_hz': 40.}
        self.children_f = {}
        self.selected, self.downstream = [], []
        self.injection = None
        super().__init__(folder)

    def start_outputs(self):
        self.start_gateway()

    def make_selector(self):
        return ExecutiveAuthority(self.node, self.session.config, self.now_pair)

    def target(self):
        if not self.downstream:
            return 0., 0.
        last = self.downstream[-1]
        if self.now_pair()[0] - last['stamp'] >= 500_000_000:
            return 0., 0.
        return last['v'], last['w']

    def advance(self):
        if self.paused:
            self.integrate()
        else:
            super().advance()

    def tick(self):
        if not self.paused:
            super().tick()

    def close(self):
        if self.nav:
            self.paused = True
            fault = self.selector.fault
            self.selector.stop('teardown', *self.now_pair())
            if self.handle and self.result and not self.result.done():
                self.handle.cancel_goal_async()
                self.until(self.result.done, 3)
            if self.handle and self.result.done():
                result = self.result.result()
                self.actions[-1].update(status=result.status, error=result.result.error_code,
                                        terminal=time.monotonic_ns())
            self.pump(.3)
            self.observing = False
            (self.folder / 'chain.json').write_text(json.dumps(dict(
                requests=self.selector.requests, states=self.nav.events,
                selected=self.selected, downstream=self.downstream,
                bypassed=self.nav.bypassed, injection=self.injection,
                pose=self.pose, fault=fault), indent=2))
        try:
            self.stop_gateway()
        finally:
            super().close()


@pytest.mark.parametrize('case', ['expiry', 'blocked', 'continuation'])
def test_chain(tmp_path, case):
    rig = ChainRig(tmp_path)
    try:
        rig.prepare(one_lane=True, obstacle=case != 'expiry')
        limit = time.monotonic() + 100
        while time.monotonic() < limit:
            rig.pump(.01)
            state = rig.nav.state
            if state == 'FAULT':
                rig.until(lambda: rig.motion == (0., 0.) and not rig.selector.core.armed
                          and not rig.selector.core.pending_action, 2)
                pytest.fail(f'Executive stopped in FAULT: {rig.nav.reason}')
            if case == 'expiry' and rig.handle and rig.motion[0] > 0:
                rig.paused = True
                # Suspend executive callbacks only. The independent selector,
                # gateway, clock, sensing and downstream feedback keep running.
                rig.sink.map_changed = None
                rig.node.destroy_subscription(rig.selector.input)
                rig.injection = time.monotonic_ns()
                rig.pump(.75)
                renewals = [r for r in rig.selector.requests if r['op'] == 'renew' and r.get('ok')]
                deadline = renewals[-1]['issued_ns'] + 250_000_000
                assert not rig.result.done()
                assert not any(r['op'] in ('renew', 'revoke') and r['issued'] > rig.injection
                               for r in rig.selector.requests)
                assert any(o['ns'] >= deadline for o in rig.selected)
                assert not any(o['v'] or o['w'] for o in rig.selected if o['ns'] >= deadline)
                assert rig.downstream[-1]['v'] == rig.downstream[-1]['w'] == 0.
                assert rig.motion == (0., 0.)
                assert 'expired' in (tmp_path/'autonomous_selector.log').read_text()
                break
            if case == 'blocked' and state == 'TRACK_DETOUR' and rig.pose[0] > .06 and not rig.injection:
                rig.obstacle = .22
                rig.injected = None
                rig.injection = time.monotonic_ns()
            if rig.injection and rig.injected:
                rig.obstacle = None
            if state == 'BLOCKED':
                assert case == 'blocked' and rig.injection and not rig.nav.bypassed
                assert len(rig.actions) == 2 and rig.motion == (0., 0.)
                break
            if state == 'COMPLETE':
                assert case == 'continuation' and len(rig.actions) == 8
                assert all(a['status'] == 4 and not a['error'] for a in rig.actions)
                assert rig.nav.bypassed == [(rig.nav.segment.nominal.segment_id, 0., .75)]
                assert rig.nav.tracker.stop_verified and rig.motion == (0., 0.)
                break
        else:
            pytest.fail(f'Executive timed out in {rig.nav.state}')
        assert any(o['v'] or o['w'] for o in rig.selected)
        assert any(o['v'] or o['w'] for o in rig.downstream)
        assert rig.gateway.poll() is None and rig.worker.poll() is None
        assert rig.node.count_subscribers('/diff_drive_controller/cmd_vel') == 1
    finally:
        rig.close()
    assert 'Rejected command' not in (tmp_path/'command_gateway.log').read_text()
