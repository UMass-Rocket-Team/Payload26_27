"""Replay recorded early track messages into an isolated authority state, without ROS I/O."""
import json
from pathlib import Path

from rover_navigation.authority import CommandAuthority
from rover_navigation.reference_ros import load_config
from test_authority import Fixture

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT/'artifacts/navigation/d-lane-repair-20261226T174457871537613Z'


def read(path):
    return json.loads(path.read_text())


def replay(folder, receipt, delay):
    config = load_config(ROOT/'config/navigation/reference.yaml')
    rig = Fixture(CommandAuthority(config, .25, track_clock_wait=True, two_tick_wait=True))
    rig.ros = receipt['ros_ns']-350_000_000
    rig.mono = receipt['receipt']-350_000_000
    rig.arm()
    assert (rig.ros, rig.mono) == (receipt['ros_ns'], receipt['receipt'])
    msg, = [m for m in read(folder/'commands.json')
            if m['stamp_ns'] == receipt['stamp_ns'] and m['source'] == 'track']
    from dataclasses import replace
    command = replace(rig.command(msg['v'], msg['w']), stamp_ns=msg['stamp_ns'], frame=msg['frame'])
    core = rig.core
    assert not core.receive('track', command, rig.ros, rig.mono, message=msg)
    pending = core.pending_track
    assert pending and pending.message is msg and pending.receipt == rig.mono
    assert not core.confirm(pending, rig.ros+1_000_000, rig.mono+1)
    # The first tick here is a synthetic partial advance. The original M
    # observer lacked a local dispatch time, so bracket its deadline.
    allowed = core.confirm(pending, msg['stamp_ns'], rig.mono+delay)
    assert allowed == (delay < 2_000_000)
    if allowed:
        assert core.last_command == (command.stamp_ns, rig.mono)
    assert not core.confirm(pending, msg['stamp_ns'], rig.mono+delay)
    print(folder.parent.name, 'lead', command.stamp_ns-rig.ros, 'delay', delay, 'released', allowed)


if __name__ == '__main__':
    for suffix in ('-map-ci', '-dispatch'):
        root = Path(str(BASE)+suffix)
        folder = root/'first-lane'
        event, = [r for r in read(folder/'selector-timing.json')
                  if r['event']=='receipt' and r['stamp_ns']-r['ros_ns']==2_000_000]
        dispatch, = [r for r in read(root/'clock-dispatch.json') if r['receipt']==event['receipt']]
        delay = dispatch.get('applied_minus_receipt')
        if suffix == '-dispatch':
            assert delay == 788961
        else:
            assert delay is None
        for elapsed in ([delay] if delay else [1999999, 2000000]):
            replay(folder, event, elapsed)
    checks = read(Path(str(BASE)+'-repeat-scan')/'first-lane/stop_checks.json')
    for limit in (.010, .015):
        start = None
        for r in checks:
            if r['phase'] != 'STOPPING' or r['linear_norm_mps'] > limit or r['angular_norm_radps'] > .03:
                start = None
                continue
            start = start or r
            if min(r[k]-start[k] for k in ('ros_ns','receipt_ns')) >= 200_000_000:
                assert limit == .015 and start['ros_ns']==34000000000 and r['ros_ns']==34273000000
                print('J screen', limit, start['ros_ns'], r['ros_ns'])
                break
        else:
            assert limit == .010
            print('J screen', limit, 'no dwell')
