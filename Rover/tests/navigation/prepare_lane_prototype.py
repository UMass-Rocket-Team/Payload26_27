#!/usr/bin/env python3
"""Prepare J-derived, single-use qualification and trial directories. No motion here."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from clock_bridge_trial import selector_identity

ROOT = Path(__file__).resolve().parents[2]
NAV = ROOT/'artifacts/navigation'
REPAIR = NAV/'d-lane-repair-20261226T174457871537613Z'
J = Path(str(REPAIR)+'-repeat-scan')
V4 = REPAIR/'v4'
S2 = NAV/'d-selector-timing-20261226T014441699576759Z/v2/install'
FLAG = '--experimental-lane-prototype'
CHANGED = {'clock_bridge_trial.py', 'authority_sim.launch.py', 'run_wheel_aid_gate.py',
           'run_authority_sim.py', 'authority.launch.py', 'authority.py', 'authority_ros.py',
           'authority_tracking_ros.py', 'tracking.py', 'command_selector'}


def read(path):
    return json.loads(path.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, obj):
    with path.open('x') as stream:
        json.dump(obj, stream, indent=2, allow_nan=False)
        stream.write('\n')


def write(path, text):
    compile(text, str(path), 'exec')
    with path.open('x') as stream:
        stream.write(text)


def qualify(out):
    assert (out/'install').is_dir() and not (out/'stationary-protocol.json').exists()
    protocol = read(J/'stationary-protocol.json')
    assert sha(J/'pinned.json') == protocol['pins_sha256']
    assert sha(J/'run-stationary.py') == protocol['script_sha256']
    if 'D_GOAL_ENTRY_PREFIX' in os.environ:
        from goal_entry_trial import prepare_parameters
        prepare_parameters(out)
    selector = selector_identity(True)
    pins = {}
    if 'goal_entry' in selector['prototype']:
        pins.update(selector['prototype']['goal_entry']['files'])
    changes = {}
    for name, original in read(J/'pinned.json').items():
        file = Path(name)
        if file.is_relative_to(J):
            assert sha(file) == original
            continue
        if file.is_relative_to(S2):
            file = out/'install'/file.relative_to(S2)
        if file.name == 'test_wheel_measurement.cpp':
            file = V4/file.name
        current = sha(file)
        if current != original:
            assert file.name in CHANGED, file
            changes[name] = dict(source=str(file), original=original, prototype=current)
        pins[str(file)] = current
    for name, digest in read(V4/'source.json').items():
        file = V4/'src/point_lio'/name
        assert sha(file) == digest, file
        pins[str(file)] = digest
    assert sha(V4/'install/point_lio/lib/point_lio/pointlio_mapping') == protocol['candidate']
    for name in protocol['hashes']:
        protocol['hashes'][name] = pins[str(ROOT/name)]
    for file in (Path(__file__), ROOT/'tests/navigation/replay_lane_prototype.py',
                 ROOT/'tests/navigation/feedback_window.py', ROOT/'tests/navigation/test_feedback_window.py',
                 Path('/usr/bin/taskset'),
                 ROOT/'tests/navigation/score_lane_prototype.py', ROOT/'tests/navigation/test_disarmed_teardown.py',
                 ROOT/'tests/navigation/review_lane_function.py', ROOT/'tests/navigation/test_review_lane_function.py',
                 ROOT/'tests/navigation/test_selector_clock_wait.py', ROOT/'tests/navigation/test_tracking.py',
                 J/'first-lane-command.json', J/'preflight.py', J/'protocol.json', V4/'source.json'):
        pins[str(file)] = sha(file)
    assert sha(J/'preflight.py') == read(J/'protocol.json')['preflight_sha256']
    script = (J/'run-stationary.py').read_text()
    start, end = script.index('hashes='), script.index('\nfor file,h')
    script = script[:start]+'hashes='+repr(protocol['hashes'])+script[end:]
    script = script.replace('selector_identity()', 'selector_identity(True)').replace(
        '["--experimental-track-clock-wait"]', '["--experimental-track-clock-wait", "'+FLAG+'"]')
    assert FLAG in script
    independent = (J/'independent.py').read_text().replace(
        'track_clock_wait=True)', 'track_clock_wait=True,lane_prototype=True)')
    save(out/'expected-selector.json', selector)
    write(out/'run-stationary.py', script)
    write(out/'independent.py', independent)
    for name in ('audit.py','audit_lane.py','export-scores.py','run-once.py'):
        shutil.copyfile(J/name, out/name)
    for name in ('expected-selector.json','run-stationary.py','independent.py','audit.py',
                 'audit_lane.py','export-scores.py','run-once.py'):
        pins[str(out/name)] = sha(out/name)
    save(out/'changes.json', changes)
    save(out/'pinned.json', pins)
    protocol.update(selector=selector, script_sha256=sha(out/'run-stationary.py'),
                    audit_sha256=sha(out/'audit.py'), pins_sha256=sha(out/'pinned.json'),
                    hypothesis='R/v4 with prototype overlay remains qualified with unchanged disarmed gates.')
    save(out/'stationary-protocol.json', protocol)
    print('Verified J inputs and R/v4, pinned', len(pins), 'files')


def prepare_trial(base, number):
    out = Path(str(base)+'-lane'+str(number))
    if number == 2:
        prior = Path(str(base)+'-lane1')
        assert read(prior/'prototype-score.json')['status'] == 'PASS'
        assert read(prior/'preflight.json')['pins'] == read(base/'pinned.json')
    protocol = read(base/'stationary-protocol.json')
    assert sha(base/'pinned.json') == protocol['pins_sha256']
    pins = read(base/'pinned.json')
    for name, digest in pins.items():
        assert sha(Path(name)) == digest, name
    out.mkdir()
    (out/'COLCON_IGNORE').touch()
    pre = (J/'preflight.py').read_text()
    pre = pre.replace('e = out\n', 'e = Path('+repr(str(base))+')\n')
    pre = pre.replace("read(out/'entry.json')", "read(e/'entry.json')")
    pre = pre.replace(sha(J/'stationary-protocol.json'),sha(base/'stationary-protocol.json'))
    pre = pre.replace(sha(J/'pinned.json'),sha(base/'pinned.json'))
    pre = pre.replace('len(pins)==158', 'len(pins)=='+str(len(pins)))
    pre = pre.replace('selector_identity()', 'selector_identity(True)').replace(
        'track_clock_wait=True)', 'track_clock_wait=True,lane_prototype=True)')
    start, end = pre.index(' old=read('), pre.index(' assert expect==cmd')
    pre = pre[:start]+f""" template=Path({str(J)!r})
 expect=[arg.replace(str(template),str(e)) for arg in read(template/'first-lane-command.json')]
 expect[expect.index('--output')+1]=str(out/'first-lane')
 expect.insert(expect.index('--candidate'),'{FLAG}')
"""+pre[end:]
    write(out/'preflight.py', pre)
    for name in ('run-once.py','export-scores.py','audit_lane.py'):
        shutil.copyfile(base/name, out/name)
    subprocess.run([sys.executable,'-B',str(out/'preflight.py')],check=True)
    trial = read(J/'protocol.json')
    trial.update(scope=f'Prototype lane {number} only. No retry or turns.',
                 runner_sha256=sha(out/'run-once.py'), preflight_sha256=sha(out/'preflight.py'),
                 result_sha256=sha(out/'preflight.json'), audit_sha256=sha(out/'audit_lane.py'),
                 export_sha256=sha(out/'export-scores.py'))
    save(out/'protocol.json', trial)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('stage', choices=('stationary','lane1','lane2'))
    args = parser.parse_args()
    target = args.out.resolve()
    assert __debug__ and target.parent == NAV and target.name.startswith('d-prototype-')
    if args.stage == 'stationary':
        qualify(target)
    else:
        prepare_trial(target, int(args.stage[-1]))
