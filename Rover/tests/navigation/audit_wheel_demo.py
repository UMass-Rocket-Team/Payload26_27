"""Post-run command provenance and physical motion audit. No ROS or simulator."""
from collections import Counter
import argparse
import json
from pathlib import Path

from score_wheel_demo import actions, physics


def audit(folder):
    def load(name):
        return json.loads((folder/(name+'.json')).read_text())

    summary = load('summary')
    assert load('score')['status'] == 'PASS' and all(r.get('returncode')==0 for r in load('cleanup'))
    times, _, _, v, w = physics(folder)
    start, end = summary['start'][0], summary['end'][0]
    moving = set(times[1:][((v > .01) | (w > .03)) & (times[1:] >= start) & (times[1:] <= end)])
    requests, stops, controls = load('requests'), load('dwells'), load('controls')
    plan = actions(summary['stage'])
    sources = ['spin' if kind=='spin' else 'track' for kind, _ in plan]
    assert [c['fields']['source'] for c in controls if c['operation']=='select'] == sources
    assert [c['fields']['action'] for c in controls if c['operation']=='bind'] == [
        str(i+1) for i in range(len(plan))]
    status = load('statuses')
    assert sum(s['reason']=='action terminal acknowledged' for s in status) == len(plan)
    nonzero = {k:[m for m in load(k) if m['v'] or m['w']] for k in ('commands','selected','downstream')}

    def signature(msg):
        return (msg['stamp_ns'],msg['frame'],msg['v'],msg['w'])

    # Every selected nonzero is a distinct, original Nav2 command.
    for m in nonzero['selected']:
        assert m['frame']=='base_link'
    assert not (Counter(map(signature, nonzero['selected'])) - Counter(map(signature, nonzero['commands'])))
    counts = Counter()
    per_action = []
    for i, source in enumerate(sources):
        req, stop = requests[2*i:2*i+2]
        a, b = req['ros_ns'], stops[i]['start'][0]
        samples = {k:[m for m in rows if a <= m['stamp_ns'] < b] for k,rows in nonzero.items()}
        assert all(samples.values())
        assert all(m['source']==source for m in samples['commands'])
        assert all(m['v']==0 for m in samples['downstream']) if source=='spin' else all(
            m['v']>=0 for m in samples['downstream'])
        first = samples['downstream'][0]['stamp_ns']
        assert first >= samples['selected'][0]['stamp_ns']
        # Include the commanded braking tail up to the verified stopped dwell.
        moving = {t for t in moving if not first <= t < b}
        counts.update({k:len(rows) for k,rows in samples.items()})
        per_action.append(dict(source=source, first_downstream=first, stop_request=stop['ros_ns'],
                               dwell_start=b, selected=len(samples['selected'])))
    assert counts == Counter({k:len(rows) for k,rows in nonzero.items()})
    assert not moving, (min(moving), max(moving), len(moving))
    lines = (folder/'simulation.log').read_text().splitlines()
    armed = next((i for i,s in enumerate(lines) if '"armed": true' in s),len(lines))
    problems = [i for i,s in enumerate(lines) if any(k in s for k in (
        'Rejected command:', 'No valid commands received', 'Velocity command timed out', 'zero timestamp'))]
    assert all(i < armed for i in problems)
    return dict(stage=summary['stage'], nonzero=dict(counts), pre_arm_warnings=len(problems),
                uncommanded_moving_samples=len(moving), actions=per_action)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recordings', nargs='+', type=Path)
    for folder in parser.parse_args().recordings:
        print(json.dumps(audit(folder)))
