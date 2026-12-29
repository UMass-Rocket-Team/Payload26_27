"""Align the Gazebo post-update, DDS source, and navigation receipt clocks."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median


def analyze(folder):
    def read(name):
        return json.loads((folder/(name+'.json')).read_text())

    first, last = read('summary')['phases']
    lo, hi = first['ros_ns'], last['ros_ns']
    with (folder/'physics.csv').open() as f:
        steps = {round(float(r['stamp'])*1000): (int(r['steady_ns']), int(r['wall_ns']))
                 for r in csv.DictReader(f)}
    if not all(i in steps for i in range(lo//10**6, hi//10**6+1)):
        raise ValueError('incomplete Gazebo trace')
    events = read('delivery')
    def index(stream):
        rows = [r for r in events if r['stream']==stream and lo<=r['stamp']<=hi]
        by_stamp = {r['stamp']:r for r in rows}
        if len(rows)!=len(by_stamp) or list(by_stamp)!=sorted(by_stamp):
            raise ValueError('duplicate or regressing stamp')
        return by_stamp
    estimator, body = index('estimator'), index('body')
    matches = index('match')
    poses = {r['ros_ns']:r['receipt_ns'] for r in read('poses') if lo<=r['ros_ns']<=hi}
    if not estimator.keys()==body.keys()==poses.keys() or len(poses)<2:
        raise ValueError('unmatched feedback')
    if any(r['stream']=='match' for r in events) and matches.keys()!=poses.keys():
        raise ValueError('missing matched transform timing')
    offsets = [w-t for t,w in steps.values()]
    offsets.extend(r['wall']-r['callback'] for r in events if 'wall' in r)
    jumps = [i for i in steps if i-1 in steps and
             abs((steps[i][1]-steps[i][0])-(steps[i-1][1]-steps[i-1][0]))>1_000_000]
    timeline = []
    for stamp, receipt in poses.items():
        i = round(stamp/1e6)
        if abs(stamp-i*10**6)>1:
            raise ValueError('pose stamp not on a physics tick')
        step, wall = steps[i]
        raw, odom = estimator[stamp], body[stamp]
        # Realtime can jump between acquisitions. Only convert DDS times
        # inside a verified local epoch. All intervals use steady time.
        for event in (raw, odom):
            if (abs((event['wall']-event['callback'])-(wall-step)) > 1_000_000
                    or not wall <= event['source'] <= event['received'] <= event['wall']
                    or any(step < steps[j][0] <= event['callback'] for j in jumps)):
                raise ValueError(f'uncertain clock alignment for {stamp}')
        def steady(r, key):
            return r[key] - (r['wall']-r['callback'])
        timeline.append(dict(stamp=stamp, step=step, publish=steady(raw,'source'),
                             body=steady(odom,'source'), dds=steady(odom,'received'),
                             callback=odom['callback'], pose=receipt))
        if matches:
            ready = matches[stamp]['ready']
            if ready < receipt:
                raise ValueError('match precedes odometry')
            timeline[-1]['ready'] = ready
    pairs = list(zip(timeline,timeline[1:]))
    def stats(ns):
        return dict(min_ms=min(ns)/1e6, median_ms=median(ns)/1e6, max_ms=max(ns)/1e6)
    gaps = {k:stats([b[k]-a[k] for a,b in pairs]) for k in timeline[0]}
    delays = {a+'_'+b:stats([r[b]-r[a] for r in timeline])
              for a,b in [('step','publish'),('publish','body'),('body','dds'),
                          ('dds','callback'),('publish','pose')]}
    worst = max(pairs, key=lambda ab: ab[1]['pose']-ab[0]['pose'])
    if matches:
        delays['pose_ready'] = stats([r['ready']-r['pose'] for r in timeline])
        delays['previous_pose_ready'] = stats([b['ready']-a['pose'] for a,b in pairs])
    collections = [r for r in events if r['stream']=='gc' and
                   first['monotonic_ns'] <= r['start'] <= last['monotonic_ns']]
    if collections:
        delays['collection'] = stats([r['end']-r['start'] for r in collections])
    return dict(samples=len(poses), offset_spread_ns=max(offsets)-min(offsets), jump_ticks=jumps,
                gaps=gaps, delays=delays, longest_pose_interval=worst,
                snapshots_ms=[(r['end']-r['start'])/1e6 for r in events if r['stream']=='snapshot'],
                timeline=timeline)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    report = analyze(args.folder)
    with (args.folder/'feedback-analysis.json').open('x') as dest:
        json.dump(report, dest, indent=2)
    print({k:v for k,v in report.items() if k!='timeline'})
