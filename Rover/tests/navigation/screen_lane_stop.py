"""Compare the two recorded speed sources near the lane goal, offline only."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path

from analyze_rest_evidence import MS, physical_rates, read


def screen(folder):
    summary = read(folder/'summary.json')
    assert summary['stage'] == 'lane' and summary['physical_target_in_initial_body'] == [2.4,0.,0.]
    end = summary['tracking']['actions'][0]['receipt_monotonic_ns']
    poses = read(folder/'poses.json')
    origin, = [p for p in poses if p['ros_ns']==summary['reference_stamp_ns']]
    x = origin['x'] + 2.4*math.cos(origin['yaw'])
    y = origin['y'] + 2.4*math.sin(origin['yaw'])
    wheels = read(folder/'wheel_odom.json')
    stamps = [w['stamp_ns'] for w in wheels]
    assert stamps == sorted(set(stamps))
    rows = []
    for p in poses:
        if p.get('ready_ns', p['receipt_ns']) >= end:
            continue
        if (math.hypot(p['x']-x,p['y']-y) > .05 or
                abs(math.remainder(p['yaw']-origin['yaw'], math.tau)) > math.radians(5)):
            continue
        stamp = p['ros_ns']
        i = bisect_right(stamps, stamp)-1
        assert i>=0 and wheels[i]['child']=='base_link'
        row = dict(stamp_ns=stamp, wheel_age_ns=stamp-stamps[i])
        for name, sample in [('estimate',p),('wheel',wheels[i])]:
            speed = math.hypot(*sample['linear'][:2])
            turn = abs(sample['angular'][2])
            row[name] = dict(mps=speed, radps=turn, within=speed<=.01 and turn<=.03)
        rows.append(row)
    if not rows:
        return dict(samples=0)
    rates = physical_rates(folder, round(rows[0]['stamp_ns']/MS)*MS-MS,
                           round(rows[-1]['stamp_ns']/MS)*MS)
    for row in rows:
        v,w = rates[round(row['stamp_ns']/MS)*MS]
        row['physical'] = dict(mps=v, radps=w, within=v<=.01 and w<=.03)
    counts = {k:sum(r[k]['within'] for r in rows) for k in ('estimate','wheel','physical')}
    return dict(samples=len(rows), counts=counts, max_wheel_age_ns=max(r['wheel_age_ns'] for r in rows),
                min_estimated_mps=min(r['estimate']['mps'] for r in rows),
                wheel_only=sum(r['wheel']['within'] and not r['physical']['within'] for r in rows),
                estimate_only=sum(r['estimate']['within'] and not r['physical']['within'] for r in rows),
                rows=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    print(json.dumps(screen(args.folder), indent=2, allow_nan=False))
