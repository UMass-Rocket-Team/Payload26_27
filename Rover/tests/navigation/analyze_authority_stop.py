#!/usr/bin/env python3
"""Offline D failure analysis. No ROS, estimator or drivetrain execution."""

import argparse
import bisect
import json
import math
from pathlib import Path
import yaml


def analyze(folder):
    def read(name):
        return json.loads((folder / (name + '.json')).read_text())
    states, poses, native, downstream = map(read, ('states', 'poses', 'native_poses', 'downstream'))
    config=yaml.safe_load((Path(__file__).resolve().parents[2]/'config/navigation/reference.yaml').read_text())
    limit=config['stationary_linear_mps']
    stop = next(s for s in states if s['phase'] == 'STOPPING')
    fault = next(s for s in states if s['phase'] == 'FAULT')
    samples = [p for p in poses if stop['ros_ns'] <= p['ros_ns'] <= fault['ros_ns']]
    native = [r for i,r in enumerate(native) if i == 0 or r[0] > native[i-1][0]]
    speeds = []
    for a,b in zip(native,native[1:]):
        if stop['ros_ns'] <= b[0] <= fault['ros_ns']:
            speeds.append(dict(stamp_ns=b[0],speed=math.hypot(b[1]-a[1],b[2]-a[2])/((b[0]-a[0])/1e9)))
    # Forward speed alone lower-bounds the all-axis speed norm. No unrecorded
    # component is assumed zero in this necessary-condition test.
    since = None
    longest = 0
    for row in samples:
        if abs(row['v']) > limit:
            since = None
        elif since is None:
            since = row['ros_ns']
        else:
            longest = max(longest,row['ros_ns']-since)
    stamp_list = [r['stamp_ns'] for r in speeds]
    comparisons = []
    for row in samples:
        i = bisect.bisect_left(stamp_list,row['ros_ns'])
        if i<len(speeds):
            comparisons.append(dict(stamp_ns=row['ros_ns'],forward_velocity=row['v'],
                                    physical_xy_speed=speeds[i]['speed']))
    output = [r for r in downstream if stop['ros_ns']<=r['stamp_ns']<=fault['ros_ns']]
    return dict(status='DIAGNOSED_FORWARD_VELOCITY_BLOCKER', stopped_window_s=(fault['ros_ns']-stop['ros_ns'])/1e9,
        stationary_linear_limit_mps=limit,
        samples=len(samples), forward_velocity_min=min(r['v'] for r in samples),
        forward_velocity_max=max(r['v'] for r in samples),
        forward_samples_above_stationary_limit=sum(abs(r['v'])>limit for r in samples),
        longest_forward_below_limit_acquisition_s=longest/1e9,
        max_physical_xy_speed=max(r['speed'] for r in speeds),
        max_gateway_linear=max(abs(r['v']) for r in output),
        max_gateway_angular=max(abs(r['w']) for r in output),
        samples_comparison=comparisons,
        limitation='Forward component is sufficient to reject the dwell. Missing components cannot explain it away; estimator-internal cause is not established.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    assert not args.output.exists()
    result=analyze(args.folder)
    args.output.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='samples_comparison'},indent=2))
