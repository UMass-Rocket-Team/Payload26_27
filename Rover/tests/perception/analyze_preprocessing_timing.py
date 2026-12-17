#!/usr/bin/env python3
"""Offline debug callback/receipt audit. Observer receipt is not publisher time."""
import argparse
import json
from pathlib import Path

import numpy as np


def audit(folder):
    scans = json.loads((folder/'scan-results.json').read_text())
    trace_path = folder/'receipt-trace.json'
    trace = json.loads(trace_path.read_text()) if trace_path.exists() else []
    groups = {name: sorted((ns,wall) for topic,ns,wall in trace if topic==name)
              for name in ['raw','result','joint','wheel_tf','clock']}
    raw = dict(groups['raw'])
    report = dict(phase_ms={}, rejections=[], callback_over_100ms=[])
    clock = sorted(groups['clock'],key=lambda v:v[1])
    report['clock_observer_gaps_over_100ms'] = [dict(before_ns=a[0],after_ns=b[0],wall_gap_ms=(b[1]-a[1])/1e6)
        for a,b in zip(clock,clock[1:]) if b[1]-a[1]>100_000_000]
    keys = {k for s in scans.values() for k in s['values'] if k.endswith('_ms')}
    for key in sorted(keys):
        values = [s['values'][key] for s in scans.values() if key in s['values']]
        report['phase_ms'][key] = dict(median=float(np.median(values)),p95=float(np.percentile(values,95)),max=max(values))
    for stamp, scan in scans.items():
        ns = int(stamp); values = scan['values']
        if scan['reason'] != 'ok':
            rejection = dict(stamp_ns=ns,reason=scan['reason'],details={k:v for k,v in values.items()
                if k.startswith(('tf_failed_', 'tf_latest_lag_'))})
            if ns in raw:
                earlier_clock = [(s,t) for s,t in clock if t<=raw[ns]]
                if earlier_clock:
                    s,t = earlier_clock[-1]
                    rejection['observer_clock_age_at_raw_ms'] = (s-ns)/1e6
                for name in ['joint','wheel_tf']:
                    fresh = [(s,t) for s,t in groups[name] if s>=ns]
                    if fresh:
                        s,t = min(fresh,key=lambda v:v[1])
                        rejection[name+'_fresh_after_raw_ms'] = (t-raw[ns])/1e6
                        if name=='wheel_tf':
                            matching = [wall for stamp,wall in groups['joint'] if stamp==s]
                            if matching: rejection['matching_joint_to_tf_observer_ms'] = (t-min(matching))/1e6
            report['rejections'].append(rejection)
        if values['processing_ms']>100:
            report['callback_over_100ms'].append(dict(stamp_ns=ns,values={k:v for k,v in values.items() if k.endswith('_ms')}))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    result = json.dumps(audit(args.folder),indent=2)+'\n'
    if args.output: args.output.write_text(result)
    print(result)
