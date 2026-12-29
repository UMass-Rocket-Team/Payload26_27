#!/usr/bin/env python3
"""Compare R/v5 scan, inertial and rest changes with archived M and Y outputs."""
import argparse
import csv
import json
import math
from pathlib import Path

import analyze_rest_evidence as ev
from prepare_filter_trace import MODES

STAGES = ('predict', 'scan', 'final')


def unpack(values):
    """SI units. Project a level 9.8 m/s² reference, not acceleration during travel."""
    if len(values) != 600 or not all(map(math.isfinite, values)):
        raise ValueError('invalid snapshot')
    v, rot, bg, ba, g = (values[3:6], values[6:15], values[15:18],
                          values[18:21], values[21:24])
    cov = values[24:]
    out = dict(speed=math.hypot(*v), pitch_bias=bg[1])
    for i, axis in enumerate('xyz'):
        row = rot[3*i:3*i+3]
        out['v'+axis] = v[i]
        out['tilt_'+axis] = ev.G*row[2]
        out['gravity_'+axis] = g[i]
        out['bias_term_'+axis] = -sum(x*y for x, y in zip(row, ba))
        out['balance_'+axis] = out['tilt_'+axis]+g[i]+out['bias_term_'+axis]
        out['velocity_sigma_'+axis] = math.sqrt(cov[25*(12+i)])
    out['pitch_sigma'] = math.sqrt(cov[25*4])
    out['pitch_vx_cov'] = cov[24*4+12]
    return out


def load_trace(path, times):
    trace = {}
    with path.open() as f:
        for line in f:
            t, stage, weight, *entries = line.split()
            key = int(t), stage
            if key in trace or not 0 < float(weight) <= 1:
                raise ValueError('duplicate or invalid snapshot')
            trace[key] = dict(weight=float(weight), **unpack(list(map(float, entries))))
    if list(trace) != [(t, stage) for t in times for stage in STAGES]:
        raise ValueError('incomplete trace or unexpected boundaries')
    return trace


def archived(folder):
    times = {}
    for sample in ev.read(folder/'full_odometry.json'):
        t = round(sample['stamp_ns']/ev.MS)*ev.MS
        if t in times or abs(t-sample['stamp_ns']) > 1:
            raise ValueError('ambiguous odometry timestamp')
        times[t] = math.hypot(*sample['linear'])
    return times


def pitch_check(path, trace, times, start, stop):
    """First-order diagnostic on this level lane, separate from filter integration."""
    rates = []
    with (path/'imu.txt').open() as f:
        for line in f:
            fields = line.split()
            if start < int(fields[0]) <= stop:
                rates.append(float(fields[5]))
    if len(rates)*ev.MS != stop-start:
        raise ValueError('missing gyro interval')
    # bg is constant between scan updates. Estimate the change of the
    # x projection from -bg_y alone, neglecting roll and yaw coupling.
    stamps = [t for t in times if start <= t <= stop]
    integrated = math.fsum((b-a)*1e-9*trace[a,'final']['pitch_bias']
                           for a, b in zip(stamps, stamps[1:]))
    return dict(peak_abs_rate=max(map(abs, rates)), summed_rate_rad=math.fsum(rates)*.001,
                bias_integral_rad=integrated, bias_projection=-ev.G*integrated)


def compare(path, mode, meta):
    folder = Path(meta['folder'])
    for name, digest in meta['inputs']['controls'][mode].items():
        if ev.sha(path/name) != digest:
            raise ValueError('changed replay input')
    phases = {p['name']: p['ros_ns'] for p in ev.read(folder/'summary.json')['phases']}
    times = {t: speed for t, speed in archived(folder).items() if t <= phases['validation_end']}
    trace = load_trace(path/'trace.txt', times)
    journal = list(ev.csv_rows(folder/'wheel-aid.csv'))
    updates = {int(r['stamp_ns']): r for r in journal
               if r['event'] == 'update' and int(r['stamp_ns']) <= phases['validation_end']}
    ci = {int(r['stamp_ns']): float(r['speed']) for r in journal if r['event'] == 'map_ci'}
    start, stop = max(zip(list(updates), list(updates)[1:]), key=lambda p: p[1]-p[0])
    if not phases['validation_start'] < start < phases['zero_request'] < stop:
        raise ValueError('unexpected travel interval')
    late = [t for t in times if t >= phases['zero_request']+1000*ev.MS]
    last = next(t for t in updates if t > stop)
    errors, wheel_errors, rows = [], [], []
    sums = {stage: dict.fromkeys(('tilt_x', 'tilt_y', 'gravity_x', 'bias_term_x',
                                   'balance_x', 'pitch_bias'), 0.) for stage in STAGES[:2]}
    previous = None
    for (t, stage), state in trace.items():
        if state['weight'] != ci.get(t, 1.):
            raise ValueError('wrong map weight')
        if stage == 'final':
            errors.append(abs(state['speed']-times[t]))
            if t not in updates and state != previous:
                raise ValueError('unlogged rest change')
        if stage in ('scan', 'final') and t in updates:
            prefix = 'before_' if stage == 'scan' else 'after_'
            wheel_errors.append(math.dist([state['v'+k] for k in 'xyz'],
                                          [float(updates[t][prefix+k]) for k in 'xyz']))
        delta = state['speed']-previous['speed'] if previous else None
        if start < t <= stop and stage != 'final':
            for key in sums[stage]:
                sums[stage][key] += state[key]-previous[key]
        rows.append(dict(lane=meta['lane'], mode=mode, stamp_ns=t, stage=stage,
                         applied=t in updates and stage == 'final', recorded_final=times[t],
                         speed_change=delta, **state))
        previous = state
    for k in sums['predict']:
        total = trace[stop, 'scan'][k]-trace[start, 'final'][k]
        if abs(sums['predict'][k]+sums['scan'][k]-total) > 1e-12:
            raise ValueError('unaccounted state change')
    # Ground truth is consulted only here, after every estimator snapshot.
    vertical = []
    for row in ev.csv_rows(folder/'physics.csv'):
        t = round(float(row['stamp'])*1e9)
        if start <= t <= stop:
            x, y, z, w = (float(row['q'+k]) for k in 'xyzw')
            vertical.append(math.hypot(2*(x*z+w*y), 2*(y*z-w*x)))
    if len(vertical) != (stop-start)//ev.MS+1:
        raise ValueError('missing physical evaluation samples')
    summary = dict(trace=ev.sha(path/'trace.txt'), samples=len(times), rest=len(updates),
                   max_speed_error=max(errors), max_rest_vector_error=max(wheel_errors),
                   late_samples=len(late), late_above=sum(trace[t,'final']['speed'] > ev.LINEAR for t in late),
                   late_peak=max(trace[t,'final']['speed'] for t in late),
                   physical_tilt_peak_deg=math.degrees(math.asin(max(vertical))),
                   start=start, stop=stop, next_rest=last, travel_change=sums)
    summary['pitch_check'] = pitch_check(path, trace, times, start, stop)
    summary['stop_window'] = [r for r in rows if stop <= r['stamp_ns'] <= last]
    return summary, rows


def analyze(root, output):
    data = dict(script=ev.sha(Path(__file__)), executable=ev.sha(root/'build/pointlio_mapping'))
    all_rows = []
    for lane in ('M', 'Y'):
        meta = ev.read(root/lane/'manifest.json')
        if meta['lane'] != lane or any(ev.sha(Path(meta['folder'])/k) != v
                                      for k, v in meta['files'].items()):
            raise ValueError('recording mismatch')
        if (meta['source']['modified'] != ev.sha(root/'source/src/laserMapping.cpp')
                or meta['source']['header'] != ev.sha(root/'source/src/offline_filter_trace.hpp')):
            raise ValueError('wrong replay instrumentation')
        data[lane] = dict(manifest=ev.sha(root/lane/'manifest.json'))
        for mode in MODES:
            summary, rows = compare(root/lane/mode, mode, meta)
            data[lane][mode] = summary
            all_rows.extend(rows)
            print(lane, mode, summary['samples'], 'max speed error mm/s',
                  round(1000*summary['max_speed_error'], 6), 'late above', summary['late_above'])
    output.mkdir()
    with (output/'stages.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=all_rows[0])
        writer.writeheader()
        writer.writerows(all_rows)
    (output/'summary.json').write_text(json.dumps(data, indent=2, allow_nan=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    analyze(args.root, args.output)
