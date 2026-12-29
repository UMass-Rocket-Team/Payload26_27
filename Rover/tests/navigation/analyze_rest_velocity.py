#!/usr/bin/env python3
"""Velocity-only sensitivity at recorded rest decisions. No ROS or command output."""
import argparse
import csv
import json
import math
from pathlib import Path

import analyze_gravity_baseline as gravity
import analyze_rest_evidence as ev
from analyze_rest_evidence import LINEAR, MS, by_stamp, csv_rows, read, sha, ticks

DT = .001
Q = .1  # mapping.acc_cov_input in point_lio.yaml
WEIGHT = .98  # rover_wheel_measurement.hpp
ZERO = (0., 0., 0.)


def correct(v, p, variance):
    """Isotropic velocity block of covariance intersection, without cross terms."""
    if not all(map(math.isfinite, (*v, p, variance))) or min(p, variance) <= 0:
        raise ValueError('bad velocity or variance')
    prior, noise = p/WEIGHT, variance/(1-WEIGHT)
    k = prior/(prior+noise)
    posterior = (1-k)**2*prior + k*k*noise
    if (math.hypot(*v) > .25 or k*math.hypot(*v) > .15
            or not 0 < posterior <= 1e3 or not 0 < k < 1):
        return v, p, 0.
    return tuple((1-k)*x for x in v), posterior, k


def integrate(acc, headings, start, end, first, means, variances, aid):
    """Integrate once per ms. A past calibration never authorizes a later correction."""
    if first > start or first != min(means) or means.keys() != variances.keys():
        raise ValueError('inconsistent rest references')
    base, p = means[first], variances[first]
    if not math.isfinite(p) or p <= 0:
        raise ValueError('bad initial variance')
    v = ZERO
    c, s = 1., 0.
    trace, events = {}, {}
    for t in ticks(start, end):
        dx, dy, dz = (a-b for a, b in zip(acc[t], base, strict=True))
        v = v[0]+DT*(c*dx-s*dy), v[1]+DT*(s*dx+c*dy), v[2]+DT*dz
        if not all(map(math.isfinite, v)):
            raise ValueError('nonfinite velocity')
        p += Q*DT**2
        if t in means:
            refresh = True
            if aid:
                before, prior = math.hypot(*v), p
                v, p, gain = correct(v, p, variances[t])
                events[t] = dict(before=before, after=math.hypot(*v), gain=gain,
                                 prior=prior, variance=variances[t], posterior=p)
                refresh = gain > 0
            if refresh:
                base = means[t]
        trace[t] = v
        if t in headings:
            yaw = headings[t]
            c, s = math.cos(yaw), math.sin(yaw)
    return trace, events


def rotate(sample, q, rate):
    """Advance the body-to-initial rotation by one measured body rate, then rotate."""
    x, y, z, w = q
    angle = math.hypot(*rate)*DT
    if not math.isfinite(angle):
        raise ValueError('invalid angular velocity')
    scale = DT*math.sin(angle/2)/angle if angle else DT/2
    i, j, k = (r*scale for r in rate)
    h = math.cos(angle/2)
    product = (w*i+h*x+y*k-z*j, w*j+h*y+z*i, w*k+h*z+x*j-y*i, w*h-x*i-y*j-z*k)
    norm = math.hypot(*product)
    x, y, z, w = q = tuple(a/norm for a in product)
    a, b, c = sample
    u, v, l = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*u+y*l-z*v, b+w*v+z*u-x*l, c+w*l+x*v-y*u), q


def short_predictions(acc, rates, headings, means, events, trace, end):
    """Start from each corrected estimate. End at next reference or first gyro gap."""
    missing = 0
    out = []
    for anchor, event in events.items():
        if not event['gain'] or anchor not in headings:
            continue
        yaw = headings[anchor]
        q = (0., 0., math.sin(yaw/2), math.cos(yaw/2))
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, z = means[anchor]
        base = (c*x-s*y, s*x+c*y, z)
        v = trace[anchor]
        for t in ticks(anchor, min(end, anchor+273*MS)):
            if t not in rates:
                missing += 1
                break
            rotated, q = rotate(acc[t], q, rates[t])
            v = tuple(e+DT*(a-b) for e, a, b in zip(v, rotated, base))
            if t in headings:
                control = events[t]['before'] if t in events else math.hypot(*trace[t])
                out.append(dict(anchor_ns=anchor, stamp_ns=t, heading=control,
                                gyro=math.hypot(*v)))
            if t in events:
                break
    return out, missing


def slope(bias, aid, step=False):
    """Repeat the changing pitch trial, followed by a second departure at 3 s."""
    acc, previous, q = {}, 0., (0., 0., 0., 1.)
    for ms in range(1, 3201):
        pitch = math.radians(.3)*max(0., min(1., (ms-600)/500))
        ax = .75 if 300 < ms <= 500 or ms > 3000 else -.75 if 1500 < ms <= 1700 else 0.
        x, y, z = gravity.rotate_y((ax, 0., ev.G), -pitch)
        raw = x+(gravity.BIAS if step and ms >= 1000 else 0.), y, z
        if bias is not None:
            raw, q = rotate(raw, q, (0., (pitch-previous)/DT+bias, 0.))
        previous = pitch
        acc[ms*MS] = raw
    # Supplied rest confirmations. Nothing authorizes a correction at cruise
    # or at departure, even though the last decision is only 1 ms old.
    means = {t: ev.force_window(acc, t-273*MS, t)[0] for t in (300*MS, 2000*MS, 3000*MS)}
    var = dict.fromkeys(means, ev.REST_SIGMA**2)
    trace, events = integrate(acc, {}, 300*MS, 3200*MS, 300*MS, means, var, aid)
    return dict(cruise=trace[1400*MS], stopped=trace[2000*MS], last_rest=trace[3000*MS],
                first_ms=trace[3001*MS], restarted=trace[3200*MS],
                crossing_ms=next((ms for ms in range(1, 201)
                                  if math.hypot(*trace[(3000+ms)*MS]) > LINEAR), None),
                gains=[r['gain'] for r in events.values()])


def replay(label, item, controls):
    folder = Path(item['path'])
    for name, expected in item['files'].items():
        if sha(folder/name) != expected:
            raise ValueError(f'changed recording {folder/name}')
    parameters = folder/'estimator-parameters.json'
    raw = read(parameters)
    values = dict(zip(raw['names'], raw['response']['values'], strict=True))
    if (values['mapping.acc_cov_input']['double_value'] != Q
            or values['mapping.imu_time_inte']['double_value'] != DT
            or not values['use_imu_as_input']['bool_value']
            or not values['prop_at_freq_of_imu']['bool_value']):
        raise ValueError('unexpected IMU propagation settings')
    phases = {p['name']: p['ros_ns'] for p in read(folder/'summary.json')['phases']}
    start, end = phases['validation_start'], phases['validation_end']
    lane = 'zero_request' in phases
    acc = {t: r['acceleration'] for t, r in by_stamp(read(folder/'native_imu.json')).items()}
    headings = {}
    for row in read(folder/'full_odometry.json'):
        if start < row['stamp_ns'] <= end:
            t = round(row['stamp_ns']/MS)*MS
            if abs(t-row['stamp_ns']) > 1 or t in headings:
                raise ValueError('ambiguous odometry alignment')
            headings[t] = gravity.yaw(row)
    updates = by_stamp((r for r in csv_rows(folder/'wheel-aid.csv') if r['event'] == 'update'))
    updates = {int(t): r for t, r in updates.items()}
    fits = list(csv_rows(folder/'geometry.csv'))
    first, means = gravity.references(acc, fits, updates, start, end)
    var = {t: float(updates[t]['variance']) for t in means}

    def trial(stream, refs, aid):
        return integrate(stream, headings, start, end, first, refs,
                         {t: var[t] for t in refs}, aid)

    trace, events = trial(acc, means, True)
    methods = dict(refreshed=trial(acc, means, False)[0], corrected=trace)
    details = dict(samples=len(headings), updates=len(events), parameters_sha=sha(parameters))
    predictions = []
    if lane:
        biased = {t: (x+(gravity.BIAS if t >= start+1000*MS else 0.), y, z)
                  for t, (x, y, z) in acc.items()}
        initial, refs = gravity.references(biased, fits, updates, start, end)
        if initial != first or refs.keys() != means.keys():
            raise ValueError('perturbed rest schedule changed')
        methods['step_refreshed'] = trial(biased, refs, False)[0]
        methods['step_corrected'], other = trial(biased, refs, True)
        # Stress the first opportunity after the longest interval without a
        # rest update. Choose from timestamps only, without physical labels.
        times = [start, *events]
        _, omitted = max(zip(times, times[1:]), key=lambda pair: pair[1]-pair[0])
        details['omitted_ns'] = omitted
        reduced = {t: v for t, v in refs.items() if t != omitted}
        methods['step_omit_one'] = trial(biased, reduced, True)[0]
        for t, event in events.items():
            event.update({'step_'+k: v for k, v in other[t].items()})
            # Single-update comparison with the same incoming speed. The
            # reduced model's uncertainty is not the filter's covariance.
            before = tuple(float(updates[t]['before_'+axis]) for axis in 'xyz')
            isolated, _, gain = correct(before, event['prior'], var[t])
            event.update(recorded_before=math.hypot(*before),
                         recorded_after=gravity.speed(updates[t], 'after'),
                         isolated_after=math.hypot(*isolated), isolated_gain=gain)
        gyro = {t: r['angular_velocity'] for t, r in by_stamp(read(folder/'imu.json')).items()}
        predictions, count = short_predictions(acc, gyro, headings, means, events, trace, end)
        details.update(gyro_sha=sha(folder/'imu.json'), interrupted=count,
                       gyro_missing=sum(t not in gyro for t in ticks(start, end)))
    # Evaluation starts here. Neither truth nor a previous speed prediction
    # determines the timing, weight or availability of an update.
    truth = ev.physical_rates(folder, start, end)
    for row in predictions:
        row.update(run=label, physical=truth[row['stamp_ns']][0])
    rows = []
    for t in sorted(headings):
        speeds = {key: math.hypot(*data[t]) for key, data in methods.items()}
        old = controls.pop((label, t))
        for k in ('refreshed', 'step_refreshed') if lane else ('refreshed',):
            if not math.isclose(float(old[k]), speeds[k], abs_tol=1e-12, rel_tol=0.):
                raise ValueError('control mismatch')
        rows.append(dict(run=label, stamp_ns=t, physical=truth[t][0],
                         late=lane and t >= phases['zero_request']+1000*MS, **speeds))
    changes = [dict(run=label, stamp_ns=t, physical=truth[t][0], angular=truth[t][1], **r)
               for t, r in events.items()]
    if lane:
        zero = phases['zero_request']
        details['first_rest_after_zero_ms'] = next(((t-zero)/MS for t in events if t >= zero), None)
        crossing = next(t for t, (speed, _) in truth.items() if speed > LINEAR)
        for k, data in methods.items():
            late = [r[k] for r in rows if r['late']]
            first_high = next((t for t, v in data.items() if math.hypot(*v) > LINEAR), None)
            delta = None if first_high is None else (first_high-crossing)/MS
            details[k] = dict(late_peak=max(late), late_above=sum(v > LINEAR for v in late),
                              departure_delta_ms=delta,
                              missed=sum(r[k] <= LINEAR < r['physical'] for r in rows),
                              false_high=sum(r['physical'] <= LINEAR < r[k] for r in rows))
    return rows, changes, predictions, details


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('choose a fresh directory')
    manifest = read(args.evidence/'summary.json')
    previous = read(args.baseline/'summary.json')
    if (previous['previous'] != sha(args.evidence/'summary.json')
            or previous['script'] != sha(Path(gravity.__file__))
            or manifest['script'] != sha(Path(ev.__file__))):
        raise ValueError('previous analysis changed')
    report = dict(script=sha(Path(__file__)), previous=sha(args.baseline/'summary.json'),
                  controls={}, runs={})
    controls = {}
    for name in ('lanes.csv', 'stationary.csv'):
        report['controls'][name] = sha(args.baseline/name)
        for row in csv_rows(args.baseline/name):
            key = row['run'], int(row['stamp_ns'])
            if key in controls:
                raise ValueError('duplicate control')
            controls[key] = row
    tables = {name: [] for name in ('lanes', 'stationary', 'lane_updates',
                                    'stationary_updates', 'gyro_segments')}
    for label, item in manifest['inputs'].items():
        samples, events, predictions, details = replay(label, item, controls)
        lane = 'step_corrected' in details
        tables['lanes' if lane else 'stationary'].extend(samples)
        tables['lane_updates' if lane else 'stationary_updates'].extend(events)
        tables['gyro_segments'].extend(predictions)
        report['runs'][label] = details
    if controls:
        raise ValueError('unmatched control samples')
    report['counts'] = {key: len(rows) for key, rows in tables.items()}
    late = [r for r in tables['lanes'] if r['late']]
    report['late_samples'] = len(late)
    report['late_above'] = {key: sum(r[key] > LINEAR for r in late)
                            for key in ('refreshed', 'corrected', 'step_refreshed',
                                        'step_corrected', 'step_omit_one')}
    report['rest_above'] = {key: sum(r[key] > LINEAR for r in tables['lane_updates'])
                            for key in ('recorded_before', 'recorded_after', 'isolated_after')}
    report['slope'] = {mode: slope(bias, aid, step) for mode, bias, aid, step in (
        ('no_gyro', None, False, False), ('no_gyro_corrected', None, True, False),
        ('ideal', 0., True, False), ('biased', .0001, False, True),
        ('biased_corrected', .0001, True, True))}
    args.output.mkdir()
    for name, rows in tables.items():
        with (args.output/(name+'.csv')).open('x', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    with (args.output/'summary.json').open('x') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(report['counts'], report['late_above'])


if __name__ == '__main__':
    main()
