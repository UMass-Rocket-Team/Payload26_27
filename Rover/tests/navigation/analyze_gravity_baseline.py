#!/usr/bin/env python3
"""Offline dynamic accelerometer reference. Never writes to a recording or ROS."""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import fmean

import analyze_rest_evidence as evidence
from analyze_rest_evidence import G, LINEAR, MS, REST_SIGMA, by_stamp, csv_rows, read, sha, ticks

BIAS = .001  # m/s², same synthetic forward bias as the previous replay
LEVEL = (0., 0., G)


def qualified_mean(acc, fit, update):
    """Use actual applied rest decisions, including the estimator's vetoes."""
    if not fit or not evidence.observation(update) or fit['valid'] != '1':
        return None
    a, b = int(fit['begin_ns']), int(fit['end_ns'])
    if (int(update['stamp_ns']) != b or not 270*MS <= b-a <= 450*MS
            or int(fit['receipt_end_ns']) - int(fit['receipt_begin_ns']) < 200*MS):
        return None
    mean, _, _ = evidence.force_window(acc, a, b)
    spread = math.hypot(*(max(axis)-min(axis)
                          for axis in zip(*(acc[t] for t in ticks(a, b)))))
    return mean if spread * ((b-a)*1e-9) <= REST_SIGMA else None


def references(acc, fits, updates, start, end):
    means = {}
    previous = 0
    for fit in fits:
        a, b = int(fit['begin_ns']), int(fit['end_ns'])
        if b > end:
            break
        if a < previous:
            raise ValueError('overlapping registration windows')
        previous = b
        mean = qualified_mean(acc, fit, updates.get(b))
        if mean is not None:
            means[b] = mean
    # A prior calibration is not a fresh rest decision. Do not infer rest
    # from the first future interval if a pre-window reference is missing.
    initial = max((t for t in means if t <= start), default=None)
    if initial is None:
        raise ValueError('missing pre-window rest reference')
    return initial, {t: v for t, v in means.items() if t >= initial}


def yaw(sample):
    i, j, k, w = sample['quaternion']
    return math.atan2(2*(w*k+i*j), 1-2*(j*j+k*k))


def predict(acc, odom, start, end, initial, means, refresh=True):
    """Estimate in fixed horizontal axes. Update the reference only going forward."""
    if initial > start:
        raise ValueError('future initial reference')
    x = y = z = 0.
    c, s = 1., 0.
    base = means[initial]
    for t in ticks(start, end):
        ax, ay, az = acc[t]
        if not all(map(math.isfinite, (ax, ay, az))):
            raise ValueError(f'invalid acceleration at {t}')
        dx = ax - base[0]
        dy = ay - base[1]
        x += .001*(c*dx - s*dy)
        y += .001*(s*dx + c*dy)
        z += .001*(az - base[2])
        if t in odom:
            yield t, math.hypot(x, y, z)
            angle = yaw(odom[t])
            c, s = math.cos(angle), math.sin(angle)
        if refresh and t in means:
            base = means[t]


def speed(row, prefix):
    return math.hypot(*(float(row[prefix+'_'+axis]) for axis in 'xyz'))


def boundary_rows(label, acc, odom, means, updates, start, end):
    """From each published sample predict one scan ahead with the last rest vector."""
    anchor = max(t for t in means if t <= start)
    previous = None
    for t, sample in sorted(odom.items()):
        published = math.hypot(*sample['linear'])
        update = updates.get(t)
        if update and not math.isclose(published, speed(update, 'after'), abs_tol=1e-9):
            raise ValueError(f'pre/post journal mismatch at {label} {t}')
        if previous is not None:
            # Use the previous heading for a single step. The 3D norm is
            # invariant to a common yaw rotation of velocity and acceleration.
            v = odom[previous]['linear']
            velocity = [v[i] + .001*math.fsum(acc[k][i] - means[anchor][i]
                                               for k in ticks(previous, t))
                        for i in range(3)]
            predicted = math.hypot(*velocity)
            prior = updates.get(previous)
            projected = None
            if previous == anchor and prior and int(prior.get('balance_ns') or 0):
                # Only the first step after a measured balance correction has
                # a known starting force residual. Never reuse it after a scan.
                for i, axis in enumerate('xyz'):
                    if not math.isclose(float(prior['a'+axis]), means[anchor][i], abs_tol=1e-10):
                        raise ValueError('journal and independent reference differ')
                dt = (t-previous)*1e-9
                projected = math.hypot(*(velocity[i]+dt*float(prior['post_a'+axis])
                                         for i, axis in enumerate('xyz')))
            before = speed(update, 'before') if update else published
            yield dict(run=label, stamp_ns=t, previous_ns=previous, reference_ns=anchor,
                       previous_mps=math.hypot(*v), predicted_mps=predicted,
                       before_aid_mps=before, published_mps=published,
                       with_residual_mps=projected, before_minus_prediction_mps=before-predicted,
                       aid_change_mps=published-before,
                       event=update['reason'] if update else 'no wheel update')
        previous = t
        if t in means:
            anchor = t


def replay(label, item):
    folder = Path(item['path'])
    for name, expected in item['files'].items():
        if sha(folder/name) != expected:
            raise ValueError(f'changed recording {folder/name}')
    phases = {p['name']: p['ros_ns'] for p in read(folder/'summary.json')['phases']}
    start, end = phases['validation_start'], phases['validation_end']
    acc = {k: r['acceleration'] for k, r in by_stamp(read(folder/'native_imu.json')).items()}
    odom = {}
    for row in read(folder/'full_odometry.json'):
        if start < row['stamp_ns'] <= end:
            t = round(row['stamp_ns']/MS)*MS
            if abs(t-row['stamp_ns']) > 1 or t in odom:
                raise ValueError('ambiguous odometry alignment')
            odom[t] = row
    updates = by_stamp((r for r in csv_rows(folder/'wheel-aid.csv') if r['event'] == 'update'))
    updates = {int(t): row for t, row in updates.items()}
    fits = list(csv_rows(folder/'geometry.csv'))
    first, means = references(acc, fits, updates, start, end)
    def estimate(stream, refs, refresh):
        return dict(predict(stream, odom, start, end, first, refs, refresh))

    results = dict(first_only=estimate(acc, means, False), refreshed=estimate(acc, means, True))
    if 'zero_request' in phases:
        results['fixed'] = estimate(acc, {first: LEVEL}, False)
        # Remeasure each reference from the perturbed samples, keeping the
        # original recorded decisions fixed. This is an offline sensitivity.
        for onset in (0, start + 1000*MS):
            biased = {t: (x + (BIAS if t >= onset else 0.), y, z)
                      for t, (x, y, z) in acc.items()}
            initial, refs = references(biased, fits, updates, start, end)
            if initial != first or refs.keys() != means.keys():
                raise ValueError('perturbation changed the reference schedule')
            if onset == 0:
                results['constant_bias'] = estimate(biased, refs, True)
            else:
                results['step_first'] = estimate(biased, refs, False)
                results['step_refreshed'] = estimate(biased, refs, True)
    boundaries = list(boundary_rows(label, acc, odom, means, updates, start, end))
    # Ground truth is introduced only after prediction.
    rates = evidence.physical_rates(folder, start, end)
    samples = []
    for t, sample in sorted(odom.items()):
        samples.append(dict(run=label, stamp_ns=t, physical=rates[t][0],
                            published=math.hypot(*sample['linear']),
                            late='zero_request' in phases and t >= phases['zero_request']+1000*MS,
                            **{name: values[t] for name, values in results.items()}))
    for row in boundaries:
        row['physical_mps'] = rates[row['stamp_ns']][0]
        row['stationary_step'] = all(rates[t][0] <= evidence.WHEEL_LIMIT and rates[t][1] <= .003
                                     for t in ticks(row['previous_ns'], row['stamp_ns']))
    used = [dict(run=label, stamp_ns=t, initial=t == first, ax=x, ay=y, az=z)
            for t, (x, y, z) in means.items()]
    return samples, boundaries, used

def rotate_y(vector, angle):
    x, y, z = vector
    c, s = math.cos(angle), math.sin(angle)
    return c*x+s*z, y, -s*x+c*z


def slope_trial(changing, gyro_bias=None):
    """Synthetic pitch-only rotation about an IMU moving horizontally.

    The IMU moves at 0.15 m/s between a 200 ms acceleration and braking.
    Two ideal rest confirmations are supplied explicitly. No rate samples
    from the incomplete gyro observer are synthesized for real recordings.
    """
    angle = math.radians(.3)
    estimate = previous = 0.
    acc, odom = {}, {}
    for ms in range(1, 3001):
        pitch = angle * max(0., min(1., (ms-600)/500)) if changing else angle
        ax = .75 if 300 < ms <= 500 else -.75 if 1500 < ms <= 1700 else 0.
        sample = rotate_y((ax, 0., G), -pitch)
        if gyro_bias is not None:
            rate = (pitch-previous)*1000 if ms > 1 else 0.
            estimate += .001*(rate + gyro_bias)
            sample = rotate_y(sample, estimate)
        previous = pitch
        acc[ms*MS] = sample
        odom[ms*MS] = dict(quaternion=(0., 0., 0., 1.))
    first = 300*MS
    means = {t: evidence.force_window(acc, t-273*MS, t)[0] for t in (first, 2000*MS)}
    modes = {'fixed': ({first: LEVEL}, False), 'first_only': (means, False),
             'refreshed': (means, True)}
    out = {}
    for mode, (refs, refresh) in modes.items():
        speeds = dict(predict(acc, odom, first, 3000*MS, first, refs, refresh))
        out[mode] = dict(cruise=speeds[1400*MS], at_relearn=speeds[2000*MS],
                         one_second_later=speeds[3000*MS])
    return out


def compare_predictions(rows):
    measured = [r for r in rows if r['with_residual_mps'] is not None]
    static = [r for r in measured if r['stationary_step']]
    result = dict(available=len(measured), stationary=len(static))
    for key in ('predicted_mps', 'with_residual_mps'):
        if static:
            result[key] = dict(
                mae=fmean(abs(r[key] - r['before_aid_mps']) for r in static),
                missed_high=sum(r[key] <= LINEAR < r['before_aid_mps'] for r in static),
                false_high=sum(r['before_aid_mps'] <= LINEAR < r[key] for r in static))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('previous', type=Path, help='rest evidence analysis directory')
    parser.add_argument('output', type=Path, help='fresh output directory')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('choose a new output directory')
    manifest = read(args.previous/'summary.json')
    if sha(Path(evidence.__file__)) != manifest['script']:
        raise ValueError('previous analysis code changed')
    control = {(r['run'], int(r['stamp_ns'])): float(r['yaw_mps'])
               for r in csv_rows(args.previous/'speeds.csv')}
    report = dict(script=sha(Path(__file__)), previous=sha(args.previous/'summary.json'),
                  control=sha(args.previous/'speeds.csv'), runs={})
    lanes, stationary, boundaries, anchors = [], [], [], []
    for label, item in manifest['inputs'].items():
        samples, steps, used = replay(label, item)
        boundaries.extend(steps)
        anchors.extend(used)
        result = dict(samples=len(samples), refreshes=len(used)-1)
        if 'fixed' in samples[0]:
            for row in samples:
                if abs(control.pop((label, row['stamp_ns']))-row['fixed']) > 1e-12:
                    raise ValueError('fixed control mismatch')
            lanes.extend(samples)
            for method in ('published', 'fixed', 'first_only', 'refreshed',
                           'constant_bias', 'step_first', 'step_refreshed'):
                late = [r[method] for r in samples if r['late']]
                result[method] = dict(late_peak=max(late), late_above=sum(v > LINEAR for v in late),
                                      mae=fmean(abs(r[method]-r['physical']) for r in samples))
        else:
            stationary.extend(samples)
            result['refreshed_peak'] = max(r['refreshed'] for r in samples)
        report['runs'][label] = result
    if control:
        raise ValueError('missing control samples')
    report['next_scan'] = compare_predictions([r for r in boundaries if '/' not in r['run']])
    report['late_samples'] = sum(r['late'] for r in lanes)
    report['late_above'] = {key: sum(r['late'] and r[key] > LINEAR for r in lanes)
                            for key in ('first_only', 'refreshed', 'constant_bias',
                                        'step_first', 'step_refreshed', 'published')}
    report['synthetic'] = dict(constant_slope=slope_trial(False), changing=slope_trial(True),
                               ideal_pitch_rate=slope_trial(True, 0.),
                               biased_pitch_rate=slope_trial(True, .0001))
    args.output.mkdir()
    for name, rows in [('lanes', lanes), ('stationary', stationary),
                       ('boundaries', boundaries), ('references', anchors)]:
        with (args.output/(name+'.csv')).open('x', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
    with (args.output/'summary.json').open('x') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(f'{len(lanes)} lane samples, {len(stationary)} stationary samples, '
          f'{len(boundaries)} adjacent published pairs, {len(anchors)} references')


if __name__ == '__main__':
    main()
