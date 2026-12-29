#!/usr/bin/env python3
"""Assign each R/v5 scan correction to its actual point-to-plane residuals."""
import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import median

import analyze_rest_evidence as ev
from prepare_filter_trace import MODES


def pitch_delta(before, after):
    # y component of log(R_before.T R_after), matching the filter's right reset.
    def entry(i, j):
        return sum(before[3*k+i]*after[3*k+j] for k in range(3))
    theta = math.acos(max(-1., min(1., (sum(entry(i, i) for i in range(3))-1)/2)))
    return .5*(entry(0, 2)-entry(2, 0))*(theta/math.sin(theta) if theta else 1.)


def gain_times_residual(posterior, index, h, residual, noise):
    # P_after = P_before - K H P_before, hence P_after H.T = K R.
    # Only columns 0..11 have nonzero measurement derivatives.
    row = posterior[24*index:24*index+12]
    return math.fsum(a*b for a, b in zip(row, h, strict=True))*residual/noise


def spreads(points):
    """Principal RMS widths of the centered five-neighbor cloud, descending."""
    if len(points) != 15 or not all(map(math.isfinite, points)):
        raise ValueError('expected five finite XYZ neighbors')
    axes = []
    for k in range(3):
        samples = points[k::3]
        center = sum(samples)/5
        axes.append([x-center for x in samples])

    def cov(i, j):
        return sum(a*b for a, b in zip(axes[i], axes[j]))/5

    # Closed form eigenvalues of the real symmetric 3x3 covariance.
    mean = sum(cov(i, i) for i in range(3))/3
    a, b, c = (cov(i, i)-mean for i in range(3))
    d, e, f = cov(0, 1), cov(0, 2), cov(1, 2)
    scale = math.sqrt((a*a+b*b+c*c+2*(d*d+e*e+f*f))/6)
    if not scale:
        return (math.sqrt(mean),)*3
    det = a*b*c + 2*d*e*f - a*f*f - b*e*e - c*d*d
    angle = math.acos(max(-1., min(1., det/(2*scale**3))))/3
    high = mean+2*scale*math.cos(angle)
    low = mean+2*scale*math.cos(angle+2*math.pi/3)
    return tuple(math.sqrt(max(0., v)) for v in (high, 3*mean-high-low, low))


def analyze(directory, meta):
    if ev.sha(directory/'trace.txt') != meta['trace']:
        raise ValueError('measurement tracing changed filter state')
    scans, predictions = {}, {}
    with (directory/'trace.txt').open() as f:
        for line in f:
            stamp, stage, weight, *values = line.split()
            t = int(stamp)
            if stage == 'predict':
                predictions[t] = [float(x) for x in values[:18]]
            if stage == 'scan':
                scans[t] = float(weight), list(map(float, values))
    totals = defaultdict(lambda: [0., 0.])
    groups = defaultdict(list)
    with (directory/'matches.txt').open() as f, (directory/'neighbors.txt').open() as neighbors:
        previous = None
        for line, support in zip(f, neighbors, strict=True):
            stamp, *fields = line.split()
            t = int(stamp)
            index = index+1 if previous == t else 0
            previous = t
            boundary, number, *xyz = support.split()
            if boundary != stamp or int(number) != index:
                raise ValueError('misaligned neighborhood')
            noise, x, y, z, residual, *h = map(float, fields)
            weight, state = scans[t]
            cov = state[24:]
            pitch, bias = (gain_times_residual(cov, i, h, residual, noise/weight)
                           for i in (4, 16))
            if not all(map(math.isfinite, (pitch, bias, x, y, z))):
                raise ValueError('nonfinite contribution')
            totals[t][0] += pitch
            totals[t][1] += bias
            if meta['start'] < t <= meta['stop']:
                distance = math.hypot(x, y, z)
                height = 'below' if z < -.05 else 'above' if z > .05 else 'level'
                normal = 'xyz'[max(range(3), key=lambda j: abs(h[j]))]
                band = 'near' if distance < 2 else 'mid' if distance < 6 else 'far'
                widths = spreads(list(map(float, xyz)))
                groups[height, normal, band].append((pitch, bias, residual, h[4], distance, *widths))
    if set(totals) != set(scans):
        raise ValueError('missing match group')
    errors = []
    for t, (pitch, bias) in totals.items():
        predicted = predictions[t]
        after = scans[t][1]
        errors.append((abs(pitch-pitch_delta(predicted[6:15], after[6:15])),
                       abs(bias-(after[16]-predicted[16]))))
    worst = tuple(map(max, zip(*errors)))
    if max(worst) > 1e-9:
        raise ValueError(f'unaccounted scan corrections {worst}')
    rows = []
    for (height, normal, band), group in sorted(groups.items()):
        pitch, bias, residual, arm, distance, major, minor, thickness = zip(*group)
        rows.append(dict(height=height, normal=normal, band=band, count=len(group),
                         pitch_rad=math.fsum(pitch), bias_radps=math.fsum(bias),
                         absolute_pitch_rad=math.fsum(map(abs, pitch)),
                         mean_abs_residual_m=math.fsum(map(abs, residual))/len(group),
                         mean_abs_pitch_arm_m=math.fsum(map(abs, arm))/len(group),
                         mean_range_m=math.fsum(distance)/len(group),
                         major_median_m=median(major), minor_median_m=median(minor),
                         thickness_median_m=median(thickness),
                         median_width_ratio=median(b/a if a else 0 for a, b in zip(major, minor)),
                         median_thickness_ratio=median(c/b if b else 0 for b, c in zip(minor, thickness))))
    return rows, dict(scans=len(scans), max_pitch_error=worst[0], max_bias_error=worst[1],
                      matches=ev.sha(directory/'matches.txt'), neighbors=ev.sha(directory/'neighbors.txt'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    results = ev.read(args.root/'analysis/summary.json')
    report = dict(script=ev.sha(Path(__file__)))
    table = []
    for lane in ('M', 'Y'):
        report[lane] = {}
        for mode in MODES:
            groups, info = analyze(args.root/'support'/lane/mode, results[lane][mode])
            report[lane][mode] = info
            table.extend(dict(lane=lane, mode=mode, **row) for row in groups)
            print(lane, mode, 'points', sum(r['count'] for r in groups),
                  'max pitch closure error', info['max_pitch_error'])
    args.out.mkdir()
    (args.out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    with (args.out/'groups.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=table[0])
        writer.writeheader()
        writer.writerows(table)


if __name__ == '__main__':
    main()
