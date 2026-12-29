#!/usr/bin/env python3
"""Offline comparison of rest evidence and fixed gravity subtraction on saved runs.

Uses the recorded wheel-aid decision, including its original availability vetoes.
The native accelerometer stream is complete where the observer's ROS copy can
have holes. Physical motion is used exclusively for scoring.
"""
import argparse
import csv
import hashlib
import json
import math
import struct
from bisect import bisect_left, bisect_right
from pathlib import Path

MS = 1_000_000
G = 9.8
REST_SIGMA = .001
WHEEL_LIMIT = .0001
LINEAR = .01
ANGULAR = .03


def read(path):
    return json.loads(path.read_text())


def csv_rows(path):
    with path.open() as stream:
        yield from csv.DictReader(stream)


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def by_stamp(records, field='stamp_ns'):
    data = {}
    for r in records:
        t = r[field]
        if t in data:
            raise ValueError(f'duplicate stamp {t}')
        data[t] = r
    return data


def ticks(start, end):
    if end <= start or (end-start) % MS:
        raise ValueError('expected a positive whole number of 1 ms samples')
    return range(start+MS, end+1, MS)


def force_window(acc, start, end):
    samples = [acc[t] for t in ticks(start, end)]
    if any(len(a) != 3 or not all(map(math.isfinite, a)) for a in samples):
        raise ValueError('invalid accelerometer sample')
    mean = tuple(math.fsum(axis)/len(samples) for axis in zip(*samples))
    peak = max(abs(math.hypot(*a)-G) for a in samples)
    # An offline diagnostic using the existing rest velocity uncertainty
    # as a scale. This is not a bound on the true change in speed.
    return mean, peak, peak * ((end-start)*1e-9) <= REST_SIGMA


def wheel_bound(wheels, start, end):
    # Independent check on saved messages, in acquisition time only.
    # Missing observer coverage is unknown, never a zero measurement.
    if not wheels or wheels[0]['stamp_ns'] > start or wheels[-1]['stamp_ns'] < end:
        return None
    if any(not 0 < b['stamp_ns']-a['stamp_ns'] <= 20*MS for a, b in zip(wheels, wheels[1: ])):
        return None
    names = set(wheels[0]['names'])
    if len(names) != 12 or any(len(w['velocity']) != 12 or len(w['names']) != 12
                               or set(w['names']) != names for w in wheels):
        return None
    speeds = [.0275*abs(x) for w in wheels for x in w['velocity']]
    if not all(map(math.isfinite, speeds)):
        return None
    return max(speeds)


def physical_rates(folder, start, end):
    rates = {}
    prev = None
    for row in csv_rows(folder/'physics.csv'):
        stamp = round(float(row['stamp'])*1e9)
        if stamp > end:
            break
        if stamp < start:
            continue
        xyz = [float(row[k]) for k in ('x', 'y', 'z')]
        q = [float(row['q'+k]) for k in 'xyzw']
        if not all(map(math.isfinite, xyz+q)) or abs(math.hypot(*q)-1) > 1e-6:
            raise ValueError(f'invalid physical pose at {stamp}')
        if prev:
            t, p, r = prev
            if stamp-t != MS:
                raise ValueError(f'physics gap at {stamp}')
            chord = min(math.dist(q, r), math.dist(q, [-v for v in r]))
            rates[stamp] = math.dist(xyz, p)*1000, 4000*math.asin(chord/2)
        prev = stamp, xyz, q
    if len(rates) != len(ticks(start, end)):
        raise ValueError('incomplete physical window')
    return rates


def fixed_velocity(acc, start, end, initial=(0., 0., 0.), baseline=(0., 0., G)):
    # Deliberately assume the body axes stay fixed throughout the integration.
    # Retain sign in all three axes. No command, orientation, or truth input.
    v = list(initial)
    for t in ticks(start, end):
        for i in range(3):
            v[i] += .001*(acc[t][i]-baseline[i])
        yield t, math.hypot(*v)


def observation(row):
    return bool(row and row['event'] == 'update' and row['kind'] == '2'
                and row['reason'] == 'qualified rest')


def cloud_points(folder, row):
    """Only the recorded little-endian PointCloud2 layout. Ignore CDR padding."""
    data = (folder/'raw-clouds'/row['file']).read_bytes()
    if hashlib.sha256(data).hexdigest() != row['sha256'] or data[:4] != b'\x00\x01\x00\x00':
        raise ValueError('unexpected CDR header or changed recording')
    sec, ns, length = struct.unpack_from('<iII', data, 4)
    if sec*10**9+ns != row['stamp_ns'] or data[16:16+length] != b'lidar_link\0':
        raise ValueError('unexpected scan header')
    offset = (16+length+3) & ~3
    height, width, count = struct.unpack_from('<III', data, offset)
    offset += 12
    fields = {}
    for _ in range(count):
        length, = struct.unpack_from('<I', data, offset)
        name = data[offset+4: offset+4+length]
        offset = (offset+4+length+3) & ~3
        fields[name] = struct.unpack_from('<IB3xI', data, offset)
        offset += 12
    for i, name in enumerate((b'x\0', b'y\0', b'z\0')):
        if fields[name] != (4*i, 7, 1):
            raise ValueError('unexpected coordinate field')
    big, step, stride, size = struct.unpack_from('<B3xIII', data, offset)
    offset += 16
    if big or step != 32 or stride != width*step or size != height*stride or len(data) != offset+size+1:
        raise ValueError('unexpected PointCloud2 layout')
    return [xyz for xyz in struct.iter_unpack('<fff20x', data[offset: -1])
            if .5 < math.hypot(*xyz) < 15]


def yaw_velocity(acc, odom, start, end, x_bias=0.):
    """Flat-ground estimate using the last stamped yaw, independent of wall timing."""
    x = y = z = 0.
    c, s = 1., 0.
    for t in ticks(start, end):
        ax, ay, az = acc[t]
        ax += x_bias
        x += .001*(c*ax-s*ay)
        y += .001*(s*ax+c*ay)
        z += .001*(az-G)
        if t in odom:
            yield t, (x, y, z)
            i, j, k, w = odom[t]['quaternion']
            yaw = math.atan2(2*(w*k+i*j), 1-2*(j*j+k*k))
            c, s = math.cos(yaw), math.sin(yaw)


def trial(folder, label, manifest):
    files = ('summary.json', 'geometry.csv', 'wheel-aid.csv', 'native_imu.json',
             'joint_states.json', 'physics.csv', 'full_odometry.json', 'point_lio_sim.yaml',
             'cloud_manifest.json')
    manifest[label] = dict(path=str(folder), files={n: sha(folder/n) for n in files})
    phases = {p['name']: p['ros_ns'] for p in read(folder/'summary.json')['phases']}
    start, end = phases['validation_start'], phases['validation_end']
    if 'rover_wheel_aid.wheel_radius: 0.0275' not in (folder/'point_lio_sim.yaml').read_text():
        raise ValueError('unreviewed wheel geometry')
    acc = {t: r['acceleration'] for t, r in by_stamp(read(folder/'native_imu.json')).items()}
    wheels = read(folder/'joint_states.json')
    stamps = [w['stamp_ns'] for w in wheels]
    if stamps != sorted(stamps):
        raise ValueError('unordered wheels')
    events = list(csv_rows(folder/'wheel-aid.csv'))
    clouds = by_stamp(read(folder/'cloud_manifest.json'))
    fits = by_stamp((x for x in events if x['event'] == 'registration'))
    updates = by_stamp((x for x in events if x['event'] == 'update'))
    rates = physical_rates(folder, start, end)
    # Published floating-point scan times are rounded to within 1 ns of a tick.
    odom = {}
    for p in read(folder/'full_odometry.json'):
        if start < p['stamp_ns'] <= end:
            t = round(p['stamp_ns']/MS)*MS
            if abs(t-p['stamp_ns']) > 1 or t in odom:
                raise ValueError('ambiguous odometry alignment')
            odom[t] = p
    windows, propagation = [], []
    previous = start
    last_cloud = None
    for fit in csv_rows(folder/'geometry.csv'):
        a, b = int(fit['begin_ns']), int(fit['end_ns'])
        if a < start or b > end:
            continue
        if a < previous or not 270*MS <= b-a <= 450*MS:
            raise ValueError('unexpected registration window')
        first = last_cloud if last_cloud is not None and previous == a else cloud_points(folder, clouds[a])
        last_cloud = cloud_points(folder, clouds[b])
        identical = bool(first) and first == last_cloud
        previous = b
        mean, peak, quiet = force_window(acc, a, b)
        i = bisect_right(stamps, a)-1
        j = bisect_left(stamps, b)
        wheel = wheel_bound(wheels[max(0, i): j+1], a, b)
        reg = fits[str(b)]
        valid = reg['reason'] == 'valid' and fit['valid'] == '1'
        scan_quiet = valid and float(reg['speed'])+3*float(reg['variance']) < .002
        applied = observation(updates.get(str(b)))
        if applied and not valid:
            raise ValueError('rest without a valid registration')
        # Compare tests with physics only after evaluating the sensor evidence.
        speed, spin = zip(*(rates[t] for t in ticks(a, b)))
        state = ('rest' if max(speed) <= WHEEL_LIMIT and max(spin) <= .003 else
                 'moving' if max(speed) > LINEAR or max(spin) > ANGULAR else 'slow')
        windows.append(dict(run=label, begin_ns=a, end_ns=b, state=state,
                            min_mps=min(speed), max_mps=max(speed), peak_radps=max(spin),
                            initial_mps=speed[0], final_mps=speed[-1],
                            peak_norm_error_mps2=peak, magnitude_quiet=quiet, wheel_peak_mps=wheel,
                            fit_valid=valid, scan_speed_mps=float(reg['speed']) if valid else None,
                            scan_quiet=scan_quiet, identical_xyz=identical,
                            qualified_rest=applied, combined=quiet and applied,
                            estimate_mps=math.hypot(*odom[b]['linear']) if b in odom else None))
        if applied and b in odom:
            # Short open-loop prediction from the actual published velocity.
            # Stop before the next scheduled wheel update. Do not reset velocity.
            until = min(end, b+269*MS)
            if until <= b:
                continue
            for t, v in fixed_velocity(acc, b, until, odom[b]['linear'], mean):
                if t in odom:
                    propagation.append(dict(run=label, anchor_ns=b, stamp_ns=t,
                        start_mps=math.hypot(*odom[b]['linear']), predicted_mps=v,
                        published_mps=math.hypot(*odom[t]['linear']), physical_mps=rates[t][0],
                        rest_throughout=all(rates[s][0] <= WHEEL_LIMIT and rates[s][1] <= .003
                                            for s in ticks(b, t))))
    samples = []
    if 'zero_request' in phases:
        planar = dict(yaw_velocity(acc, odom, start, end))
        biased = dict(yaw_velocity(acc, odom, start, end, x_bias=.001))
        for t, v in fixed_velocity(acc, start, end):
            if t in odom:
                samples.append(dict(
                    run=label, stamp_ns=t, raw_mps=v, yaw_mps=math.hypot(*planar[t]),
                    yaw_xy_mps=math.hypot(*planar[t][:2]), biased_mps=math.hypot(*biased[t]),
                    published_mps=math.hypot(*odom[t]['linear']), physical_mps=rates[t][0],
                    late=t >= phases['zero_request']+1000*MS))
    return windows, propagation, samples


def summarize(rows):
    result = {}
    for state in ('rest', 'slow', 'moving'):
        group = [r for r in rows if r['state'] == state]
        result[state] = dict(
            total=len(group),
            magnitude=sum(r['magnitude_quiet'] for r in group),
            exact_xyz=sum(r['identical_xyz'] for r in group),
            scan_quiet=sum(r['scan_quiet'] for r in group),
            missing_wheels=sum(r['wheel_peak_mps'] is None for r in group),
            mag_and_wheels=sum(r['magnitude_quiet'] and r['wheel_peak_mps'] is not None
                               and r['wheel_peak_mps'] <= WHEEL_LIMIT for r in group),
            applied=sum(r['qualified_rest'] for r in group),
            combined=sum(r['combined'] for r in group),
            no_odom=sum(r['estimate_mps'] is None for r in group),
            high_after_rest=sum(r['qualified_rest'] and r['estimate_mps'] is not None
                                and r['estimate_mps'] > LINEAR for r in group))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('repair', type=Path, help='R artifact directory')
    parser.add_argument('baseline', type=Path, help='L artifact directory')
    parser.add_argument('output', type=Path, help='new directory only')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('output already exists, choose a new directory')
    runs = {'L': args.baseline/'first-lane'}
    excluded = {}
    keys = {'-query': 'V', '-balance': 'K', '-repeat-scan': 'J', '-map-ci': 'M', '-dispatch': 'Y'}
    for key in sorted(read(args.repair/'archive-check.json')):
        folder = args.repair.parent/key
        if not read(folder/'summary.json')['phases']:
            excluded[key] = 'no validation window'
        elif folder.name == 'stationary-control':
            excluded[key] = 'aid off, no scan pairs'
        elif folder.name == 'first-lane':
            runs[keys[folder.parent.name[len(args.repair.name): ]]] = folder
        else:
            runs[key] = folder
    manifest = {}
    windows, propagation, samples = [], [], []
    for label, folder in runs.items():
        w, p, s = trial(folder, label, manifest)
        windows.extend(w)
        propagation.extend(p)
        samples.extend(s)
    lanes = [r for r in windows if '/' not in r['run']]
    report = dict(script=sha(Path(__file__)), archive=sha(args.repair/'archive-check.json'),
                  inputs=manifest, excluded=excluded,
                  lane_windows=summarize(lanes),
                  stationary_windows=summarize([r for r in windows if '/' in r['run']]),
                  lane_results={})
    for label in sorted({r['run'] for r in lanes}):
        measured = [r for r in samples if r['run'] == label]
        result = report['lane_results'][label] = dict(
            windows=summarize([r for r in lanes if r['run'] == label]), samples=len(measured))
        for field in ('raw_mps', 'yaw_mps', 'biased_mps', 'published_mps'):
            result[field] = dict(mean_abs_speed_error=sum(abs(r[field]-r['physical_mps'])
                                  for r in measured)/len(measured),
                                  late_peak=max(r[field] for r in measured if r['late']))
    # Sensitivity only. Keep the recorded approach, yaw and angular velocity.
    # Check the reconstruction against the installed goal checker's saved output.
    base = args.repair/'baseline'
    recorded = {int(t): int(value) for t, value, _ in
                (line.split() for line in (base/'predicate.txt').read_text().splitlines())}
    original = {r['stamp_ns']: r for r in samples if r['run'] == 'L'}
    near = []
    for line in (base/'checker-in.txt').read_text().splitlines():
        stamp, *values = line.split()
        x, y, yaw, gx, gy, goal_yaw, vx, vy, _, _, _, wz = map(float, values)
        pose = (math.hypot(x-gx, y-gy) <= .05 and
                abs(math.remainder(yaw-goal_yaw, 2*math.pi)) <= math.radians(5))
        if recorded[int(stamp)] != (pose and math.hypot(vx, vy) <= LINEAR and abs(wz) <= ANGULAR):
            raise ValueError('saved checker decision disagrees with reconstruction')
        if pose:
            sample = original[round(int(stamp)/MS)*MS]
            near.append(dict(stamp_ns=int(stamp), recorded=recorded[int(stamp)],
                             yaw_only=sample['yaw_xy_mps'] <= LINEAR and abs(wz) <= ANGULAR,
                             physical_mps=sample['physical_mps']))
    report['approach'] = dict(checked=len(recorded), near=len(near),
        recorded=sum(x['recorded'] for x in near), yaw_only=sum(x['yaw_only'] for x in near),
        above_limit_when_accepted=sum(x['yaw_only'] and x['physical_mps'] > LINEAR for x in near),
        source_hashes={n: sha(base/n) for n in ('checker-in.txt', 'predicate.txt')})
    args.output.mkdir()
    for name, records in [('windows', windows), ('short_predictions', propagation),
                         ('speeds', samples), ('approach', near)]:
        with (args.output/(name+'.csv')).open('x', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=records[0])
            writer.writeheader()
            writer.writerows(records)
    with (args.output/'summary.json').open('x') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(f'{len(runs)} recordings with scans, {len(excluded)} without usable windows')
    print(report['lane_windows'])


if __name__ == '__main__':
    main()
