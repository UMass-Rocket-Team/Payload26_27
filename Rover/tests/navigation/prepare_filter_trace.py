#!/usr/bin/env python3
"""Stage a disposable R/v5 estimator build and file-only M or Y replay inputs."""
import argparse
import json
import math
import shutil
from pathlib import Path

import analyze_rest_evidence as ev

MODES = ('hold', 'zero', 'interpolate')


def instrument(source):
    def replace(a, b):
        nonlocal source
        if source.count(a) != 1:
            raise ValueError('unexpected R/v5 source near '+a)
        source = source.replace(a, b)

    main = 'int main(int argc, char **argv) {'
    replace(main, '#include "offline_filter_trace.hpp"\n'+main)
    start = source.index('    // Validation intake has its own executor')
    end = source.index('        if (sync_packages(Measures))', start)
    source = source[:start]+'''    offline_trace::Replay replay;
    while (rclcpp::ok() && replay.next()) {
'''+source[end:]
    replace('    validation_executor.reset();', '')
    replace('        rate.sleep();', '')
    replace('if (!kf_input.update_iterated_dyn_share_modified(rover_validation->map_information(time_current))) {',
            '''replay.snapshot("predict");
                    if (!kf_input.update_iterated_dyn_share_modified(replay.weight())) {
                        replay.snapshot("invalid");''')
    replace('if (rover_validation->enabled()) {', 'replay.snapshot("scan");\n                    {')
    replace('rover_validation->observation(time_current)', 'replay.observation()')
    replace('rover_validation->config()', 'replay.config')
    replace('rover_validation->result(observation, applied, before, kf_input.x_.vel);',
            'if (!applied) throw std::runtime_error("rest veto");')
    replace('                        rover_validation->stage(4);',
            '                        replay.snapshot("final");')
    return source


def stage_source(version, out):
    manifest = ev.read(version/'source.json')
    root = version/'src/point_lio'
    if any(ev.sha(root/k) != digest for k, digest in manifest.items()):
        raise ValueError('changed estimator source')
    dst = out/'source'
    shutil.copytree(root, dst)
    cpp = dst/'src/laserMapping.cpp'
    cpp.write_text(instrument(cpp.read_text()))
    header = Path(__file__).with_name('offline_filter_trace.hpp')
    shutil.copyfile(header, cpp.with_name(header.name))
    return dict(manifest=ev.sha(version/'source.json'), modified=ev.sha(cpp),
                header=ev.sha(header), files=len(manifest))



def parameters(path):
    raw = ev.read(path)
    types = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value',
             8: 'double_array_value', 9: 'string_array_value'}
    values = {k: r[types[r['type']]] for k, r in
              zip(raw['names'], raw['response']['values'], strict=True)}
    if (values['rover_wheel_aid.imu_to_base_rotation'] != [1,0,0,0,1,0,0,0,1]
            or values['rover_wheel_aid.imu_to_base_translation'] != [0,0,0]
            or not values['use_imu_as_input'] or values['mapping.acc_norm'] != 9.81
            or values['mapping.imu_time_inte'] != .001):
        raise ValueError('unsupported replay settings')
    # No live intake, wheel threads, ROS timing or recorded log destinations.
    return '/**:\n  ros__parameters:\n'+''.join(
        f'    {k}: {json.dumps(v, allow_nan=False)}\n' for k, v in values.items()
        if not k.startswith(('rover_wheel_aid.', 'qos_overrides.')))


def rate_at(t, gyro, mode):
    if t in gyro:
        return gyro[t]
    if mode == 'zero':
        return (0., 0., 0.)
    a = t-ev.MS
    while a not in gyro and a >= next(iter(gyro)):
        a -= ev.MS
    if mode == 'hold':
        return gyro[a]
    b = t+ev.MS
    while b not in gyro and b <= next(reversed(gyro)):
        b += ev.MS
    if mode != 'interpolate' or a not in gyro or b not in gyro:
        raise ValueError('unbounded rate gap')
    return tuple(x+(y-x)*(t-a)/(b-a) for x, y in zip(gyro[a], gyro[b]))


def stage_inputs(folder, out, lane):
    settings = parameters(folder/'estimator-parameters.json')
    phases = {r['name']: r['ros_ns'] for r in ev.read(folder/'summary.json')['phases']}
    end = phases['validation_end']
    callbacks = list(ev.csv_rows(folder/'imu-fidelity.csv'))
    scans = [int(r['stamp_ns']) for r in callbacks
             if r['event'] == 'scan_callback' and int(r['stamp_ns']) <= end]
    times = [int(r['stamp_ns']) for r in callbacks
             if r['event'] == 'callback' and int(r['stamp_ns']) <= scans[-1]+2*ev.MS]
    if times != list(range(times[0], scans[-1]+3*ev.MS, ev.MS)) or scans != sorted(set(scans)):
        raise ValueError('incomplete input chronology')
    acc = {t: r['acceleration'] for t, r in ev.by_stamp(ev.read(folder/'native_imu.json')).items()}
    ros = ev.by_stamp(ev.read(folder/'imu.json'))
    gyro = {t: ros[t]['angular_velocity'] for t in sorted(ros)}
    if any(ros[t]['linear_acceleration'] != acc[t] for t in times if t in gyro):
        raise ValueError('accelerometer mismatch')
    journal = list(ev.csv_rows(folder/'wheel-aid.csv'))
    updates = {int(r['stamp_ns']): r for r in journal if r['event'] == 'update'}
    ci = {int(r['stamp_ns']): float(r['speed']) for r in journal if r['event'] == 'map_ci'}
    if any(not ev.observation(r) or r['has_lateral'] != '0' for r in updates.values()):
        raise ValueError('only recorded rest observations are supported')
    clouds = ev.by_stamp(ev.read(folder/'cloud_manifest.json'))
    missing = [t for t in scans if t not in clouds]
    if missing != ([11546000000, 11637000000, 11728000000] if lane == 'Y' else []):
        raise ValueError('unexpected cloud gap')
    left, right = 11455000000, 11819000000
    if missing and (right >= phases['validation_start'] or any(t not in ci for t in [*missing, right])
            or ev.cloud_points(folder, clouds[left]) != ev.cloud_points(folder, clouds[right])):
        raise ValueError('unconfirmed static geometry')
    scan_lines, schedule = [], []
    for t in scans:
        src = left if t in missing else t
        if t not in missing:
            ev.cloud_points(folder, clouds[src])
        scan_lines.append(f"{t} {src} {clouds[src]['file']}\n")
        fields = [str(t), str(ci.get(t, 1.)), str(int(t in updates))]
        if t in updates:
            fields.extend(updates[t][k] for k in ('speed', 'variance', 'balance_ns', 'spread_mps',
                                                  'ax', 'ay', 'az', 'repeat_scan'))
        schedule.append(' '.join(fields)+'\n')
    for mode in MODES:
        dst = out/mode
        dst.mkdir()
        (dst/'settings.yaml').write_text(settings)
        (dst/'updates.txt').write_text(''.join(schedule))
        (dst/'scans.txt').write_text(''.join(scan_lines))
        with (dst/'imu.txt').open('x') as f:
            for t in times:
                data = (*acc[t], *rate_at(t, gyro, mode))
                if not all(map(math.isfinite, data)):
                    raise ValueError('nonfinite IMU')
                print(t, *data, file=f)
    return dict(start=times[0], end=times[-1], scans=len(scans), repeated=missing,
                imu=len(times), missing_rates=[t for t in times if t not in gyro],
                controls={mode: {f.name: ev.sha(f) for f in (out/mode).iterdir()} for mode in MODES})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version', type=Path, help='archived v5 directory')
    parser.add_argument('evidence', type=Path, help='prior rest evidence directory')
    parser.add_argument('output', type=Path)
    parser.add_argument('lane', choices=('M', 'Y'))
    args = parser.parse_args()
    record = ev.read(args.evidence/'summary.json')['inputs'][args.lane]
    folder = Path(record['path'])
    files = dict(record['files'])
    for name in ('imu-fidelity.csv', 'imu.json', 'estimator-parameters.json'):
        files[name] = ev.sha(folder/name)
    if any(ev.sha(folder/k) != v for k, v in files.items()):
        raise ValueError('changed recording')
    if ev.sha(folder/'pointlio_mapping') != '972642bcb9ab51d44f358f508dc46eebd69be8e635b6d58be233c7f24431094f':
        raise ValueError('unexpected recorded estimator')
    for src in (folder/'estimator-sources/src').iterdir():
        if ev.sha(src) != ev.sha(args.version/'src/point_lio/src'/src.name):
            raise ValueError('estimator source mismatch')
    args.output.mkdir()
    data = dict(script=ev.sha(Path(__file__)), lane=args.lane, folder=str(folder), files=files,
                source=stage_source(args.version, args.output),
                inputs=stage_inputs(folder, args.output, args.lane))
    (args.output/'manifest.json').write_text(json.dumps(data, indent=2))
    print('Scans', data['inputs']['scans'], 'missing rates', len(data['inputs']['missing_rates']))


if __name__ == '__main__':
    main()
