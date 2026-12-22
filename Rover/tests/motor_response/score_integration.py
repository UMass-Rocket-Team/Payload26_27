#!/usr/bin/env python3
"""Complete-script motor-response integration audit; truth is offline only."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np

ROVER = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROVER/'tests/perception'))
from score_validation import score
from score_lawnmower import analyze


def audit(folder, route=False):
    read = lambda name: json.loads((folder/name).read_text())
    measurements = read('measurements.json')
    start, end = [measurements['window'][k] for k in ('start_sim_ns', 'end_sim_ns')]
    general = read('validation-summary.json') if (folder/'validation-summary.json').exists() else score(folder)
    lawn = (read('lawnmower-summary.json') if (folder/'lawnmower-summary.json').exists() else analyze(folder)) if route else None
    imu = np.asarray(read('imu-samples.json'))
    stamps = imu[:, 0].astype(np.int64)
    expected = np.arange(((start+9_999_999)//10_000_000)*10_000_000, end+1, 10_000_000, dtype=np.int64)
    active = stamps[(stamps >= start)&(stamps <= end)]
    missing = np.setdiff1d(expected, active)
    odom = np.asarray(read('odometry.json'))[:, 0].astype(np.int64)
    odom = odom[(odom >= start)&(odom <= end)]
    tf = np.asarray(read('body-transforms.json'))[:, 0].astype(np.int64)
    receipts = read('receipts.json')
    raw = np.asarray([r[0] for r in receipts['raw'] if start <= r[0] <= end], dtype=np.int64)
    localization = general['localization']
    xy = localization['xy_error_m']['max']; yaw = np.degrees(localization['yaw_error_rad']['max'])
    health = read('health-diagnostics.json')
    health_counts = {name: dict(Counter(h['values'].get('state') for h in health
        if h['name'] == name and start <= h['stamp_ns'] <= end))
        for name in sorted({h['name'] for h in health})}
    actual = ET.parse(folder/'actual-model.urdf').getroot()
    response = actual.find("./gazebo/plugin[@name='rover_sim_response::FirstOrderVelocity']")
    model_tau = float(response.findtext('response_tau_s')) if response is not None else None
    requested_tau = measurements.get('motor_response_tau_s')
    requested_order = measurements.get('motor_response_order',1)
    model_order = int(response.findtext('response_order','1')) if response is not None else 1
    imu_rate = float(actual.findtext(".//sensor[@type='imu']/update_rate"))
    lidar_lines = int(actual.findtext(".//sensor[@type='gpu_lidar']/lidar/scan/vertical/samples"))
    physics_step = float(ET.parse(folder/'scene.sdf').findtext('world/physics/max_step_size'))
    effective = measurements.get('effective_estimator_parameters')
    callback = None
    if requested_tau is not None:
        a = np.genfromtxt(folder/'actuator.csv', delimiter=',', names=True)
        at = np.rint(a['stamp']*1e9).astype(np.int64)
        selected = at[(at >= start)&(at <= end)]
        expected_a = np.arange(start, end+1, 1_000_000, dtype=np.int64)
        callback = dict(count=len(selected), missing_stamps=len(np.setdiff1d(expected_a, selected)),
                        unexpected_intervals=int(np.count_nonzero(np.diff(selected) != 1_000_000)))
    resources = measurements['resources']
    checks = dict(
        recording_complete=measurements['result'] == 'RECORDED_FOR_OFFLINE_SCORING',
        clean_shutdown=measurements['launch_exit'] == 0 and measurements['all_children_exited_cleanly'] and
                       not measurements['surviving_child_pids'],
        canonical_owner=measurements['endpoints']['/odom'] == ['rover_body_odometry'],
        gateway_owner=measurements['endpoints']['/diff_drive_controller/cmd_vel'] == ['command_gateway'],
        response_selected=model_tau == requested_tau and model_order == requested_order and (callback is None or
                          callback['missing_stamps'] == callback['unexpected_intervals'] == 0),
        imu_rate=imu_rate == 100., physics_step=physics_step == .001,
        imu_complete=len(missing) == 0 and np.all(np.diff(active) == 10_000_000),
        odometry_coverage=bool(len(odom) and odom[0]-start <= 250_000_000 and end-odom[-1] <= 250_000_000 and
                               np.max(np.diff(odom)) <= 250_000_000),
        body_tf_coverage=len(np.setdiff1d(odom, tf)) == 0,
        xy_accuracy=xy <= (.50 if route else .30), yaw_accuracy=yaw <= 5.,
        resource_rtf=measurements['real_time_factor'] >= .8,
        resource_cpu=resources['process_cpu_percent_one_core']['mean'] < 300.,
        resource_rss=resources['summed_rss_bytes']['max'] < 2.5*2**30,
    )
    if effective is not None:
        checks['estimator_parameters'] = (effective['mapping.imu_time_inte'] == .01 and
            effective['filter_size_surf'] == effective['filter_size_map'] == .5 and
            effective['preprocess.scan_line'] == lidar_lines)
    elif route:
        checks['estimator_parameters'] = False
    if route:
        checks.update(native_checkpoints=lawn['route_completed'],
                      no_conservative_overlap=lawn['conservative_footprint_overlap_samples'] == 0)
    checks = {key: bool(value) for key, value in checks.items()}
    report = dict(kind='route' if route else 'smoke', passed=all(checks.values()), checks=checks,
        motor_response_tau_s=requested_tau, actual_model_tau_s=model_tau,
        motor_response_order=requested_order, actual_model_order=model_order,
        effective_estimator_parameters=effective, imu_rate_hz=imu_rate, physics_step_s=physics_step,
        window_ns=[start, end], duration_sim_s=(end-start)/1e9,
        peak_xy_m=xy, peak_yaw_deg=float(yaw), localization=localization,
        imu=dict(count=len(active), expected=len(expected), missing_stamps=missing.tolist(),
                 largest_gap_ms=float(np.max(np.diff(active)))/1e6),
        odometry=dict(count=len(odom), largest_gap_ms=float(np.max(np.diff(odom)))/1e6,
                      first_offset_ms=float(odom[0]-start)/1e6, final_offset_ms=float(end-odom[-1])/1e6),
        raw_lidar=dict(count=len(raw), largest_gap_ms=float(np.max(np.diff(raw)))/1e6),
        response_callbacks=callback, scan_reasons=measurements['scan_reasons'],
        unpaired_raw_stamps=measurements['unpaired_raw_observer_stamps'], health_reports=health_counts,
        localization_health_reports=read('localization-health.json'),
        real_time_factor=measurements['real_time_factor'], resources=resources,
        route_summary=lawn,
        scorer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        limitation='Bounded simulation gate only. Health counts are reports, not duration fractions. Detection/clearing and hardware safety remain separate.')
    (folder/'motor-integration-summary.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('folder', type=Path); p.add_argument('--route', action='store_true')
    a = p.parse_args(); r = audit(a.folder.resolve(), a.route)
    print(json.dumps({k: r[k] for k in ['kind','passed','checks','peak_xy_m','peak_yaw_deg','imu','odometry','scan_reasons','health_reports']}, indent=2))
