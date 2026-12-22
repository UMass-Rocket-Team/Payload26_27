#!/usr/bin/env python3
"""Offline complete-interval acceleration capture audit; no truth enters runtime."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def impulse(t, a, lo, hi):
    assert t[0] <= lo < hi <= t[-1], 'missing interval boundary coverage'
    inside = (t > lo) & (t < hi)
    ts = np.r_[lo, t[inside], hi]
    values = np.vstack([[np.interp(lo, t, a[:, i]) for i in range(3)], a[inside],
                        [np.interp(hi, t, a[:, i]) for i in range(3)]])
    return np.trapz(values, ts, axis=0)


def spacing(stamps, expected):
    d = np.diff(stamps)
    return dict(count=len(stamps), min_ns=int(d.min()), max_ns=int(d.max()),
                duplicate_or_regressing=int(np.count_nonzero(d <= 0)),
                unexpected_intervals=int(np.count_nonzero(d != expected)))


def score(folder):
    meta = json.loads((folder/'capture.json').read_text())
    assert meta['result'] == 'CAPTURE_COMPLETE', 'retain incomplete capture as failed evidence'
    physics = np.genfromtxt(folder/'physics.csv', names=True, delimiter=',')
    pt = physics['stamp']; pns = np.rint(pt*1e9).astype(np.int64)
    position = np.column_stack([physics[k] for k in ['x', 'y', 'z']])
    # The IMU component is acceleration without gravity in sensor axes.
    # Published specific force includes +g; rotate independently and add world gravity.
    pa = Rotation.from_quat(np.column_stack([physics[k] for k in ['iqx','iqy','iqz','iqw']])).apply(
        np.column_stack([physics[k] for k in ['imu_ax','imu_ay','imu_az']]))
    ros = np.array(json.loads((folder/'imu.json').read_text()))
    native = np.array(json.loads((folder/'native_imu.json').read_text()))
    rt = ros[:, 0]/1e9; rns = ros[:, 0].astype(np.int64)
    ra = Rotation.from_quat(ros[:, 4:8]).apply(ros[:, 1:4])+[0, 0, -9.8]
    begin, end = meta['begin_ns']/1e9, meta['end_ns']/1e9
    # Captures continue through the final event; use the scheduled full 18 s.
    end = begin + sum(s[2] for s in meta['schedule'])
    assert end <= pt[-1] and rt[0] < begin and rt[-1] >= end-.01
    def velocity(t):
        selected = abs(pt-t) <= .05+1e-9
        assert selected.sum() >= 95
        return np.polyfit(pt[selected]-t, position[selected], 1)[0]
    def one(lo, hi):
        actual = velocity(hi)-velocity(lo)
        physical = impulse(pt, pa, lo, hi)
        sampled = impulse(rt, ra, lo, hi)
        phases = []
        for phase in range(10):
            select = (pns//1_000_000)%10 == phase
            measured = impulse(pt[select], pa[select], lo, hi)
            phases.append(dict(phase_ms=phase, impulse_xyz_m_s=measured.tolist(),
                               residual_x_m_s=float(measured[0]-actual[0])))
        tolerance = max(.01, .05*abs(actual[0]))
        return dict(interval_s=[lo, hi], actual_delta_velocity_xyz_m_s=actual.tolist(),
                    physics_impulse_xyz_m_s=physical.tolist(), ros_impulse_xyz_m_s=sampled.tolist(),
                    physics_residual_x_m_s=float(physical[0]-actual[0]),
                    ros_residual_x_m_s=float(sampled[0]-actual[0]), tolerance_m_s=float(tolerance),
                    phases=phases,
                    pass_physics=bool(abs(physical[0]-actual[0]) <= .005),
                    pass_ros=bool(abs(sampled[0]-actual[0]) <= tolerance),
                    pass_all_phases=bool(max(abs(p['residual_x_m_s']) for p in phases) <= tolerance))
    events = {e['name']: e['stamp_ns']/1e9 for e in json.loads((folder/'events.json').read_text())}
    labels = ['forward_start','forward_stop','reverse_start','reverse_stop',
              'source_timeout_start','source_silence','controller_timeout_start','controller_silence']
    transitions = {}
    for i, label in enumerate(labels):
        lo = events[label]-.2
        hi = events[labels[i+1]]-.2 if i+1 < len(labels) else end-.2
        transitions[label] = one(lo, hi)
    full = one(begin, end) if rt[-1] >= end else None
    ps = (pt >= begin-1e-9)&(pt <= end+1e-9)
    rs = (rt >= begin-1e-9)&(rt <= end+1e-9)
    _, pi, ri = np.intersect1d(pns, rns, return_indices=True)
    active_common = (pt[pi] >= begin)&(pt[pi] <= end)
    component_difference = np.max(abs(pa[pi[active_common]]-ra[ri[active_common]]), axis=0)
    _, ni, rni = np.intersect1d(native[:, 0].astype(np.int64), rns, return_indices=True)
    raw_difference = np.max(abs(native[ni, 1:11]-ros[rni, 1:11]))
    # Per-phase physical pulse occupancy and consecutive pulse durations.
    signal = ps&(abs(pa[:, 0]) > 1e-4)
    edges = np.diff(np.r_[False, signal, False].astype(int))
    durations = (np.flatnonzero(edges == -1)-np.flatnonzero(edges == 1))*.001
    # Centered pose derivatives are fresh even when cached ECM velocity is stale.
    speed = np.gradient(position[:, 0], pt)
    def settled(start, value, limit):
        mask = (pt >= start)&(pt <= limit)&(abs(speed-value) <= .005)
        for j in np.flatnonzero(mask):
            if j+200 < len(pt) and np.all(mask[j:j+201]):
                return dict(stamp_s=float(pt[j]), lag_s=float(pt[j]-start),
                            displacement_m=float(position[j, 0]-np.interp(start, pt, position[:, 0])))
        return None
    response = {}
    held = dict(forward_start=.3, forward_stop=0, reverse_start=-.3, reverse_stop=0,
                source_timeout_start=.2, source_silence=0, controller_timeout_start=.2, controller_silence=0)
    for i, label in enumerate(labels):
        start = events[label]; limit = events[labels[i+1]] if i+1 < len(labels) else end
        stable = settled(start, held[label], limit)
        v = speed[(pt >= limit-.4)&(pt <= limit-.1)]
        response[label] = dict(target_m_s=held[label], settled=stable,
                                final_hold_mean_m_s=float(np.mean(v)),
                                final_hold_error_m_s=float(np.mean(v)-held[label]))
    downstream = np.array(json.loads((folder/'downstream.json').read_text()))
    resources = json.loads((folder/'resources.json').read_text())
    resources = [r for r in resources if begin <= r[0]/1e9 <= end]
    cpu = [sum(p[2] for p in r[2]) for r in resources]
    rss = [sum(p[3] for p in r[2]) for r in resources]
    phys_spacing = spacing(pns[ps], 1_000_000); ros_spacing = spacing(rns[rs], 10_000_000)
    expected_ros = (meta['begin_ns']+np.arange(0, round((end-begin)*1000)+1)*1_000_000)
    expected_ros = expected_ros[expected_ros%10_000_000 == 0]
    missing_ros = np.setdiff1d(expected_ros, rns)
    expected_physics = np.arange(meta['begin_ns'], round(end*1e9)+1, 1_000_000, dtype=np.int64)
    missing_physics = np.setdiff1d(expected_physics, pns)
    complete = not len(missing_ros) and not len(missing_physics)
    result = dict(tau=meta['tau'], order=meta.get('order',1), phase_ms=meta['phase_ms'], full_interval_s=[begin, end],
        scorer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        captured_physics_interval_s=[float(pt[0]), float(pt[-1])],
        captured_ros_interval_s=[float(rt[0]), float(rt[-1])],
        physics_spacing=phys_spacing, ros_spacing=ros_spacing,
        missing_ros_stamps=missing_ros.tolist(), missing_physics_stamps=missing_physics.tolist(),
        matched_physics_ros_samples=int(active_common.sum()),
        max_component_ros_world_difference_xyz_m_s2=component_difference.tolist(),
        native_ros_common_samples=len(ni), max_native_ros_raw_difference=float(raw_difference),
        physics_pulse_threshold_m_s2=1e-4, physics_pulse_samples=int(signal.sum()),
        pulse_run_duration_ms=dict(min=float(durations.min()*1000), median=float(np.median(durations)*1000),
                                   max=float(durations.max()*1000)),
        pulse_phase_counts={str(i):int(np.count_nonzero(signal&((pns//1_000_000)%10 == i))) for i in range(10)},
        transitions=transitions, full_window=full, response=response,
        downstream_last_stamp_s=float(downstream[-1, 0]/1e9),
        controller_timeout_from_last_downstream_s=.5,
        active_wall_seconds=meta['active_wall_seconds'],
        real_time_factor=(end-begin)/meta['active_wall_seconds'],
        resources=dict(samples=len(cpu), mean_cpu_percent_one_core=float(np.mean(cpu)),
                       peak_cpu_percent_one_core=float(np.max(cpu)), mean_summed_rss_mib=float(np.mean(rss)/2**20),
                       peak_summed_rss_mib=float(np.max(rss)/2**20),
                       note='Simulation, gateway and child processes; observer Python excluded; summed RSS may double count shared pages.'),
        process_exits=meta['process_exits'], forced_cleanup_pids=meta['forced_cleanup_pids'])
    result['response_trace_present'] = (folder/'actuator.csv').exists()
    result['capture_gate_pass'] = bool(complete and
        (meta['tau'] == 'off' or result['response_trace_present']) and
        not phys_spacing['unexpected_intervals'] and not ros_spacing['unexpected_intervals'] and
        component_difference.max() <= 1e-6 and raw_difference <= 1e-9 and
        all(v['pass_physics'] and v['pass_ros'] and v['pass_all_phases'] for v in transitions.values()) and
        full is not None and abs(full['ros_residual_x_m_s']) <= .01 and
        all(v['settled'] and abs(v['final_hold_error_m_s']) <= .01 for v in response.values()) and
        not meta['forced_cleanup_pids'] and all(v == 0 for v in meta['process_exits'].values()))
    if (folder/'actuator.csv').exists():
        a = np.genfromtxt(folder/'actuator.csv', names=True, delimiter=',', dtype=None, encoding='utf-8')
        cadence = {}
        if 'kind' in a.dtype.names:  # failed hardware-timestamp prototype, retained
            for kind in ['write','read']:
                x = a[(a['kind'] == kind)&(a['stamp'] >= begin)&(a['stamp'] <= end)]
                cadence[kind] = spacing(np.rint(x['stamp']*1e9).astype(np.int64), 1_000_000 if kind == 'write' else 10_000_000)
                cadence[kind]['supplied_period_min_max_ms'] = [float(x['period'].min()*1000), float(x['period'].max()*1000)]
        else:
            x = a[(a['stamp'] >= begin-1e-9)&(a['stamp'] <= end+1e-9)]
            ans = np.rint(x['stamp']*1e9).astype(np.int64)
            cadence['physics_response'] = spacing(ans, 1_000_000)
            cadence['physics_response']['dt_min_max_ms'] = [float(x['dt'].min()*1000),float(x['dt'].max()*1000)]
            _, ai, poi = np.intersect1d(ans, pns, return_indices=True)
            # Physics clears JointVelocityCmd after consuming it. Compare the
            # fresh POST-step wheel velocity with the PRE-step applied target.
            cadence['max_applied_wheel_feedback_error_rad_s'] = float(np.max(abs(x['left_applied'][ai]-physics['left_v'][poi])))
            tau = float(meta['tau'])
            expected = x['left_target'][1:] if tau == 0 else x['left_applied'][:-1]+(
                -np.expm1(-x['dt'][1:]/tau))*(x['left_target'][1:]-x['left_applied'][:-1])
            if tau > 0 and meta.get('order',1) == 2:
                expected = x['left_target'][1:]+((x['left_applied'][:-1]-x['left_target'][1:])+
                    (x['left_stage'][:-1]-x['left_target'][1:])*x['dt'][1:]/tau)*np.exp(-x['dt'][1:]/tau)
            cadence['max_response_law_error_rad_s'] = float(np.max(abs(expected-x['left_applied'][1:])))
            changes = abs(np.diff(x['left_target'])) > 1e-7
            cadence['target_change_phase_counts'] = {str(i): int(np.count_nonzero(changes&((ans[1:]//1_000_000)%10 == i))) for i in range(10)}
            cadence['applied_change_steps'] = int(np.count_nonzero(abs(np.diff(x['left_applied'])) > 1e-7))
            cadence['target_change_steps'] = int(changes.sum())
            result['capture_gate_pass'] &= bool(not cadence['physics_response']['unexpected_intervals'] and
                cadence['max_applied_wheel_feedback_error_rad_s'] < 1e-6 and
                cadence['max_response_law_error_rad_s'] < 1e-10)
        result['actuator_cadence'] = cadence
    (folder/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    p = argparse.ArgumentParser(); p.add_argument('folders', nargs='+', type=Path); args = p.parse_args()
    for folder in args.folders:
        result = score(folder)
        print(json.dumps(dict(folder=str(folder), passed=result['capture_gate_pass'],
            worst_ros_residual_m_s=max(abs(x['ros_residual_x_m_s']) for x in result['transitions'].values()),
            worst_phase_residual_m_s=max(abs(p['residual_x_m_s']) for x in result['transitions'].values() for p in x['phases']),
            physics_residual_m_s=max(abs(x['physics_residual_x_m_s']) for x in result['transitions'].values()))))


if __name__ == '__main__': main()
