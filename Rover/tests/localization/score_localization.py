#!/usr/bin/env python3
"""Offline G3 metrics for retained G captures; never changes runtime inputs."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from verify_localization_truth import clean_poses, interpolate, pose_row


def support(rows, stamps, gap_ns):
    right = np.searchsorted(rows[:, 0], stamps)
    exact = (right < len(rows)) & (rows[np.clip(right, 0, len(rows)-1), 0] == stamps)
    hi = np.clip(right, 1, len(rows)-1)
    return exact | ((right > 0) & (right < len(rows)) &
                    (rows[hi, 0]-rows[hi-1, 0] <= gap_ns))


def relative_pose_error(estimate, truth, interval_s=1., gap_ns=20e6):
    """Fixed-time body-relative SE(3) error; unsupported pairs stay unmatched."""
    starts = estimate[estimate[:, 0]+interval_s*1e9 <= estimate[-1, 0]]
    end_stamps = starts[:, 0]+interval_s*1e9
    good = (support(estimate, end_stamps, gap_ns) & support(truth, starts[:, 0], gap_ns)
            & support(truth, end_stamps, gap_ns))
    report = dict(interval_s=interval_s, candidate_pairs=len(starts), paired_count=int(good.sum()),
                  unsupported_count=int((~good).sum()), max_interpolation_gap_s=gap_ns/1e9)
    if not good.any():
        return dict(report, translation_rmse_m=None, orientation_rmse_rad=None)
    starts, end_stamps = starts[good], end_stamps[good]
    _, ep1, er1 = interpolate(estimate, end_stamps, gap_ns)
    _, gp0, gr0 = interpolate(truth, starts[:, 0], gap_ns)
    _, gp1, gr1 = interpolate(truth, end_stamps, gap_ns)
    er0 = Rotation.from_quat(starts[:, 4:])
    edelta = er0.inv().apply(ep1-starts[:, 1:4])
    gdelta = gr0.inv().apply(gp1-gp0)
    position_error = np.linalg.norm(edelta-gdelta, axis=1)
    angle_error = ((gr0.inv()*gr1).inv()*(er0.inv()*er1)).magnitude()
    return dict(report, translation_rmse_m=float(np.sqrt(np.mean(position_error**2))),
                translation_max_m=float(position_error.max()),
                orientation_rmse_rad=float(np.sqrt(np.mean(angle_error**2))),
                orientation_max_rad=float(angle_error.max()))


def receipt_statistics(rows):
    if not rows:
        return dict(count=0, available=False)
    data = np.array(rows)
    gaps = np.diff(data[:, 0])/1e9
    age = (data[:, 2]-data[:, 0])/1e9
    duration = (data[-1, 0]-data[0, 0])/1e9
    return dict(available=True, count=len(data), duration_sim_s=float(duration),
                rate_hz=float((len(data)-1)/duration) if duration > 0 else None,
                duplicate_or_regressing_stamp_count=int((gaps <= 0).sum()),
                max_gap_s=float(gaps.max()) if len(gaps) else None,
                max_wall_receipt_gap_s=float(np.diff(data[:, 1]).max()) if len(data) > 1 else None,
                latest_received_clock_minus_stamp_s=dict(
                    minimum=float(age.min()), median=float(np.median(age)),
                    p95=float(np.percentile(age, 95)), maximum=float(age.max()),
                    negative_count=int((age < 0).sum())),
                meaning="Observer callback records; clock age is not isolated transport/processing latency or estimator receipt proof")


def observed_fresh_fraction(clocks, receipts, initial_ns, freshness_s=.5):
    """Use receipt WALL times so late arrivals cannot count as previously known."""
    clock = np.array(clocks)
    clock = clock[clock[:, 0] >= initial_ns]
    if not receipts or not len(clock):
        return dict(available=False)
    received = np.array(receipts)
    index = np.searchsorted(received[:, 1], clock[:, 1], side="right")-1
    known = index >= 0
    ages = (clock[:, 0]-received[np.maximum(index, 0), 0])/1e9
    wall_age = clock[:, 1]-received[np.maximum(index, 0), 1]
    # Match the existing health check's absolute sim-clock age and wall age.
    # Slightly ahead stamps stay visible, without inventing a stricter policy.
    fresh = known & (np.abs(ages) <= freshness_s) & (wall_age <= freshness_s)
    return dict(available=True, clock_observations=len(clock),
                fresh_observations=int(fresh.sum()), fraction=float(fresh.mean()),
                missing_observations=int((~known).sum()),
                stale_observations=int((known & ((np.abs(ages) > freshness_s) | (wall_age > freshness_s))).sum()),
                ahead_of_received_clock=int((known & (ages < 0)).sum()),
                freshness_s=freshness_s,
                meaning="Fraction of retained clock callbacks meeting existing absolute sim-age and wall-receipt-age 0.5 s checks; omits intervals without clock callbacks and is not wall-time uptime; ahead-stamp count is independent")


def resource_summary(path):
    if not path.is_file():
        return dict(available=False)
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    report = dict(available=True, normalization=rows[0]["cpu_normalization"], processes={})
    for role in ("estimator", "gazebo", "observer"):
        samples = [r for r in rows if r.get("role") == role]
        if len(samples) < 2:
            report["processes"][role] = dict(available=False)
            continue
        wall = np.array([r["wall_monotonic_s"] for r in samples])
        rss = np.array([r["rss_bytes"] for r in samples])
        cpu = [r["cpu_one_core_percent"] for r in samples if r["cpu_one_core_percent"] is not None]
        report["processes"][role] = dict(
            available=True, samples=len(samples), interval_wall_s=float(wall[-1]-wall[0]),
            mean_cpu_one_core_percent=100*(samples[-1]["cpu_seconds"]-samples[0]["cpu_seconds"])/(wall[-1]-wall[0]),
            maximum_sample_cpu_one_core_percent=max(cpu) if cpu else None,
            first_rss_bytes=int(rss[0]), last_rss_bytes=int(rss[-1]),
            peak_rss_bytes=max(r["peak_rss_bytes"] for r in samples),
            rss_linear_trend_bytes_per_wall_s=float(np.polyfit(wall-wall[0], rss, 1)[0]))
    report["map_points_and_eviction"] = dict(available=False,
        reason="Pinned runtime exports no counters; RSS is not map size or eviction proof. No dependency instrumentation or deferred map patch applied.")
    report["estimator_backlog_and_input_loss"] = dict(available=False,
        reason="Passive subscribers cannot establish estimator callback receipt, filter consumption or backlog.")
    return report


def score_run(folder):
    capture = json.loads((folder/"capture.json").read_text())
    runtime = json.loads((folder/"measurements.json").read_text())
    baseline = runtime["analysis"]
    truth, _ = clean_poses(capture["native_truth"])
    report = dict(scenario=runtime.get("scenario", "smoke"), scene=runtime.get("scene", "rich"),
                  source_runtime_result=runtime["result"], outputs={},
                  interpretation="Characterization only; no approved mission accuracy/resource limits, hardware acceptance or complete estimator receipt claim")
    for key in ("canonical", "wheel"):
        rows, stats = clean_poses([pose_row(m) for m in capture[key]])
        comparison = baseline[key]["comparison"]
        initial = comparison["alignment_stamp_ns"]
        rows = rows[rows[:, 0] >= initial]
        valid = support(truth, rows[:, 0], 20e6)
        selected = rows[valid]
        _, gp, _ = interpolate(truth, selected[:, 0], 20e6)
        travel = float(np.linalg.norm(np.diff(gp, axis=0), axis=1).sum())
        received = capture.get("receipts", {}).get(key, [])
        summary = dict(absolute_error=comparison, usable_pose_fraction=stats["usable_count"]/stats["raw_count"],
                       truth_travel_over_scored_samples_m=travel,
                       final_error_over_travel=comparison["position_final_m"]/travel if travel else None,
                       relative_pose_error_1s=relative_pose_error(rows, truth),
                       observer_receipts=receipt_statistics(received),
                       observed_freshness=observed_fresh_fraction(capture["clock"], received, initial))
        if report["scenario"] == "stationary":
            delta = np.linalg.norm(rows[:, 1:4]-rows[0, 1:4], axis=1)
            duration = (rows[-1, 0]-rows[0, 0])/1e9
            summary["stationary_drift"] = dict(maximum_m=float(delta.max()), final_m=float(delta[-1]),
                                              final_m_per_minute=float(delta[-1]*60/duration))
        if report["scenario"] == "square":
            summary["closed_path"] = dict(coverage_established=False,
                actual_endpoint_separation_m=baseline["actual_trajectory"]["endpoint_separation_m"],
                estimated_endpoint_separation_m=float(np.linalg.norm(rows[-1, 1:4]-rows[0, 1:4])),
                closure_error_m=None, reason="Timed nominal square did not physically close; no closure tolerance accepted")
        report["outputs"][key] = summary
    clocks = np.array(capture["clock"])
    report["observed_simulation_real_time_factor"] = float((clocks[-1, 0]-clocks[0, 0])/1e9/(clocks[-1, 1]-clocks[0, 1]))
    report["input_observer_receipts"] = {key: receipt_statistics(capture.get("receipts", {}).get(key, []))
                                         for key in ("imu", "lidar")}
    report["resources"] = resource_summary(folder/"resources.jsonl")
    report["original_coverage_and_gaps"] = {key: baseline[key] for key in ("native_truth", "truth", "canonical", "wheel")}
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    results = {str(run): score_run(run) for run in args.runs}
    with args.output.open("x") as stream:
        stream.write(json.dumps(results, indent=2)+"\n")
    print("Scored", len(results), "retained runs into", args.output)


if __name__ == "__main__":
    main()
