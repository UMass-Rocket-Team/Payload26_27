#!/usr/bin/env python3
"""G6 offline report/trajectory plots from retained, fingerprinted G2-G5 data.

Run from repo root in the normal ROS/Python environment. Does not launch any
runtime or rescore/fix a failed capture. Large outputs stay under artifacts/.
"""
import argparse
import csv
import gc
import hashlib
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from verify_localization_truth import clean_poses, pose_row

ROOT = Path(__file__).resolve().parents[3]


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read(path):
    return json.loads(path.read_text())


def verify_manifest(manifest, root):
    """Reject changed/missing evidence before using its reviewed metrics."""
    for relative, expected in manifest.items():
        path = root/relative
        if not path.is_file() or sha(path) != expected:
            raise ValueError("evidence fingerprint mismatch: "+str(path))


def aligned_series(capture, comparison, key):
    rows, _ = clean_poses([pose_row(m) for m in capture[key]])
    initial = comparison["alignment_stamp_ns"]
    rows = rows[rows[:, 0] >= initial]
    rotation = Rotation.from_quat(comparison["alignment_quaternion_xyzw"])
    points = rotation.apply(rows[:, 1:4])+comparison["alignment_translation_m"]
    return rows[:, 0], points


def trajectory_plot(path, metrics, output, *, long=False):
    import matplotlib.pyplot as plt
    capture = read(path/"capture.json")
    truth, _ = clean_poses(capture["native_truth"])
    series = {key: aligned_series(capture, metrics["outputs"][key]["absolute_error"], key)
              for key in ("canonical", "wheel")}
    if long:
        fig, axes = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True)
        for ax, indices, ylabel in zip(axes, ((0, 1), (0, 2)), ("World Y (m)", "World Z (m)")):
            ax.plot(truth[:, 1+indices[0]], truth[:, 1+indices[1]], color="black", label="Native body truth")
            for key, (_, points) in series.items():
                ax.plot(points[:, indices[0]], points[:, indices[1]], label="LIO" if key == "canonical" else "Wheel", alpha=.8)
            ax.set(xlabel="World X (m)", ylabel=ylabel)
            ax.grid(alpha=.25)
            ax.legend()
        fig.suptitle("Long baseline: 900 simulated seconds / 130.055 m actual travel\nOne initial alignment per frame; no trajectory fit")
    else:
        raise ValueError("short plots are assembled together")
    fig.savefig(output, dpi=160)
    plt.close(fig)
    del capture, series
    gc.collect()


def short_trajectories(all_metrics, output):
    import matplotlib.pyplot as plt
    names = ("rich-stationary", "rich-maneuvers", "rich-square", "sparse-maneuvers", "featureless-maneuvers", "rich-repeat")
    fig, axes = plt.subplots(2, 3, figsize=(13, 8), constrained_layout=True)
    for i, name in enumerate(names, 1):
        relative = "Rover/artifacts/localization/g2/"+name
        metrics = all_metrics[relative]
        capture = read(ROOT/relative/"capture.json")
        truth, _ = clean_poses(capture["native_truth"])
        start = metrics["outputs"]["canonical"]["absolute_error"]["alignment_stamp_ns"]
        truth = truth[truth[:, 0] >= start]
        ax = axes.flat[i-1]
        ax.plot(truth[:, 1], truth[:, 2], color="black", label="Native body truth")
        for key in ("canonical", "wheel"):
            _, points = aligned_series(capture, metrics["outputs"][key]["absolute_error"], key)
            ax.plot(points[:, 0], points[:, 1], label="LIO" if key == "canonical" else "Wheel", alpha=.8)
        ax.set(title=name, xlabel="World X (m)", ylabel="World Y (m)")
        ax.set_aspect("equal", adjustable="datalim")
        ax.ticklabel_format(useOffset=False, style="sci", scilimits=(-3, 3))
        ax.grid(alpha=.25)
        # Keep the full observed range; full 3D errors remain in JSON/CSV.
        if i == 1:
            ax.legend(fontsize=8)
        del capture
        gc.collect()
    fig.suptitle("Short scenarios: XY trajectory projections (full 3D errors in metrics)\nInitial alignment only; scales differ by panel; connected samples do not prove continuous delivery")
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="new ignored artifact directory")
    args = parser.parse_args()
    folder = args.output.resolve()
    if not folder.is_relative_to(ROOT/"Rover/artifacts"):
        parser.error("report output must remain under Rover/artifacts")
    folder.mkdir(parents=True, exist_ok=False)
    artifacts = ROOT/"Rover/artifacts/localization"
    inputs = [artifacts/"g3/all-scoring-final.json", artifacts/"g3/scored-input-hashes.json",
              artifacts/"g4/reviewed-analysis.json", artifacts/"g4/record-smoke-01/bag-recording.json",
              artifacts/"g4/replay-smoke-02/measurements.json", artifacts/"g5/summary.json",
              artifacts/"g5/scored-input-sha256.json", artifacts/"g6/checks.json", artifacts/"g6/initial-state.json",
              artifacts/"g6/pytest.xml", artifacts/"g6/colcon-test-result.log", artifacts/"g6/gateway-recheck.json",
              artifacts/"g6/gateway-recheck.xml", artifacts/"g6/gateway-recheck-child-0.log"]
    verify_manifest(read(artifacts/"g3/scored-input-hashes.json"), ROOT)
    verify_manifest(read(artifacts/"g5/scored-input-sha256.json"), ROOT)
    g4 = artifacts/"g4"
    reviewed = read(g4/"reviewed-analysis.json")
    verify_manifest(reviewed["inputs_sha256"], g4)
    metadata = read(g4/"record-smoke-01/bag-recording.json")
    verify_manifest(metadata["bag_sha256"], g4/"record-smoke-01/bag")
    all_metrics = read(artifacts/"g3/all-scoring-final.json")
    rows = []
    for relative, metrics in all_metrics.items():
        runtime = read(ROOT/relative/"measurements.json")
        inputs.append(ROOT/relative/"measurements.json")
        actual = runtime["analysis"]["actual_trajectory"]
        for key, values in metrics["outputs"].items():
            absolute = values["absolute_error"]
            rpe = values["relative_pose_error_1s"]
            coverage = metrics["original_coverage_and_gaps"][key]
            estimator = metrics["resources"].get("processes", {}).get("estimator", {})
            rows.append(dict(run=Path(relative).name, scene=metrics["scene"], scenario=metrics["scenario"],
                seed=runtime["seed"], stream=key, source_runtime_result=metrics["source_runtime_result"],
                observed_sim_duration_s=runtime.get("observed_duration_sim_s"), actual_travel_m=actual["travel_3d_m"],
                actual_endpoint_separation_m=actual["endpoint_separation_m"],
                position_rmse_m=absolute["position_rmse_m"], position_max_m=absolute["position_max_m"],
                position_final_m=absolute["position_final_m"], orientation_max_rad=absolute["orientation_max_rad"],
                heading_max_rad=absolute["heading_max_rad"], heading_final_rad=absolute["heading_final_rad"],
                input_count=absolute["input_count"], paired_count=absolute["paired_count"],
                before_alignment_count=absolute["before_alignment_count"], unsupported_truth_count=absolute["unsupported_truth_count"],
                paired_fraction=absolute["paired_fraction"], usable_pose_fraction=values["usable_pose_fraction"],
                rpe_1s_translation_rmse_m=rpe["translation_rmse_m"], rpe_1s_paired_count=rpe["paired_count"],
                rpe_1s_unsupported_count=rpe["unsupported_count"], final_error_over_scored_travel=values["final_error_over_travel"],
                stationary_drift_max_m=values.get("stationary_drift", {}).get("maximum_m"),
                closure_coverage_established=values.get("closed_path", {}).get("coverage_established"),
                whole_capture_max_gap_s=coverage["max_gap_s"], moving_max_gap_s=coverage.get("max_gap_from_motion_s"),
                clock_observation_fresh_fraction=values["observed_freshness"].get("fraction"),
                observed_rtf=metrics["observed_simulation_real_time_factor"],
                estimator_cpu_one_core_percent=estimator.get("mean_cpu_one_core_percent"),
                estimator_peak_rss_mib=estimator.get("peak_rss_bytes", 0)/2**20 if estimator else None))
    with (folder/"scenario-metrics.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    with (folder/"replay-comparison.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["comparison", "paired_count", "position_rmse_m", "position_max_m", "position_final_m", "orientation_max_rad"])
        for key in ("replay_vs_live", "replay_vs_truth", "live_vs_truth"):
            m = reviewed["comparison"][key]
            writer.writerow([key, *[m[k] for k in ("paired_count", "position_rmse_m", "position_max_m", "position_final_m", "orientation_max_rad")]])
    checks = read(artifacts/"g6/checks.json")
    suite = ET.parse(artifacts/"g6/pytest.xml").find("testsuite")
    counts = {key: int(suite.get(key, "0")) for key in ("tests", "failures", "errors", "skipped")}
    counts["passed"] = counts["tests"]-counts["failures"]-counts["errors"]-counts["skipped"]
    colcon_summary = re.search(r"Summary: (\d+) tests, (\d+) errors, (\d+) failures, (\d+) skipped",
                              (artifacts/"g6/colcon-test-result.log").read_text())
    if colcon_summary is None:
        raise ValueError("missing final colcon test-result summary")
    report = dict(status=("FINAL REVIEW PACKAGE; regression failure and mission acceptance unresolved"
                          if any(c["exit"] != 0 for c in checks["checks"])
                          else "CHARACTERIZATION READY FOR FINAL REVIEW; mission acceptance unresolved"),
        source_head=read(artifacts/"g6/initial-state.json")["head"], scenario_rows=rows,
        reviewed_g3_metrics=all_metrics, replay=reviewed, faults=read(artifacts/"g5/summary.json"),
        final_checks=checks, additional_pytest_counts=counts,
        colcon_reported_counts=dict(zip(("tests", "errors", "failures", "skipped"), map(int, colcon_summary.groups()))),
        targeted_gateway_recheck=read(artifacts/"g6/gateway-recheck.json"),
        regression_interpretation="Initial full suite has one unique logging assertion failure plus its CTest wrapper; one diagnostic case rerun passes. Original suite remains failed, cause unresolved; no assertion or gateway change.",
        approved_mission_accuracy_resource_thresholds=None,
        limits=["Sparse and long-run LIO errors retained; no tuning",
               "Nominal square did not physically close; closure coverage remains absent",
               "Map point count/confirmed eviction/backlog/complete long-run ingestion unmeasured",
               "Moving delivery gaps remain; F accepted only startup deferral",
               "Wrong sensor frames can coexist with fresh canonical output; no continuous supervisor",
               "Accelerated replay loses 18 IMU callbacks despite full observer receipt/fresh output",
               "Raw LiDAR has no per-point time; 100 Hz IMU aliasing and D2 tuning deferred",
               "Zero configured simulation noise and uncalibrated covariance do not establish hardware accuracy",
               "No Pi, physical calibration/encoder-slip, outdoor or mission accuracy/resource acceptance"],
        interpretation="Retained functional passes do not accept accuracy, continuous availability or safe degraded autonomous motion")
    short_trajectories(all_metrics, folder/"short-trajectories.png")
    long_relative = "Rover/artifacts/localization/g3/long-straight-01"
    trajectory_plot(ROOT/long_relative, all_metrics[long_relative], folder/"long-trajectories.png", long=True)
    inputs.extend([Path(__file__), artifacts/"g3/long-position-error.png", artifacts/"g3/long-resources.png"])
    report["source_sha256"] = {str(p.relative_to(ROOT)): sha(p) for p in inputs}
    report["figures"] = ["short-trajectories.png", "long-trajectories.png",
                         "../../g3/long-position-error.png", "../../g3/long-resources.png"]
    (folder/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    products = [p for p in folder.iterdir() if p.is_file()]
    (folder/"output-sha256.json").write_text(json.dumps({p.name: sha(p) for p in products}, indent=2)+"\n")
    print("Generated", len(rows), "scenario/stream rows and trajectory plots:", folder)


if __name__ == "__main__":
    main()
