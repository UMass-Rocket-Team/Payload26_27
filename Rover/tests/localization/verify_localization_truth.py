#!/usr/bin/env python3
"""Opt-in G1 truth audit and G2 short scenarios; run serially in the ROS container.

Uses tracked test-only headless/scene fixtures and existing scripted C&C. Adds
only native Gazebo OdometryPublisher to the launch-owned model, plus a one-way
bridge. No truth enters the estimator or ROS TF. All scoring is offline.

  python3 Rover/tests/localization/verify_localization_truth.py \
      --output Rover/artifacts/localization/g1/smoke --domain 207

Use --scenario/--scene/--seed for the G2 short suite. No long-run acceptance.
"""
import argparse
from collections import Counter
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import platform
import re
import shutil
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from localization_scenarios import SCENARIOS, SCENES, motion_steps

ROVER = Path(__file__).resolve().parents[2]
STARTED = re.compile(r"\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]")
FINISHED = re.compile(r"\[INFO\] \[([^\]]+)\]: process has finished cleanly")


def stamp_ns(header):
    s = header["stamp"]
    return s["sec"] * 10**9 + s["nanosec"]


def pose_row(message):
    pose = message["pose"]["pose"]
    return [stamp_ns(message["header"]),
            *[pose["position"][k] for k in ("x", "y", "z")],
            *[pose["orientation"][k] for k in ("x", "y", "z", "w")]]


def clean_poses(rows):
    """Reject regressions/invalid poses; exclude every ambiguous duplicate stamp."""
    a = np.asarray(rows, dtype=float)
    assert a.ndim == 2 and a.shape[1] == 8 and len(a) > 1, "insufficient poses"
    assert np.isfinite(a).all() and np.all(a[:, 0] > 0), "invalid pose/stamp"
    assert np.all(np.diff(a[:, 0]) >= 0), "regressing acquisition stamps"
    assert np.max(np.abs(np.linalg.norm(a[:, 4:], axis=1)-1)) < 1e-6, "invalid quaternion"
    # Quaternion sign alone does not change the represented pose.
    ambiguous = set()
    for previous, current in zip(a, a[1:]):
        if current[0] == previous[0] and (
                not np.array_equal(current[1:4], previous[1:4]) or
                not (np.array_equal(current[4:], previous[4:]) or
                     np.array_equal(current[4:], -previous[4:]))):
            ambiguous.add(current[0])
    unique = np.r_[True, np.diff(a[:, 0]) != 0]
    keep = unique & ~np.isin(a[:, 0], list(ambiguous))
    a = a[keep]
    assert len(a) > 1, "insufficient unambiguous poses"
    return a, dict(raw_count=len(rows), usable_count=len(a),
                   repeated_stamp_count=int((~unique).sum()),
                   ambiguous_stamp_count=len(ambiguous),
                   max_gap_s=float(np.diff(a[:, 0]).max()/1e9))


def interpolate(rows, stamps, max_gap_ns):
    """Exact samples need no bracket; other samples require a bounded bracket."""
    stamps = np.asarray(stamps)
    times = rows[:, 0]
    right = np.searchsorted(times, stamps)
    clipped = np.clip(right, 0, len(times)-1)
    exact = (right < len(times)) & (times[clipped] == stamps)
    bracket = (right > 0) & (right < len(times))
    hi = np.clip(right, 1, len(times)-1)
    valid = exact | (bracket & (times[hi]-times[hi-1] <= max_gap_ns))
    selected = stamps[valid]
    # Keep interpolation in a local epoch to avoid loss of time precision.
    epoch = times[0]
    seconds = (times-epoch)/1e9
    query = (selected-epoch)/1e9
    positions = np.column_stack([np.interp(query, seconds, rows[:, k]) for k in (1, 2, 3)])
    rotations = Slerp(seconds, Rotation.from_quat(rows[:, 4:]))(query)
    return valid, positions, rotations


def compare(rows, truth, initial_stamp, max_gap_ns):
    """One initial SE(3) alignment per odometry frame, at the SAME timestamp."""
    e_valid, ep0, er0 = interpolate(rows, [initial_stamp], max_gap_ns)
    g_valid, gp0, gr0 = interpolate(truth, [initial_stamp], max_gap_ns)
    assert e_valid.all() and g_valid.all(), "unsupported common alignment time"
    rotation = gr0[0] * er0[0].inv()
    translation = gp0[0] - rotation.apply(ep0[0])
    supported, _, _ = interpolate(truth, rows[:, 0], max_gap_ns)
    valid = supported.copy()
    valid &= rows[:, 0] >= initial_stamp
    # Recompute after applying the common scoring start, without hiding coverage.
    selected = rows[valid]
    _, gp, gr = interpolate(truth, selected[:, 0], max_gap_ns)
    assert len(selected) > 1, "no comparison coverage"
    aligned_position = rotation.apply(selected[:, 1:4])+translation
    aligned_rotation = rotation * Rotation.from_quat(selected[:, 4:])
    position_error = np.linalg.norm(aligned_position-gp, axis=1)
    angle_error = (gr.inv()*aligned_rotation).magnitude()
    def heading(rot):
        # Heading is the azimuth of the full 3D body's forward axis.
        forward = rot.as_matrix()[:, :, 0]
        assert np.all(np.linalg.norm(forward[:, :2], axis=1) > 1e-9), "undefined heading"
        return np.arctan2(forward[:, 1], forward[:, 0])
    dy = heading(aligned_rotation)-heading(gr)
    dy = np.arctan2(np.sin(dy), np.cos(dy))
    return dict(alignment_stamp_ns=int(initial_stamp),
                alignment_translation_m=translation.tolist(),
                alignment_quaternion_xyzw=rotation.as_quat().tolist(),
                input_count=len(rows), paired_count=len(selected),
                before_alignment_count=int((rows[:, 0] < initial_stamp).sum()),
                unsupported_truth_count=int(((~supported) & (rows[:, 0] >= initial_stamp)).sum()),
                whole_capture_unsupported_truth_count=int((~supported).sum()),
                paired_fraction=float(len(selected)/len(rows)),
                interval_sim_s=(selected[[0, -1], 0]/1e9).tolist(),
                position_rmse_m=float(np.sqrt(np.mean(position_error**2))),
                position_max_m=float(position_error.max()), position_final_m=float(position_error[-1]),
                orientation_max_rad=float(angle_error.max()),
                heading_max_rad=float(np.abs(dy).max()), heading_final_rad=float(dy[-1]))


def analyze(capture, gap_ns, scenario="smoke"):
    streams, report = {}, {}
    for key in ("truth", "native_truth", "scene", "canonical", "wheel"):
        rows = capture[key] if key in ("scene", "native_truth") else [pose_row(m) for m in capture[key]]
        streams[key], report[key] = clean_poses(rows)
    # Score the separately retained native acquisition records. Do not fill the
    # ROS bridge's gaps or claim that ROS subscribers received these records.
    truth, bridged, scene = streams["native_truth"], streams["truth"], streams["scene"]
    report["scoring_truth"] = "native Gazebo full 3D odometry capture; ROS bridge loss reported separately"
    valid, position, rotation = interpolate(scene, truth[:, 0], gap_ns)
    assert valid.any(), "truth and scene have no common time coverage"
    report["independent_scene_check"] = dict(
        paired_count=int(valid.sum()), unmatched_count=int((~valid).sum()),
        max_position_difference_m=float(np.linalg.norm(truth[valid, 1:4]-position, axis=1).max()),
        max_orientation_difference_rad=float((rotation.inv()*Rotation.from_quat(truth[valid, 4:])).magnitude().max()))
    scene_by_stamp = {row[0]: row for row in scene}
    exact = [(row, scene_by_stamp[row[0]]) for row in truth if row[0] in scene_by_stamp]
    assert exact, "no independent exact scene/truth timestamp matches"
    exact_error = float(max(np.max(np.abs(a[1:]-b[1:])) for a, b in exact))
    assert exact_error == 0, "native truth and independent scene disagree at exact acquisition stamps"
    report["independent_scene_check"].update(exact_stamp_pairs=len(exact), exact_max_component_difference=exact_error)
    native = {row[0]: row for row in capture["native_truth"]}
    bridge_errors = []
    for row in bridged:
        assert int(row[0]) in native, "bridged truth stamp absent from native capture"
        bridge_errors.append(np.max(np.abs(row[1:]-np.array(native[int(row[0])][1:]))))
    assert max(bridge_errors) == 0, "bridge changed truth pose"
    report["bridge_exact_pose_stamp_matches"] = len(bridge_errors)
    bridge_stamps = set(bridged[:, 0])
    missing = set(native)-bridge_stamps
    report["bridge_delivery"] = dict(
        native_count=len(native), ros_count=len(bridged), missing_total=len(missing),
        before_first_ros_stamp=int(sum(t < bridged[0, 0] for t in missing)),
        missing_within_ros_coverage=int(sum(bridged[0, 0] <= t <= bridged[-1, 0] for t in missing)),
        after_last_ros_stamp=int(sum(t > bridged[-1, 0] for t in missing)))
    for key, frame in (("truth", "world"), ("canonical", "odom"), ("wheel", "wheel_odom")):
        assert {(m["header"]["frame_id"], m["child_frame_id"]) for m in capture[key]} == {(frame, "base_link")}
        for m in capture[key]:
            twist = m["twist"]["twist"]
            assert np.isfinite([*[twist[part][axis] for part in ("linear", "angular") for axis in ("x", "y", "z")],
                                *m["pose"]["covariance"], *m["twist"]["covariance"]]).all(), "nonfinite twist/covariance"
    earliest = max(streams[k][0, 0] for k in ("truth", "canonical", "wheel"))
    candidates = streams["canonical"][:, 0]
    candidates = candidates[candidates >= earliest]
    supported = (interpolate(truth, candidates, gap_ns)[0] &
                 interpolate(streams["wheel"], candidates, gap_ns)[0])
    assert supported.any(), "no supported common alignment timestamp"
    initial = candidates[supported][0]
    report["alignment"] = "one initial rigid pose per independent frame at common timestamp; no trajectory fit"
    for key in ("canonical", "wheel"):
        report[key]["comparison"] = compare(streams[key], truth, initial, gap_ns)
    canonical = {stamp_ns(m["header"]): m for m in capture["canonical"]}
    edges = Counter()
    body_stamps = set()
    for message in capture["tf"]:
        edges[(message["header"]["frame_id"], message["child_frame_id"])] += 1
        if message["child_frame_id"] != "base_link":
            continue
        assert message["header"]["frame_id"] == "odom", "competing body TF edge"
        stamp = stamp_ns(message["header"])
        assert stamp not in body_stamps, "duplicate canonical body TF stamp"
        body_stamps.add(stamp)
        estimate = canonical[stamp]
        assert message["transform"]["translation"] == estimate["pose"]["pose"]["position"]
        assert message["transform"]["rotation"] == estimate["pose"]["pose"]["orientation"]
    assert body_stamps, "missing canonical body TF"
    assert not any(m["child_frame_id"] == "base_link" for m in capture["tf_static"])
    report["tf"] = dict(edges={" -> ".join(k): v for k, v in edges.items()},
                        exact_body_matches=len(body_stamps), duplicate_body_stamps=0)
    # Determine actual segments from observed source requests, never wall duration.
    transitions = []
    for m in capture["requests"]:
        pair = [m["twist"]["linear"]["x"], m["twist"]["angular"]["z"]]
        if not transitions or pair != transitions[-1][1]:
            transitions.append((stamp_ns(m["header"]), pair))
    transitions.append((stamp_ns(capture["requests"][-1]["header"]), [0, 0]))
    first_motion = next((t for t, request in transitions if any(request)), None)
    report["first_nonzero_request_sim_s"] = None if first_motion is None else first_motion/1e9
    for key, data in streams.items():
        gaps = np.diff(data[:, 0])/1e9
        before = np.ones(len(gaps), dtype=bool) if first_motion is None else data[1:, 0] < first_motion
        moving = np.zeros(len(gaps), dtype=bool) if first_motion is None else data[:-1, 0] >= first_motion
        report[key]["rate_hz"] = float((len(data)-1)/((data[-1, 0]-data[0, 0])/1e9))
        report[key]["max_gap_before_motion_s"] = float(gaps[before].max()) if before.any() else None
        report[key]["max_gap_from_motion_s"] = float(gaps[moving].max()) if moving.any() else None
    segments = []
    for (start, command), (end, _) in zip(transitions, transitions[1:]):
        use = truth[(truth[:, 0] >= start) & (truth[:, 0] < end)]
        if len(use) < 2:
            continue
        delta = Rotation.from_quat(use[0, 4:]).inv().apply(use[-1, 1:4]-use[0, 1:4])
        angle = (Rotation.from_quat(use[0, 4:]).inv()*Rotation.from_quat(use[-1, 4:])).as_rotvec()
        segments.append(dict(request=command, interval_sim_s=[start/1e9, end/1e9],
                             body_displacement_m=delta.tolist(), rotation_vector_rad=angle.tolist(),
                             travel_3d_m=float(np.linalg.norm(np.diff(use[:, 1:4], axis=0), axis=1).sum())))
    # Verify the complete requested sequence, rather than assuming the source
    # executed every step or that a command duration proves actual motion.
    expected = []
    for step in motion_steps(scenario):
        pair = [step["linear_mps"], step["angular_radps"]]
        if not expected or pair != expected[-1]:
            expected.append(pair)
    assert [request for _, request in transitions[:-1]] == expected, "incomplete/changed requested motion sequence"
    assert len(segments) == len(expected), "missing truth coverage for a motion segment"
    for segment in segments:
        v, w = segment["request"]
        if v:
            assert v*segment["body_displacement_m"][0] > 0, "actual translation has wrong/zero sign"
        if w:
            assert w*segment["rotation_vector_rad"][2] > 0, "actual rotation has wrong/zero sign"
    report["motion_segments"] = segments
    trajectory = truth[truth[:, 0] >= initial]
    total_rotation = Rotation.from_quat(trajectory[:, 4:])
    # Endpoint separation is measured even for the nominal square; no closure
    # tolerance or successful physical-square claim is inferred from commands.
    report["actual_trajectory"] = dict(
        interval_sim_s=(trajectory[[0, -1], 0]/1e9).tolist(),
        travel_3d_m=float(np.linalg.norm(np.diff(trajectory[:, 1:4], axis=0), axis=1).sum()),
        endpoint_separation_m=float(np.linalg.norm(trajectory[-1, 1:4]-trajectory[0, 1:4])),
        endpoint_orientation_rad=float((total_rotation[0].inv()*total_rotation[-1]).magnitude()),
        unwrapped_heading_change_rad=float(np.diff(np.unwrap(total_rotation.as_euler("xyz")[:, 2])).sum()),
        note="Measured path; square commands do not establish actual geometric closure.")
    clock = np.array(capture["clock"])
    assert len(clock) > 1 and np.all(np.diff(clock[:, 0]) >= 0), "clock regression"
    report["epoch"] = dict(clock_interval_sim_s=(clock[[0, -1], 0]/1e9).tolist(),
                           truth_interval_sim_s=(truth[[0, -1], 0]/1e9).tolist())
    assert truth[0, 0] >= clock[0, 0] and truth[-1, 0] <= clock[-1, 0]+gap_ns
    report["interpretation"] = "Functional scenario checks and characterization only; no mission accuracy or estimator-receipt acceptance"
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--domain", required=True, type=int)
    parser.add_argument("--timeout", type=float, default=120, help="whole-run monotonic wall deadline, seconds")
    parser.add_argument("--truth-hz", type=float, default=50)
    parser.add_argument("--scenario", choices=SCENARIOS, default="smoke")
    parser.add_argument("--scene", choices=SCENES, default="rich")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--min-sim-duration", type=float, default=0,
                        help="minimum simulated seconds observed after C&C starts; script must also finish")
    parser.add_argument("--profile-resources", action="store_true",
                        help="passive CPU/RSS sampling and sensor/output receipt metadata; retain clock at 100 Hz")
    parser.add_argument("--record-bag", action="store_true",
                        help="selective test-only rosbag2 recording, including original sensor payloads")
    parser.add_argument("--fault", choices=("drop_imu", "delay_lidar", "bad_imu_frame", "bad_lidar_frame"),
                        help="G5: one bounded test-only estimator input fault; stationary scenario required")
    parser.add_argument("--max-interpolation-gap-ms", type=float, default=20,
                        help="data validity bound, not a motion/error acceptance threshold")
    parser.add_argument("--analyze-only", action="store_true", help="write a separate recheck; retain original runtime results")
    args = parser.parse_args()
    assert not args.fault or (args.scenario == "stationary" and not args.analyze_only), "fault runs require zero-motion stationary scenario"
    assert 0 <= args.domain <= 232 and 0 <= args.seed <= 2**32-1
    assert all(math.isfinite(v) and v > 0 for v in (args.timeout, args.truth_hz, args.max_interpolation_gap_ms))
    assert math.isfinite(args.min_sim_duration) and args.min_sim_duration >= 0
    if args.scenario == "long_straight" and not args.analyze_only:
        assert args.min_sim_duration >= 900 and args.timeout > 910, "long run requires 900 sim seconds and a sufficient wall deadline"
    if args.analyze_only:
        folder = args.output.resolve()
        capture_path = folder/"capture.json"
        recorded = json.loads((folder/"measurements.json").read_text())
        recheck = dict(analysis=analyze(json.loads(capture_path.read_text()), args.max_interpolation_gap_ms*1e6,
                                      recorded.get("scenario", "smoke")),
                       capture_sha256=hashlib.sha256(capture_path.read_bytes()).hexdigest(),
                       runtime_measurements_sha256=hashlib.sha256((folder/"measurements.json").read_bytes()).hexdigest(),
                       analysis_probe_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
        (folder/"analysis-recheck.json").write_text(json.dumps(recheck, indent=2)+"\n")
        print(json.dumps(recheck, indent=2))
        return
    # ROS imports stay out of offline interpolation/alignment tests.
    import rclpy
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.parameter import parameter_value_to_python
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict as as_dict
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TwistStamped
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from gz.transport13 import Node as GzNode
    from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
    from gz.msgs10.pose_v_pb2 import Pose_V
    import yaml

    assert not any("f-package/ws" in os.environ.get(k, "") for k in ("AMENT_PREFIX_PATH", "LD_LIBRARY_PATH"))
    assert not any(os.environ.get(k) for k in ("LD_PRELOAD", "LD_AUDIT")), "diagnostic injection is not the G baseline"
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    (folder/"tmp").mkdir()
    fixtures = Path(__file__).resolve().parent/"fixtures/headless-bin"
    fixture_paths = [fixtures/"gz", Path(__file__).with_name("localization_scenarios.py")]
    assert all(p.is_file() for p in fixture_paths), "tracked G2 test fixtures required"
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               GZ_PARTITION="localization-g2-"+uuid.uuid4().hex, TMPDIR=str(folder/"tmp"),
               ROS_LOG_DIR=str(folder/"ros-logs"), LIBGL_ALWAYS_SOFTWARE="1",
               G2_REAL_GZ=shutil.which("gz"), G2_SCENE=args.scene, G2_SEED=str(args.seed),
               G2_RUN_ROOT=str(folder))
    env["PATH"] = os.pathsep.join([str(fixtures), env["PATH"]])
    for k in ("DISPLAY", "WAYLAND_DISPLAY"):
        env.pop(k, None)
    os.environ.update({k: env[k] for k in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE", "GZ_PARTITION")})
    steps = motion_steps(args.scenario)
    (folder/"motion.yaml").write_text(yaml.safe_dump(dict(steps=steps)))
    command = ["ros2", "launch", str(ROVER/"launch/localization_sim_launch.py"),
               "input_mode:=scripted", "script_path:="+str(folder/"motion.yaml")]
    if args.fault:
        from localization_faults import INPUT_TOPICS
        command += ["imu_topic:="+INPUT_TOPICS["imu"], "lidar_topic:="+INPUT_TOPICS["lidar"]]
    result = dict(result="INCOMPLETE", command=command, domain=args.domain, partition=env["GZ_PARTITION"],
                  scenario=args.scenario, scene=args.scene, seed=args.seed,
                  requested_duration_wall_s=sum(s["duration_sec"] for s in steps),
                  min_sim_duration_s=args.min_sim_duration, profile_resources=args.profile_resources,
                  platform=platform.platform(), machine=platform.machine(),
                  fixture_sha256={str(p.relative_to(ROVER)): hashlib.sha256(p.read_bytes()).hexdigest() for p in fixture_paths},
                  environment={k: env.get(k) for k in ("AMENT_PREFIX_PATH", "LD_LIBRARY_PATH", "LD_PRELOAD")},
                  truth_hz=args.truth_hz, max_interpolation_gap_ms=args.max_interpolation_gap_ms)
    capture = {k: [] for k in ("truth", "native_truth", "scene", "canonical", "wheel", "requests", "commands", "clock", "tf", "tf_static")}
    latest_clock, clock_seen = [0], [0]
    receipts = {key: [] for key in ("truth", "canonical", "wheel", "imu", "lidar")}
    if args.profile_resources:
        capture["receipts"] = receipts
    description, entity_ids = [], set()
    rclpy.init()
    node = rclpy.create_node("localization_truth_verification")
    bag = None
    if args.record_bag:
        from localization_bag import SelectiveRecorder
        bag = SelectiveRecorder(node, folder)
    faults = None
    if args.fault:
        from localization_faults import FaultProbe
        faults = FaultProbe(node, folder, latest_clock, args.fault)
    native = GzNode()
    def truth_cb(msg):
        p, q = msg.pose.position, msg.pose.orientation
        capture["native_truth"].append([msg.header.stamp.sec*10**9+msg.header.stamp.nsec,
                                        p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    def scene_cb(msg):
        for pose in msg.pose:
            if pose.name == "tracked_rover":
                entity_ids.add(pose.id)
                p, q = pose.position, pose.orientation
                capture["scene"].append([msg.header.stamp.sec*10**9+msg.header.stamp.nsec,
                                         p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    assert native.subscribe(GzOdometry, "/ground_truth/odom", truth_cb)
    assert native.subscribe(Pose_V, "/world/rover_flat/pose/info", scene_cb)
    def receive(message, key):
        capture[key].append(as_dict(message))
        if args.profile_resources and key in receipts:
            receipts[key].append([message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                                  time.monotonic(), latest_clock[0]])
    for key, topic, kind in [("truth", "/ground_truth/odom", Odometry), ("canonical", "/odom", Odometry),
                             ("wheel", "/diff_drive_controller/odom", Odometry),
                             ("requests", "/rover/cmd_vel", TwistStamped),
                             ("commands", "/diff_drive_controller/cmd_vel", TwistStamped)]:
        node.create_subscription(kind, topic, lambda m, key=key: receive(m, key), qos_profile_sensor_data)
    def clock_cb(message):
        stamp = message.clock.sec*10**9+message.clock.nanosec
        clock_seen[0] += 1
        previous = latest_clock[0]
        latest_clock[0] = stamp
        if (not args.profile_resources or not capture["clock"] or stamp < previous
                or stamp-capture["clock"][-1][0] >= 10_000_000):
            capture["clock"].append([stamp, time.monotonic()])
    node.create_subscription(Clock, "/clock", clock_cb, qos_profile_sensor_data)
    if args.profile_resources:
        from sensor_msgs.msg import Imu, PointCloud2
        def input_cb(message, key):
            receipts[key].append([message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                                  time.monotonic(), latest_clock[0]])
        node.create_subscription(Imu, "/imu/data", lambda m: input_cb(m, "imu"), qos_profile_sensor_data)
        node.create_subscription(PointCloud2, "/lidar/points", lambda m: input_cb(m, "lidar"), qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf", lambda m: capture["tf"].extend(as_dict(t) for t in m.transforms),
                             qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf_static", lambda m: capture["tf_static"].extend(as_dict(t) for t in m.transforms),
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, "/robot_description", lambda m: description.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    log = (folder/"launch.log").open("w")
    bridge_log = (folder/"truth-bridge.log").open("w")
    process, bridge = None, None
    profiler = None
    if args.profile_resources:
        from localization_resources import ResourceRecorder
        profiler = ResourceRecorder(folder/"resources.jsonl")
    deadline = time.monotonic()+args.timeout
    def output():
        return (folder/"launch.log").read_text()
    def until(condition, seconds):
        end = min(deadline, time.monotonic()+seconds)
        while not condition():
            assert process.poll() is None, "launch exited: "+output()[-2000:]
            assert bridge is None or bridge.poll() is None, "truth bridge exited"
            assert time.monotonic() < end, "monotonic deadline: "+output()[-2000:]
            rclpy.spin_once(node, timeout_sec=.005)
            if faults:
                faults.tick()
            if profiler and time.monotonic() >= profiler.next_sample:
                started_children = [] if {"estimator", "gazebo"} <= profiler.roles.keys() else STARTED.findall(output())
                profiler.sample(latest_clock[0], started_children)
    def drain_command(cmd, name):
        with (folder/(name+".stderr")).open("w") as stderr, (folder/(name+".stdout")).open("w") as stdout:
            child = subprocess.Popen(cmd, env=env, stdout=stdout, stderr=stderr)
            try:
                until(lambda: child.poll() is not None, 12)
            finally:
                if child.poll() is None:
                    child.kill()
                child.wait(timeout=3)
        assert child.returncode == 0, name+" failed"
        return (folder/(name+".stdout")).read_text()
    try:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        until(lambda: description and entity_ids and capture["scene"], 60)
        assert len(entity_ids) == 1
        # A frame name is a label, not a request to select a link: establish the
        # actual model/body relationship independently from the expanded SDF.
        (folder/"robot_description.urdf").write_text(description[-1])
        sdf = drain_command([env["G2_REAL_GZ"], "sdf", "-p", str(folder/"robot_description.urdf")], "expanded-model")
        model = ET.fromstring(sdf).find("model")
        assert model is not None
        canonical_link = model.get("canonical_link") or model.find("link").get("name")
        assert canonical_link == "base_link", "model pose not independently established as body truth"
        body = model.find("link[@name='base_link']")
        pose = body.find("pose")
        assert pose is None or (pose.get("relative_to", "__model__") in ("", "__model__") and
                                all(float(v) == 0 for v in pose.text.split())), "nonidentity model/body transform"
        model_spec = importlib.util.spec_from_file_location("truth_rover_model", ROVER/"launch/robot_model.py")
        model_module = importlib.util.module_from_spec(model_spec)
        model_spec.loader.exec_module(model_module)
        result["model_body_audit"] = dict(canonical_link=canonical_link,
                                          model_T_base_link="identity in expanded SDF",
                                          spawn_world_xyz_m=[0, 0, model_module.nominal_spawn_height(description[-1])])
        for world in (folder/"tmp").glob("rover-sensors-*/rover_flat.sdf"):
            shutil.copyfile(world, folder/"world-used.sdf")
        assert (folder/"world-used.sdf").is_file()
        world = ET.parse(folder/"world-used.sdf").getroot().find("world")
        assert world.get("name") == "rover_flat" and world.find("spherical_coordinates") is None
        result["world_datum"] = dict(name="rover_flat", gravity=world.findtext("gravity"),
                                     landmark_models=len(world.findall("model"))-1)
        xml = ("<odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame>"
               "<dimensions>3</dimensions><odom_publish_frequency>"+str(args.truth_hz)+"</odom_publish_frequency>"
               "<odom_topic>/ground_truth/odom</odom_topic><tf_topic>/ground_truth/native_tf</tf_topic>"
               "<xyz_offset>0 0 0</xyz_offset><rpy_offset>0 0 0</rpy_offset><gaussian_noise>0</gaussian_noise>")
        from gz.msgs10.entity_plugin_v_pb2 import EntityPlugin_V
        from google.protobuf import text_format
        request = EntityPlugin_V()
        request.entity.id = next(iter(entity_ids))
        plugin = request.plugins.add()
        plugin.name, plugin.filename = "gz::sim::systems::OdometryPublisher", "gz-sim-odometry-publisher-system"
        plugin.innerxml = xml
        request_text = text_format.MessageToString(request)
        (folder/"truth-plugin-request.pbtxt").write_text(request_text)
        response = drain_command([env["G2_REAL_GZ"], "service", "-s", "/world/rover_flat/entity/system/add",
                                  "--reqtype", "gz.msgs.EntityPlugin_V", "--reptype", "gz.msgs.Boolean",
                                  "--timeout", "5000", "--req", request_text], "add-truth-plugin")
        assert "true" in response
        bridge_command = ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                          "/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                          "--ros-args", "-r", "__node:=g1_truth_bridge"]
        result["truth_bridge_command"] = bridge_command
        bridge = subprocess.Popen(bridge_command, env=env, stdout=bridge_log, stderr=subprocess.STDOUT, start_new_session=True)
        until(lambda: capture["truth"] and capture["canonical"] and capture["requests"], 60)
        # Completion follows observed steady receipt duration of the existing
        # source; motion interval boundaries are scored by acquisition stamps.
        started = time.monotonic()
        start_sim = latest_clock[0]
        result["observation_start_sim_ns"] = start_sim
        if faults:
            for name, pid in STARTED.findall(output()):
                path = Path(f"/proc/{pid}/cmdline")
                cmdline = path.read_bytes() if path.exists() else b""
                for role in ("rover_point_lio", "rover_body_odometry"):
                    if ("__node:="+role).encode() in cmdline:
                        faults.pids[role] = int(pid)
            assert len(faults.pids) == 2
            faults.arm()
        duration = sum(s["duration_sec"] for s in steps)
        until(lambda: time.monotonic()-started > duration+1 and
              latest_clock[0]-start_sim >= args.min_sim_duration*1e9, args.timeout)
        result["observed_duration_sim_s"] = (latest_clock[0]-start_sim)/1e9
        result["publishers"] = {topic: [dict(node=e.node_name, gid=list(e.endpoint_gid))
            for e in node.get_publishers_info_by_topic(topic)] for topic in
            ("/tf", "/odom", "/ground_truth/odom", "/diff_drive_controller/cmd_vel")}
        assert [e["node"] for e in result["publishers"]["/odom"]] == ["rover_body_odometry"]
        assert {e["node"] for e in result["publishers"]["/tf"]} <= {
            "rover_body_odometry", "robot_state_publisher", "diff_drive_controller"}, "unexpected TF publisher"
        assert "rover_body_odometry" in {e["node"] for e in result["publishers"]["/tf"]}
        assert [e["node"] for e in result["publishers"]["/diff_drive_controller/cmd_vel"]] == ["command_gateway"]
        client = AsyncParameterClient(node, "/diff_drive_controller")
        until(client.services_are_ready, 5)
        future = client.get_parameters(["enable_odom_tf", "odom_frame_id", "publish_rate"])
        until(future.done, 5)
        result["wheel_parameters"] = [parameter_value_to_python(v) for v in future.result().values]
        assert result["wheel_parameters"] == [False, "wheel_odom", 50.0]
        result["tf_authority_evidence"] = (
            "sole /odom publisher, expected /tf endpoints, wheel TF disabled, "
            "unique actual body edge/stamps and exact /odom pose matches; "
            "Jazzy rclpy callback metadata does not expose per-message publisher GID")
        result["observed_functional_run"] = True
        if bag:
            bag.snapshot_graph()
            effective = {}
            for name in ("/rover_point_lio", "/rover_body_odometry"):
                client = AsyncParameterClient(node, name)
                until(client.services_are_ready, 5)
                future = client.list_parameters([], depth=0)
                until(future.done, 5)
                names = future.result().result.names
                future = client.get_parameters(names)
                until(future.done, 5)
                effective[name] = dict(zip(names, [parameter_value_to_python(v) for v in future.result().values]))
            bag.metadata["effective_parameters"] = effective
    except BaseException as error:
        result["result"] = f"FAIL: {type(error).__name__}: {error}"
        raise
    finally:
        if faults:
            # Snapshot while producers still run. Failure assertions must not
            # prevent the owning launch/bridge cleanup below.
            try:
                result["fault_characterization"] = faults.close()
            except BaseException as error:
                result["fault_error"] = f"{type(error).__name__}: {error}"
        for child in (process, bridge):
            if child is not None and child.poll() is None:
                if child is bridge:
                    # ros2 run has a child executable; signal its owned group.
                    os.killpg(child.pid, signal.SIGINT)
                else:
                    child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=8)
        log.close()
        bridge_log.close()
        # Drain ROS tail after stopping both writers; avoid claiming transport
        # loss merely because the recorder shut down before its producers.
        for _ in range(100):
            rclpy.spin_once(node, timeout_sec=.001)
        native.unsubscribe("/ground_truth/odom")
        native.unsubscribe("/world/rover_flat/pose/info")
        if profiler:
            profiler.close()
        result["clock_callbacks_observed"] = clock_seen[0]
        result["clock_records_retained"] = len(capture["clock"])
        result["clock_capture_policy"] = "100 Hz acquisition-time retention, all resets retained" if args.profile_resources else "all received clock callbacks"
        if bag:
            result["selective_bag"] = bag.close()
        node.destroy_node()
        rclpy.try_shutdown()
        (folder/"capture.json").write_text(json.dumps(capture))
        result["launch_exit"] = None if process is None else process.returncode
        result["bridge_exit"] = None if bridge is None else bridge.returncode
        result["started_processes"] = STARTED.findall(output())
        finished = FINISHED.findall(output())
        result["all_children_exited_cleanly"] = {name for name, _ in result["started_processes"]} == set(finished)
        result["surviving_child_pids"] = [int(pid) for _, pid in result["started_processes"] if Path(f"/proc/{pid}").exists()]
        result["remaining_temp_files"] = [str(p) for p in (folder/"tmp").rglob("*") if p.name in ("rover_flat.sdf", "controllers.yaml")]
        (folder/"measurements.json").write_text(json.dumps(result, indent=2)+"\n")
    try:
        result["analysis"] = analyze(capture, args.max_interpolation_gap_ms*1e6, args.scenario)
        assert "fault_error" not in result, result.get("fault_error")
        assert result["launch_exit"] == 0 and result["bridge_exit"] == 0
        assert result["all_children_exited_cleanly"] and not result["surviving_child_pids"] and not result["remaining_temp_files"]
        result["functional_checks"] = "PASS"
        result["result"] = ("CHARACTERIZED_INPUT_FAULT" if args.fault else
                            "CHARACTERIZED_DEGENERATE_SCENE" if args.scene == "featureless" else "PASS_FUNCTIONAL_SCENARIO")
    except BaseException as error:
        result["result"] = f"FAIL: {type(error).__name__}: {error}"
        raise
    finally:
        (folder/"measurements.json").write_text(json.dumps(result, indent=2)+"\n")
        print(json.dumps(result, indent=2), flush=True)


if __name__ == "__main__":
    main()
