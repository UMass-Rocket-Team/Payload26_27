#!/usr/bin/env python3
"""Opt-in Component F capture and checks; run serially in the ROS container.

Starts real Gazebo and existing C&C in private ROS/Gazebo domains. Uses retained
ignored headless/landmark fixtures, never modifies the production world/model.
This is an offline validation reference, not another wheel odometry publisher.
Example (source ROS + Rover/install first):
  python3 Rover/tests/localization/verify_wheel_odometry.py localization \
      --output Rover/artifacts/localization/f/localization --domain 220
"""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rosidl_runtime_py.convert import message_to_ordereddict
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
import yaml


ROVER = Path(__file__).resolve().parents[2]
STARTED = re.compile(r"\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]")
FINISHED = re.compile(r"\[INFO\] \[([^\]]+)\]: process has finished cleanly")
SCENARIOS = ("localization", "standalone", "imu-exit", "lidar-exit", "estimator-exit")


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def header_ns(m):
    s = m["header"]["stamp"]
    return s["sec"] * 10**9 + s["nanosec"]


def yaw(q):
    return math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]),
                      1 - 2 * (q["y"]**2 + q["z"]**2))


def motion_steps(failure):
    # Durations belong to the existing source's steady wall clock. Actual
    # command stamps below define scoring windows; never assume wall == sim.
    if failure:
        values = [(0, 0, 4), (.15, 0, 3), (0, 0, 1),
                  (0, .4, 3), (0, 0, 1), (-.12, -.2, 3), (0, 0, 3)]
    else:
        values = [(0, 0, 3), (.15, 0, 4), (0, 0, 2), (-.15, 0, 4),
                  (0, 0, 2), (0, .4, 3), (0, 0, 2), (0, -.4, 3),
                  (0, 0, 2), (.10, .3, 4), (0, 0, 2),
                  (-.10, -.3, 4), (0, 0, 3)]
    return [dict(linear_mps=v, angular_radps=w, duration_sec=d) for v, w, d in values]


def stats(rows):
    t = np.array([header_ns(m) for m in rows], dtype=np.int64)
    gaps = np.diff(t) / 1e9
    assert len(t) > 10 and np.all(gaps > 0), "nonincreasing/insufficient stamps"
    return dict(count=len(t), duration_sim_s=float((t[-1]-t[0])/1e9),
                rate_hz=float((len(t)-1)/((t[-1]-t[0])/1e9)),
                median_gap_s=float(np.median(gaps)), max_gap_s=float(gaps.max()))


def model_geometry(description, cp):
    robot = ET.fromstring(description)
    geometry = {}
    for side in ("left", "right"):
        joint = robot.find(f"./joint[@name='{side}_wheel_joint']")
        link = robot.find(f"./link[@name='{side}_wheel']")
        geometry[side] = dict(
            origin_xyz=[float(x) for x in joint.find("origin").get("xyz").split()],
            axis_xyz=[float(x) for x in joint.find("axis").get("xyz").split()],
            radius_m=float(link.find("./collision/geometry/cylinder").get("radius")))
        assert geometry[side]["radius_m"] == cp["wheel_radius"]
        assert geometry[side]["axis_xyz"] == [0, 1, 0]
    assert abs(geometry["left"]["origin_xyz"][1]-geometry["right"]["origin_xyz"][1]
               - cp["wheel_separation"]) < 1e-12
    return geometry


def analyze(folder, capture, result):
    result["model_geometry"] = model_geometry((folder/"robot_description.urdf").read_text(),
                                               result["controller_parameters"])
    wheel, joints = capture["wheel"], capture["joints"]
    wheel_stats = stats(wheel)
    result["wheel_stream"] = wheel_stats
    # Functional cadence tolerance covers scheduling and transport, not accuracy.
    assert 45 < wheel_stats["rate_hz"] < 55 and wheel_stats["max_gap_s"] < .1
    expected_frame = "odom" if result["scenario"] == "standalone" else "wheel_odom"
    assert {(m["header"]["frame_id"], m["child_frame_id"]) for m in wheel} == {
        (expected_frame, "base_link")}
    for m in wheel:
        p, q = m["pose"]["pose"]["position"], m["pose"]["pose"]["orientation"]
        v, w = m["twist"]["twist"]["linear"], m["twist"]["twist"]["angular"]
        assert np.isfinite([*p.values(), *q.values(), *v.values(), *w.values(),
                              *m["pose"]["covariance"], *m["twist"]["covariance"]]).all()
        assert abs(sum(x*x for x in q.values())-1) < 1e-8
    edges = Counter((m["header"]["frame_id"], m["child_frame_id"]) for m in capture["tf"])
    assert not any(child == "base_link" and parent != "odom" for parent, child in edges)
    assert ("camera_init", "aft_mapped") not in edges
    canonical = {header_ns(m): m for m in capture["canonical"]}
    wheel_by_stamp = {header_ns(m): m for m in wheel}
    base_tf = [m for m in capture["tf"] if m["child_frame_id"] == "base_link"]
    reference = wheel_by_stamp if result["scenario"] == "standalone" else canonical
    assert base_tf and len({header_ns(m) for m in base_tf}) == len(base_tf), "duplicate body TF"
    for tf in base_tf:
        assert header_ns(tf) in reference
        odom = reference[header_ns(tf)]
        assert tf["transform"]["translation"] == odom["pose"]["pose"]["position"]
        assert tf["transform"]["rotation"] == odom["pose"]["pose"]["orientation"]
    assert not any(m["child_frame_id"] == "base_link" for m in capture["tf_static"])
    result["dynamic_tf_edges"] = {" -> ".join(k): v for k, v in edges.items()}
    result["body_tf_exact_pose_matches"] = len(base_tf)

    # Reconstruct differential-drive planar increments from measured joint angles
    # ONLY for offline validation; no command values enter this reconstruction.
    jrows = []
    for m in joints:
        names = m["name"]
        l, r = names.index("left_wheel_joint"), names.index("right_wheel_joint")
        jrows.append([header_ns(m), m["position"][l], m["position"][r],
                      m["velocity"][l], m["velocity"][r]])
    j = np.array(jrows)
    assert np.all(np.diff(j[:, 0]) > 0)
    result["joint_stream"] = stats(joints)
    wt = np.array([header_ns(m) for m in wheel], dtype=np.int64)
    select = (wt >= j[0, 0]) & (wt <= j[-1, 0])
    selected = [m for m, use in zip(wheel, select) if use]
    t = wt[select]
    assert len(t) > .98 * len(wheel), "insufficient joint feedback coverage"
    left = np.interp(t.astype(float), j[:, 0], j[:, 1])
    right = np.interp(t.astype(float), j[:, 0], j[:, 2])
    radius = result["controller_parameters"]["wheel_radius"]
    separation = result["controller_parameters"]["wheel_separation"]
    ds, da = radius * np.diff((left+right)/2), radius * np.diff(right-left)/separation
    wyaw = np.unwrap([yaw(m["pose"]["pose"]["orientation"]) for m in selected])
    p = np.array([[m["pose"]["pose"]["position"][k] for k in ("x", "y")] for m in selected])
    dyaw = np.diff(wyaw)
    # Exact arc projection, including reverse signed distance.
    signed_ds = np.sum(np.diff(p, axis=0) * np.c_[np.cos(wyaw[:-1]+dyaw/2),
                                                  np.sin(wyaw[:-1]+dyaw/2)], axis=1)
    scale = np.sinc(dyaw/(2*np.pi))
    signed_ds /= scale
    distance_error, angle_error = signed_ds-ds, dyaw-da
    result["feedback_reconstruction"] = dict(
        paired_samples=len(t), wheel_samples=len(wheel),
        max_increment_distance_error_m=float(np.max(np.abs(distance_error))),
        max_increment_angle_error_rad=float(np.max(np.abs(angle_error))),
        cumulative_distance_error_m=float(np.sum(distance_error)),
        cumulative_angle_error_rad=float(np.sum(angle_error)))
    # Published feedback is 100 Hz; controller integrates at physics updates.
    # 0.3 mm / 0.006 rad permits <=1 feedback interval at transient speed.
    assert np.max(np.abs(distance_error)) < .0003, result["feedback_reconstruction"]
    assert np.max(np.abs(angle_error)) < .006, result["feedback_reconstruction"]

    # The configured rolling window smooths measured joint-position derivatives.
    # Account for that window before comparing the reported body twist.
    dt = np.diff(j[:, 0])/1e9
    joint_v = radius*np.diff((j[:, 1]+j[:, 2])/2)/dt
    joint_w = radius*np.diff(j[:, 2]-j[:, 1])/separation/dt
    window = result["controller_parameters"]["velocity_rolling_window_size"]
    def rolling(values):
        return np.array([values[max(0, k-window+1):k+1].mean() for k in range(len(values))])
    expected_v = np.interp(t.astype(float), j[1:, 0], rolling(joint_v))
    expected_w = np.interp(t.astype(float), j[1:, 0], rolling(joint_w))
    actual_v = np.array([m["twist"]["twist"]["linear"]["x"] for m in selected])
    actual_w = np.array([m["twist"]["twist"]["angular"]["z"] for m in selected])
    result["feedback_twist"] = dict(
        max_linear_difference_mps=float(np.abs(expected_v-actual_v).max()),
        max_angular_difference_radps=float(np.abs(expected_w-actual_w).max()),
        rolling_window_samples=window)
    # Allow two 100 Hz feedback intervals at the gateway's acceleration limits
    # (0.3 m/s^2 and 0.75 rad/s^2), covering asynchronous sampled derivatives.
    assert np.abs(expected_v-actual_v).max() < .006, result["feedback_twist"]
    assert np.abs(expected_w-actual_w).max() < .015, result["feedback_twist"]

    # Native Gazebo model pose is base_link: the model's first link. Preserve
    # acquisition stamps, interpolate only between truth samples <=20 ms apart.
    raw_truth = np.array(capture["truth"])
    assert len(raw_truth) > 10 and np.isfinite(raw_truth).all() and np.all(np.diff(raw_truth[:, 0]) >= 0)
    repeated = np.r_[False, np.diff(raw_truth[:, 0]) == 0]
    changes = np.abs(raw_truth[1:, 1:][repeated[1:]]-raw_truth[:-1, 1:][repeated[1:]])
    max_repeated_change = float(changes.max()) if changes.size else 0.
    # PosePublisher can emit slightly differing paused poses at the same stamp.
    # Exclude ambiguous timestamps entirely; report them and unmatched coverage.
    # Do not pick whichever duplicate happens to improve the score.
    changed_repeat = repeated[1:] & np.any(raw_truth[1:, 1:] != raw_truth[:-1, 1:], axis=1)
    ambiguous_stamps = np.unique(raw_truth[1:, 0][changed_repeat])
    truth = raw_truth[(~repeated) & (~np.isin(raw_truth[:, 0], ambiguous_stamps))]
    pos, yaw_truth = truth[:, 1:3], np.unwrap(truth[:, 4])
    idx = np.searchsorted(truth[:, 0], wt)
    mask = (idx > 0) & (idx < len(truth))
    safe_idx = np.clip(idx, 1, len(truth)-1)
    mask &= truth[safe_idx, 0] - truth[safe_idx-1, 0] <= 20e6
    use_wheel = [m for m, keep in zip(wheel, mask) if keep]
    times = wt[mask].astype(float)
    assert len(times) > .98 * len(wheel), "truth coverage <98%"
    g = np.c_[np.interp(times, truth[:, 0], pos[:, 0]), np.interp(times, truth[:, 0], pos[:, 1])]
    gy = np.interp(times, truth[:, 0], yaw_truth)
    wp = np.array([[m["pose"]["pose"]["position"][k] for k in ("x", "y")] for m in use_wheel])
    wy = np.unwrap([yaw(m["pose"]["pose"]["orientation"]) for m in use_wheel])
    theta = gy[0]-wy[0]
    rotation = np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
    aligned = (wp-wp[0])@rotation.T+g[0]
    error = np.linalg.norm(aligned-g, axis=1)
    heading_error = np.arctan2(np.sin(wy+theta-gy), np.cos(wy+theta-gy))
    truth_travel = np.linalg.norm(np.diff(g, axis=0), axis=1).sum()
    result["truth_comparison"] = dict(
        alignment="one common initial planar pose; no trajectory fit",
        paired_samples=len(times), unmatched_wheel_samples=len(wheel)-len(times),
        truth_sample_count=len(truth), truth_message_count=len(raw_truth),
        repeated_frozen_truth_stamps=int(repeated.sum()),
        max_repeated_truth_change_m_or_rad=max_repeated_change,
        excluded_ambiguous_truth_stamps=len(ambiguous_stamps),
        max_truth_gap_s=float(np.diff(truth[:, 0]).max()/1e9),
        interval_sim_s=[float(times[0]/1e9), float(times[-1]/1e9)],
        travel_xy_m=float(truth_travel), position_rmse_m=float(np.sqrt(np.mean(error**2))),
        position_max_m=float(error.max()), position_final_m=float(error[-1]),
        heading_max_rad=float(np.abs(heading_error).max()), heading_final_rad=float(heading_error[-1]),
        actual_final_displacement_m=float(np.linalg.norm(g[-1]-g[0])),
        wheel_final_displacement_m=float(np.linalg.norm(wp[-1]-wp[0])),
        final_error_over_travel=float(error[-1]/truth_travel))
    # Boundaries come from observed REQUESTS, not commanded distance as truth.
    commands = capture["requests"]
    transitions = []
    for m in commands:
        pair = [m["twist"]["linear"]["x"], m["twist"]["angular"]["z"]]
        if not transitions or pair != transitions[-1][1]:
            transitions.append((header_ns(m), pair))
    transitions.append((header_ns(commands[-1]), [0, 0]))
    result["motion_segments"] = []
    for (start, pair), (end, _) in zip(transitions, transitions[1:]):
        # Exclude first 0.8 s of each segment to separate ramp/settling.
        m = (times >= start+int(.8e9)) & (times < end)
        if m.sum() < 5:
            continue
        a, b = np.flatnonzero(m)[[0, -1]]
        body_delta = np.array([[math.cos(gy[a]), math.sin(gy[a])],
                               [-math.sin(gy[a]), math.cos(gy[a])]])@(g[b]-g[a])
        wheel_delta = np.array([[math.cos(wy[a]), math.sin(wy[a])],
                                [-math.sin(wy[a]), math.cos(wy[a])]])@(wp[b]-wp[a])
        segment = dict(request_linear_mps=pair[0], request_angular_radps=pair[1],
                       interval_sim_s=[float(times[a]/1e9), float(times[b]/1e9)],
                       actual_forward_m=float(body_delta[0]), wheel_forward_m=float(wheel_delta[0]),
                       actual_yaw_rad=float(gy[b]-gy[a]), wheel_yaw_rad=float(wy[b]-wy[a]),
                       actual_travel_m=float(np.linalg.norm(np.diff(g[a:b+1], axis=0), axis=1).sum()),
                       wheel_travel_m=float(np.linalg.norm(np.diff(wp[a:b+1], axis=0), axis=1).sum()))
        if pair[0]:
            assert pair[0]*body_delta[0] > 0 and pair[0]*wheel_delta[0] > 0, segment
        if pair[1]:
            assert pair[1]*(gy[b]-gy[a]) > 0 and pair[1]*(wy[b]-wy[a]) > 0, segment
        if pair == [0, 0]:
            # Functional stop criterion, not a mission accuracy threshold.
            assert segment["actual_travel_m"] < .02 and segment["wheel_travel_m"] < .02, segment
        result["motion_segments"].append(segment)
    assert any(s["request_linear_mps"] > 0 for s in result["motion_segments"])
    assert any(s["request_linear_mps"] < 0 for s in result["motion_segments"])
    assert any(s["request_angular_radps"] > 0 for s in result["motion_segments"])
    result["accuracy_note"] = "Characterization only; no mission error threshold or physical calibration."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=SCENARIOS)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--domain", required=True, type=int)
    parser.add_argument("--analyze-only", action="store_true", help="Recheck a retained capture without starting ROS/Gazebo")
    args = parser.parse_args()
    folder = args.output.resolve()
    if args.analyze_only:
        capture = json.loads((folder/"capture.json").read_text())
        result = json.loads((folder/"measurements.json").read_text())
        assert result["scenario"] == args.scenario and result["result"] == "PASS"
        analyze(folder, capture, result)
        (folder/"measurements.json").write_text(json.dumps(result, indent=2)+"\n")
        print(json.dumps(result, indent=2))
        return
    folder.mkdir(parents=True, exist_ok=False)
    (folder/"tmp").mkdir()
    fixtures = ROVER/"artifacts/localization"
    assert (fixtures/"a0/headless-bin/gz").is_file()
    assert (fixtures/"d2/course-bin/gz").is_file()
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               GZ_PARTITION="wheel-f-"+uuid.uuid4().hex, TMPDIR=str(folder/"tmp"),
               ROS_LOG_DIR=str(folder/"ros-logs"), LIBGL_ALWAYS_SOFTWARE="1",
               A0_REAL_GZ=shutil.which("gz"), B2_HEADLESS_GZ=str(fixtures/"a0/headless-bin/gz"))
    env["PATH"] = os.pathsep.join([str(fixtures/"d2/course-bin"), str(fixtures/"a0/headless-bin"), env["PATH"]])
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    os.environ.update({k: env[k] for k in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE", "GZ_PARTITION")})
    steps = motion_steps(args.scenario.endswith("-exit"))
    (folder/"motion.yaml").write_text(yaml.safe_dump(dict(steps=steps)))
    launch = "cnc_sim_launch.py" if args.scenario == "standalone" else "localization_sim_launch.py"
    command = ["ros2", "launch", str(ROVER/"launch"/launch), "input_mode:=scripted",
               "script_path:="+str(folder/"motion.yaml")]
    # Standalone retains both sensors for equivalent geometry/loading, without LIO.
    if args.scenario == "standalone":
        command += ["lidar_enabled:=true", "imu_enabled:=true"]
    result = dict(result="INCOMPLETE", scenario=args.scenario, command=command,
                  domain=args.domain, partition=env["GZ_PARTITION"],
                  source_clock="steady wall durations; scored using acquisition sim stamps")
    capture = {k: [] for k in ("wheel", "joints", "requests", "commands", "tf", "tf_static",
                                "canonical", "truth", "imu", "lidar", "native", "clock")}
    description = []
    rclpy.init()
    node = rclpy.create_node("wheel_odometry_verification")
    native = GzNode()
    truth_topic = "/world/rover_flat/pose/info"

    def truth_cb(msg):
        for p in msg.pose:
            if p.name == "tracked_rover":
                q = p.orientation
                angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                capture["truth"].append([msg.header.stamp.sec*10**9+msg.header.stamp.nsec,
                                         p.position.x, p.position.y, p.position.z, angle])
                return

    assert native.subscribe(Pose_V, truth_topic, truth_cb)
    for key, topic, kind in [("wheel", "/diff_drive_controller/odom", Odometry),
                              ("joints", "/joint_states", JointState),
                              ("requests", "/rover/cmd_vel", TwistStamped),
                              ("commands", "/diff_drive_controller/cmd_vel", TwistStamped),
                              ("canonical", "/odom", Odometry)]:
        node.create_subscription(kind, topic,
            lambda m, key=key: capture[key].append(message_to_ordereddict(m)), qos_profile_sensor_data)
    for key, topic, kind in [("imu", "/imu/data", Imu), ("lidar", "/lidar/points", PointCloud2),
                              ("native", "/aft_mapped_to_init", Odometry)]:
        node.create_subscription(kind, topic,
            lambda m, key=key: capture[key].append([ns(m.header.stamp), time.monotonic()]), qos_profile_sensor_data)
    node.create_subscription(Clock, "/clock", lambda m: capture["clock"].append([ns(m.clock), time.monotonic()]), qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf", lambda m: capture["tf"].extend(message_to_ordereddict(t) for t in m.transforms), qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf_static", lambda m: capture["tf_static"].extend(message_to_ordereddict(t) for t in m.transforms), QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, "/robot_description", lambda m: description.append(m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    log = (folder/"launch.log").open("w")
    proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def output():
        return (folder/"launch.log").read_text()

    def until(condition, timeout=90):
        deadline = time.monotonic()+timeout
        while not condition():
            assert proc.poll() is None, "launch exited: "+output()[-3000:]
            assert time.monotonic() < deadline, "deadline: "+output()[-3000:]
            rclpy.spin_once(node, timeout_sec=.005)

    def spin_for(seconds):
        start = time.monotonic()
        until(lambda: time.monotonic()-start >= seconds, seconds+3)

    def params(name, keys):
        client = AsyncParameterClient(node, name)
        until(client.services_are_ready, 15)
        future = client.get_parameters(keys)
        until(future.done, 15)
        return dict(zip(keys, [parameter_value_to_python(v) for v in future.result().values]))

    def world_control(request):
        # Service discovery can take hundreds of milliseconds. Keep draining DDS
        # while it runs, rather than causing observer-side queue loss ourselves.
        response = subprocess.Popen([env["A0_REAL_GZ"], "service", "-s", "/world/rover_flat/control",
                                   "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                                   "--timeout", "3000", "--req", request],
                                  env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            until(lambda: response.poll() is not None, 6)
            stdout, stderr = response.communicate(timeout=1)
        finally:
            if response.poll() is None:
                response.kill()
                response.wait(timeout=3)
        assert response.returncode == 0 and "true" in stdout, (stdout, stderr)

    try:
        until(lambda: "Active source: scripted" in output() and len(capture["wheel"]) > 20 and description)
        keys = ["left_wheel_names", "right_wheel_names", "wheel_radius", "wheel_separation",
                "position_feedback", "open_loop", "publish_rate", "enable_odom_tf", "odom_frame_id",
                "base_frame_id", "velocity_rolling_window_size", "pose_covariance_diagonal", "twist_covariance_diagonal"]
        result["controller_parameters"] = params("diff_drive_controller", keys)
        cp = result["controller_parameters"]
        assert cp["left_wheel_names"] == ["left_wheel_joint"] and cp["right_wheel_names"] == ["right_wheel_joint"]
        expected = yaml.safe_load((ROVER/"config/drivetrain/tracked_rover_controllers.yaml").read_text())["/**/diff_drive_controller"]["ros__parameters"]
        assert cp["wheel_radius"] == expected["wheel_radius"] and cp["wheel_separation"] == expected["wheel_separation"]
        assert cp["position_feedback"] and not cp["open_loop"] and cp["publish_rate"] == 50.
        assert cp["enable_odom_tf"] == (args.scenario == "standalone")
        assert cp["odom_frame_id"] == ("odom" if args.scenario == "standalone" else "wheel_odom")
        assert cp["base_frame_id"] == "base_link"
        result["model_geometry"] = model_geometry(description[-1], cp)
        result["manager_parameters"] = params("controller_manager", ["update_rate"])
        assert result["manager_parameters"]["update_rate"] == 100
        if args.scenario != "standalone":
            result["imu_interval"] = params("rover_point_lio", ["mapping.imu_time_inte"])
            assert result["imu_interval"]["mapping.imu_time_inte"] == .01
        if args.scenario.endswith("-exit"):
            target = {"imu-exit": "rover_imu_bridge", "lidar-exit": "rover_lidar_bridge",
                      "estimator-exit": "rover_point_lio"}[args.scenario]
            found = []
            for name, pid in STARTED.findall(output()):
                p = Path(f"/proc/{pid}/cmdline")
                if p.exists() and ("__node:="+target).encode() in p.read_bytes():
                    found.append(int(pid))
            assert len(found) == 1, (target, found)
            result["injection"] = dict(target=target, pid=found[0], sim_stamp_ns=capture["clock"][-1][0])
            os.kill(found[0], signal.SIGINT)
            spin_for(1)
            result["counts_after_failure_settling"] = {k: len(v) for k, v in capture.items()}
        # Script stays publishing zero after completion. Wait by its real source
        # clock; validate actual stamped motion and signs in offline analysis.
        until(lambda: len(capture["requests"]) > 5, 10)
        spin_for(sum(s["duration_sec"] for s in steps)+1)
        assert capture["requests"][-1]["twist"]["linear"]["x"] == 0
        assert capture["requests"][-1]["twist"]["angular"]["z"] == 0
        if args.scenario == "standalone":
            world_control("pause: true")
            spin_for(.5)
            before = {k: len(v) for k, v in capture.items()}
            last_stamp = capture["clock"][-1][0]
            spin_for(1)
            result["pause_observation"] = dict(
                frozen_sim_stamp_ns=last_stamp,
                wall_window_s=1,
                wheel_messages=len(capture["wheel"])-before["wheel"],
                joint_messages=len(capture["joints"])-before["joints"],
                repeated_truth_messages=len(capture["truth"])-before["truth"],
                downstream_commands=len(capture["commands"])-before["commands"],
                scope="Whole physics pause; not isolated stale hardware feedback injection")
            assert capture["clock"][-1][0] == last_stamp
            assert all(len(capture[k]) == before[k] for k in ("wheel", "joints"))
            assert capture["truth"][-1][0] == last_stamp
            assert len(capture["commands"]) > before["commands"]+5
            world_control("pause: false")
            until(lambda: len(capture["wheel"]) > before["wheel"]+30, 10)
        result["topic_publishers"] = {
            topic: [dict(node=e.node_name, namespace=e.node_namespace, gid=list(e.endpoint_gid))
                    for e in node.get_publishers_info_by_topic(topic)]
            for topic in ("/diff_drive_controller/odom", "/diff_drive_controller/cmd_vel", "/tf", "/odom")}
        assert [e["node"] for e in result["topic_publishers"]["/diff_drive_controller/odom"]] == ["diff_drive_controller"]
        assert [e["node"] for e in result["topic_publishers"]["/diff_drive_controller/cmd_vel"]] == ["command_gateway"]
        if args.scenario == "standalone":
            assert not capture["canonical"] and not capture["native"]
        if args.scenario.endswith("-exit"):
            before = result["counts_after_failure_settling"]
            result["counts_since_failure_settling"] = {k: len(v)-before[k] for k, v in capture.items()}
            assert len(capture["canonical"]) == before["canonical"]
            failed_stream = {"imu-exit": "imu", "lidar-exit": "lidar", "estimator-exit": "native"}[args.scenario]
            assert len(capture[failed_stream]) == before[failed_stream]
            for k in ("wheel", "joints", "clock", "commands", "truth"):
                assert len(capture[k]) > before[k]+100, (k, result["counts_since_failure_settling"])
            after = [m for m in capture["wheel"] if header_ns(m) > result["injection"]["sim_stamp_ns"]+int(1e9)]
            result["post_failure_wheel_stream"] = stats(after)
            assert 45 < result["post_failure_wheel_stream"]["rate_hz"] < 55
        (folder/"robot_description.urdf").write_text(description[-1])
        analyze(folder, capture, result)
        result["result"] = "PASS"
    except BaseException as error:
        result["result"] = f"FAIL: {type(error).__name__}: {error}"
        raise
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=25)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=8)
        result["launch_exit"] = proc.returncode
        log.close()
        native.unsubscribe(truth_topic)
        node.destroy_node()
        rclpy.try_shutdown()
        started = STARTED.findall(output())
        result["started_processes"] = started
        result["finished_processes"] = FINISHED.findall(output())
        result["all_children_exited_cleanly"] = {name for name, _ in started} == set(result["finished_processes"])
        result["surviving_child_pids"] = [int(pid) for _, pid in started if Path(f"/proc/{pid}").exists()]
        result["remaining_temp_worlds"] = [str(p) for p in (folder/"tmp").rglob("*.sdf")]
        result["remaining_temp_controllers"] = [str(p) for p in (folder/"tmp").rglob("controllers.yaml")]
        (folder/"capture.json").write_text(json.dumps(capture))
        (folder/"robot_description.urdf").write_text(description[-1] if description else "")
        (folder/"measurements.json").write_text(json.dumps(result, indent=2)+"\n")
        print(json.dumps(result, indent=2), flush=True)
    assert result["result"] == "PASS" and result["launch_exit"] == 0
    assert result["all_children_exited_cleanly"] and not result["surviving_child_pids"]
    assert not result["remaining_temp_worlds"] and not result["remaining_temp_controllers"]


if __name__ == "__main__":
    main()
