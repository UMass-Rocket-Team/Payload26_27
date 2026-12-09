#!/usr/bin/env python3
"""G4: fresh current estimator, selective rosbag inputs, no Gazebo/live drivers.

Acquisition-paced playback is deliberately slower than real time. GDB reads
existing callback counters once at drain; it never changes estimator state.
This proves aggregate callback receipt, not individual filter integration or
live throughput. Recorded outputs/truth/dynamic TF are read offline only.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from localization_bag import INPUTS, TOPICS, input_sequence, read_bag, sensor_digest, sha, stamp, qos_dict
from verify_localization_truth import clean_poses, compare, interpolate, pose_row, ROVER


def sensor_mount_edges(description):
    """All fixed edges on the authoritative base-to-sensor chains."""
    robot = ET.fromstring(description)
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    edges = {}
    for sensor in ("imu_link", "lidar_link"):
        child, visited = sensor, set()
        while child != "base_link":
            joint = joints.get(child)
            assert joint is not None and joint.get("type") == "fixed" and child not in visited, "nonfixed/missing/cyclic sensor chain"
            visited.add(child)
            parent = joint.find("parent").get("link")
            origin = joint.find("origin")
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            edges[(parent, child)] = (xyz, Rotation.from_euler("xyz", rpy))
            child = parent
    return edges


def summarize_comparison(replay, live, truth, gap=20e6):
    replay, rmeta = clean_poses(replay)
    live, lmeta = clean_poses(live)
    truth, tmeta = clean_poses(truth)
    candidates = replay[:, 0]
    supported = (interpolate(live, candidates, gap)[0] & interpolate(truth, candidates, gap)[0])
    assert supported.any(), "no shared supported replay/live/truth time"
    start = candidates[supported][0]
    # One SE(3) start alignment, never a best-fit trajectory registration.
    return dict(replay=rmeta, live=lmeta, truth=tmeta,
                common_alignment_stamp_ns=int(start),
                replay_vs_live=compare(replay, live, start, gap),
                replay_vs_truth=compare(replay, truth, start, gap),
                live_vs_truth=compare(live, truth, start, gap))


def verify_native_receipts(log_text, expected, final_stamps_s):
    rows = re.findall(r"G4_COUNTERS (\d+) (\d+) ([\d.]+) ([\d.]+)", log_text)
    assert len(rows) == 1, "native callback counters unavailable/ambiguous"
    clouds, imus, cloud_last, imu_last = rows[0]
    counts = {INPUTS[0]: int(imus), INPUTS[1]: int(clouds)}
    final = {INPUTS[0]: float(imu_last), INPUTS[1]: float(cloud_last)}
    assert counts == dict(expected), "incomplete estimator callback delivery"
    assert not re.search(r"loop back|dropping scan|loopback", log_text, re.I), "rejected input"
    assert all(abs(final[t]-final_stamps_s[t]) < 2e-9 for t in INPUTS), "last callback stamp mismatch"
    return counts, final


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--speed", type=float, default=.25)
    parser.add_argument("--timeout", type=float, default=240)
    parser.add_argument("--characterize-overload", action="store_true",
                        help="G5 only: allow accelerated input; characterize callback loss/output staleness instead of asserting completeness")
    args = parser.parse_args()
    assert 0 <= args.domain <= 232 and math.isfinite(args.speed)
    assert (1 < args.speed <= 10) if args.characterize_overload else (0 < args.speed <= .5)
    assert math.isfinite(args.timeout) and args.timeout > 0
    folder, recording = args.output.resolve(), args.recording.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    for path in (Path(__file__), Path(__file__).with_name("localization_bag.py"),
                 Path(__file__).with_name("verify_localization_truth.py")):
        shutil.copyfile(path, folder/path.name)
    metadata = json.loads((recording/"bag-recording.json").read_text())
    vendor = ROVER/"src/external/point_lio"
    assert subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=vendor, text=True).strip() == metadata["dependency_head"]
    for relative, expected_hash in metadata["source_sha256"].items():
        if relative.startswith("Rover/src/external/point_lio/"):
            assert sha(ROVER.parent/relative) == expected_hash, "dependency source changed: "+relative
    for name, expected in metadata["bag_sha256"].items():
        assert sha(recording/"bag"/name) == expected, "bag changed: "+name
    records = list(read_bag(recording))
    assert dict(Counter(r[1] for r in records)) == metadata["counts"], "bag/recorder count mismatch"
    sequence = input_sequence(records)
    # Every original sensor message, including the final IMUs, is replayed once.
    # No synthetic cloud/IMU is added to force an output at the tail.
    expected = Counter(r[1] for r in sequence)
    semantic = [(r[1], stamp(r[4]), sensor_digest(r[4])) for r in sequence]
    raw_digest = hashlib.sha256()
    for row in sequence:
        raw_digest.update(row[1].encode()+b"\0"+len(row[3]).to_bytes(8, "little")+row[3])
    audit = dict(counts=dict(Counter(r[1] for r in records)),
                 raw_sensor_sequence_sha256=raw_digest.hexdigest(), sensors={})
    for topic in INPUTS:
        times = np.array([stamp(r[4]) for r in sequence if r[1] == topic], dtype=np.int64)
        audit["sensors"][topic] = dict(count=len(times), first_ns=int(times[0]), last_ns=int(times[-1]),
            max_acquisition_gap_s=float(np.diff(times).max()/1e9),
            frames=sorted({r[4].header.frame_id for r in sequence if r[1] == topic}))
    (folder/"bag-audit.json").write_text(json.dumps(audit, indent=2)+"\n")
    digest = hashlib.sha256(json.dumps(semantic, separators=(",", ":")).encode()).hexdigest()
    (folder/"input-sequence.json").write_text(json.dumps(semantic)+"\n")

    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.parameter import parameter_value_to_python
    from rosidl_runtime_py.convert import message_to_ordereddict as as_dict
    from rosidl_runtime_py.utilities import get_message
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    from nav_msgs.msg import Odometry
    import yaml
    assert not any(os.environ.get(k) for k in ("LD_PRELOAD", "LD_AUDIT"))
    assert "f-package/ws" not in os.environ.get("AMENT_PREFIX_PATH", "")
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               ROS_LOG_DIR=str(folder/"ros-logs"), DEBUGINFOD_URLS="")
    os.environ.update({k: env[k] for k in ("ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE")})
    rclpy.init()
    node = rclpy.create_node("g4_replay_observer")
    publishers = {topic: node.create_publisher(get_message(TOPICS[topic]), topic, qos_profile_sensor_data)
                  for topic in INPUTS}
    clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
    static = node.create_publisher(TFMessage, "/tf_static",
                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    received = {topic: [] for topic in INPUTS}
    canonical, native, body_tf = [], [], []
    latest_published_clock, canonical_receipts = [0], []
    for topic in INPUTS:
        node.create_subscription(get_message(TOPICS[topic]), topic,
             lambda m, topic=topic: received[topic].append((stamp(m), sensor_digest(m))), qos_profile_sensor_data)
    def canonical_received(message):
        canonical.append(as_dict(message))
        canonical_receipts.append([stamp(message), time.monotonic(), latest_published_clock[0]])
    node.create_subscription(Odometry, "/odom", canonical_received, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/localization/imu_odometry",
                             lambda m: native.append(as_dict(m)), qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf", lambda m: body_tf.extend(as_dict(t) for t in m.transforms),
                             qos_profile_sensor_data)
    # Keep the exact original fixed sensor transforms; the fresh body converter
    # owns odom->camera_init. Recorded dynamic/body/world transforms stay offline.
    transforms = {}
    required_edges = sensor_mount_edges((recording/"robot_description.urdf").read_text())
    for row in records:
        if row[1] == "/tf_static":
            for t in row[4].transforms:
                if (t.header.frame_id, t.child_frame_id) in required_edges:
                    key = (t.header.frame_id, t.child_frame_id)
                    if key in transforms:
                        assert as_dict(transforms[key]) == as_dict(t), "changing static mount"
                    transforms[key] = t
    assert transforms.keys() == required_edges.keys(), "missing sensor mount edge"
    for edge, t in transforms.items():
        xyz, rotation = required_edges[edge]
        p, q = t.transform.translation, t.transform.rotation
        assert np.allclose([p.x, p.y, p.z], xyz, atol=1e-12, rtol=0)
        assert (rotation.inv()*Rotation.from_quat([q.x, q.y, q.z, q.w])).magnitude() < 1e-12
    fixed = TFMessage(transforms=list(transforms.values()))
    static.publish(fixed)
    parameters = metadata["effective_parameters"]
    binary = ROVER/"install/point_lio/lib/point_lio/pointlio_mapping"
    converter = ROVER/"install/rover_localization/lib/rover_localization/body_odometry"
    for path in (binary, converter):
        assert path.is_file()
        relative = str(path.relative_to(ROVER))
        if "binary_sha256" in metadata:
            assert sha(path) == metadata["binary_sha256"][relative], "recorded executable changed"
    commands = []
    for name, path in (("rover_point_lio", binary), ("rover_body_odometry", converter)):
        values = parameters["/"+name]
        assert values["use_sim_time"] is True
        params = folder/(name+".yaml")
        params.write_text(yaml.safe_dump({"/**": {"ros__parameters": values}}))
        cmd = [str(path), "--ros-args", "--params-file", str(params), "-r", "__node:="+name]
        if name == "rover_point_lio":
            cmd += ["-r", "/tf:=/localization/native_tf"]
            # Counts increment at callback entry, before timestamp rejection.
            # Final stamps and absence of logged rejection are checked too.
            # With debug
            # cloud publishing disabled, neither publish function decrements
            # publish_count. No source patches, breakpoints or state writes.
            assert not values["publish.scan_publish_en"] and not values["publish.scan_bodyframe_pub_en"]
            cmd = ["gdb", "-q", "-batch", "-ex", "set debuginfod enabled off",
                   "-ex", "set pagination off", "-ex", "handle SIGINT stop print nopass",
                   "-ex", "run", "-ex",
                   'printf "G4_COUNTERS %d %d %.9f %.9f\\n", (int)scan_count, (int)publish_count, (double)last_timestamp_lidar, (double)last_timestamp_imu',
                   "-ex", "handle SIGINT nostop noprint pass", "-ex", "signal SIGINT", "--args", *cmd]
        commands.append(cmd)
    result = dict(result="INCOMPLETE", recording=str(recording), domain=args.domain, speed=args.speed,
                  characterize_overload=args.characterize_overload,
                  commands=commands, input_counts=dict(expected), input_sequence_sha256=digest,
                  ordering="original acquisition stamps; IMU first on ties; stable bag order last",
                  clock="one generated /clock, original sensor acquisition values, held after final input",
                  recorded_clock_count=metadata["counts"]["/clock"],
                  published_topics=[*INPUTS, "/clock", "/tf_static"],
                  static_edges=[list(k) for k in transforms],
                  publisher_qos={t: qos_dict(qos_profile_sensor_data) for t in (*INPUTS, "/clock")},
                  binary_sha256={str(p.relative_to(ROVER)): sha(p) for p in (binary, converter)},
                  resend_count=0, restamp_count=0)
    processes, logs, inferior = [], [], None
    deadline = time.monotonic()+args.timeout
    def pump(seconds=0):
        end = time.monotonic()+seconds
        while True:
            assert time.monotonic() < deadline, "whole-run monotonic deadline"
            assert all(p.poll() is None for p in processes), "replay child exited; see logs"
            rclpy.spin_once(node, timeout_sec=.001)
            if time.monotonic() >= end:
                return
    try:
        for name, cmd in zip(("estimator", "converter"), commands):
            log = (folder/(name+".log")).open("w")
            logs.append(log)
            processes.append(subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        while not all(pub.get_subscription_count() == 2 for pub in publishers.values()):
            pump(.01)
        # Discovery plus read-back proves exact parameter equivalence, including
        # model-derived transforms and original noise/filter/map settings.
        for name, expected_params in parameters.items():
            client = AsyncParameterClient(node, name)
            while not client.services_are_ready():
                pump(.01)
            names = list(expected_params)
            future = client.get_parameters(names)
            while not future.done():
                pump(.01)
            actual = dict(zip(names, [parameter_value_to_python(v) for v in future.result().values]))
            assert actual == expected_params, "effective parameters changed: "+name
        children = Path(f"/proc/{processes[0].pid}/task/{processes[0].pid}/children").read_text().split()
        assert len(children) == 1, "expected single GDB inferior"
        inferior = int(children[0])
        result["inferior_pid"] = inferior
        for topic in (*INPUTS, "/clock"):
            endpoints = node.get_publishers_info_by_topic(topic)
            assert len(endpoints) == 1 and endpoints[0].node_name == node.get_name(), "competing replay source"
        previous_stamp, previous_send = stamp(sequence[0][4]), time.monotonic()
        from localization_resources import read_process
        cpu_before = read_process(inferior)
        started = time.monotonic()
        for i, row in enumerate(sequence):
            now = stamp(row[4])
            target = previous_send+(now-previous_stamp)/1e9/args.speed
            while time.monotonic() < target:
                pump(min(.01, target-time.monotonic()))
            c = Clock()
            c.clock.sec, c.clock.nanosec = divmod(now, 10**9)
            latest_published_clock[0] = now
            clock.publish(c)
            # Give the independently delivered clock time to reach converters.
            pump(0 if args.characterize_overload else .003)
            publishers[row[1]].publish(row[4])
            previous_stamp, previous_send = now, time.monotonic()
            if i % 500 == 0:
                print(f"replay {i}/{len(sequence)} inputs", flush=True)
        result["playback_wall_s"] = time.monotonic()-started
        result["input_acquisition_span_s"] = (stamp(sequence[-1][4])-stamp(sequence[0][4]))/1e9
        result["achieved_playback_sim_per_wall"] = result["input_acquisition_span_s"]/result["playback_wall_s"]
        pump(2)
        cpu_after = read_process(inferior)
        result["estimator_cpu_one_core_percent_including_drain"] = 100*(cpu_after["cpu_seconds"]-cpu_before["cpu_seconds"])/(time.monotonic()-started)
        result["estimator_rss_mib_after_drain"] = cpu_after["rss_bytes"]/2**20
        result["observer_sensor_delivery"] = {}
        for topic in INPUTS:
            wanted = [(stamp(r[4]), sensor_digest(r[4])) for r in sequence if r[1] == topic]
            if not args.characterize_overload:
                assert received[topic] == wanted, "observer payload/order/count mismatch: "+topic
            wanted_set = set(wanted)
            assert all(m in wanted_set for m in received[topic]), "observer measurement changed"
            assert all(a[0] < b[0] for a, b in zip(received[topic], received[topic][1:])), "observer input regressed/duplicated"
            result["observer_sensor_delivery"][topic] = dict(expected=len(wanted), received=len(received[topic]),
                missing=len(wanted_set-set(received[topic])), exact_sequence_match=received[topic] == wanted)
        result["observer_exact_sensor_field_matches"] = {t: len(v) for t, v in received.items()}
        result["output_publishers"] = {t: [e.node_name for e in node.get_publishers_info_by_topic(t)]
                                        for t in ("/odom", "/tf", "/localization/imu_odometry")}
        assert result["output_publishers"]["/odom"] == ["rover_body_odometry"]
        assert result["output_publishers"]["/tf"] == ["rover_body_odometry"]
        assert result["output_publishers"]["/localization/imu_odometry"] == ["rover_point_lio"]
        # Stop only after draining; GDB then reads native callback counters.
        os.kill(inferior, signal.SIGINT)
        processes[0].wait(timeout=20)
        result["estimator_debugger_exit"] = processes[0].returncode
        log_text = (folder/"estimator.log").read_text()
        final_stamps = {t: max(stamp(r[4]) for r in sequence if r[1] == t)/1e9 for t in INPUTS}
        if args.characterize_overload:
            rows = re.findall(r"G4_COUNTERS (\d+) (\d+) ([\d.]+) ([\d.]+)", log_text)
            assert len(rows) == 1, "native counters unavailable"
            cloud_count, imu_count, cloud_final, imu_final = rows[0]
            counts = {INPUTS[0]: int(imu_count), INPUTS[1]: int(cloud_count)}
            final = {INPUTS[0]: float(imu_final), INPUTS[1]: float(cloud_final)}
            assert all(0 < counts[t] <= expected[t] for t in INPUTS)
            result["native_callback_shortfall"] = {t: expected[t]-counts[t] for t in INPUTS}
            result["logged_timestamp_rejection"] = bool(re.search(r"loop back|dropping scan|loopback", log_text, re.I))
        else:
            counts, final = verify_native_receipts(log_text, expected, final_stamps)
        result["native_callback_counts"], result["native_last_acquisition_s"] = counts, final
        assert processes[0].returncode == 0 and "exited normally" in log_text, "estimator did not exit normally"
        result["delivery_verdict"] = ("CHARACTERIZED overload; callback shortfalls are measured, not a completeness pass"
            if args.characterize_overload else "PASS aggregate native callback counts, final stamps, no rejection; exact observer sensor fields")
        result["result"] = ("OVERLOAD_DELIVERY_CHARACTERIZED; offline output audit pending" if args.characterize_overload
                            else "CALLBACK_DELIVERY_VERIFIED; offline comparison pending")
    except BaseException as error:
        result["result"] = f"FAIL: {type(error).__name__}: {error}"
        raise
    finally:
        for process in processes:
            stop(process)
        for log in logs:
            log.close()
        for _ in range(100):
            rclpy.spin_once(node, timeout_sec=.001)
        node.destroy_node()
        rclpy.try_shutdown()
        result["process_exits"] = [p.returncode for p in processes]
        result["surviving_pids"] = [p for p in [*(p.pid for p in processes), inferior] if p and Path(f"/proc/{p}").exists()]
        (folder/"capture.json").write_text(json.dumps(dict(canonical=canonical, native=native, tf=body_tf,
            canonical_receipts=canonical_receipts, receipt_clock_reference="latest published replay clock; not receiver-internal latency")))
        (folder/"measurements.json").write_text(json.dumps(result, indent=2)+"\n")
    assert not result["surviving_pids"] and result["process_exits"] == [0, 0]
    live = [pose_row(as_dict(r[4])) for r in records if r[1] == "/odom"]
    truth = json.loads((recording/"capture.json").read_text())["native_truth"]
    if not args.characterize_overload:
        result["comparison"] = summarize_comparison([pose_row(m) for m in canonical], live, truth)
    result["cloud_output_coverage"] = {}
    clouds = np.array([stamp(r[4]) for r in sequence if r[1] == INPUTS[1]], dtype=np.int64)
    for key, messages, frames in (("canonical", canonical, ("odom", "base_link")),
                                  ("native", native, ("camera_init", "aft_mapped"))):
        if args.characterize_overload and len(messages) < 2:
            result["cloud_output_coverage"][key] = dict(output_count=len(messages), insufficient_output=True)
            continue
        assert messages and {(m["header"]["frame_id"], m["child_frame_id"]) for m in messages} == {frames}
        for m in messages:
            numbers = [*m["pose"]["covariance"], *m["twist"]["covariance"],
                       *[m["twist"]["twist"][v][k] for v in ("linear", "angular") for k in ("x", "y", "z")]]
            assert np.isfinite(numbers).all(), "nonfinite output twist/covariance"
        times, _ = clean_poses([pose_row(m) for m in messages])
        ts = times[:, 0]
        missing = [int(t) for t in clouds if ts[0]-1 <= t <= ts[-1]+1 and np.min(np.abs(ts-t)) > 1]
        result["cloud_output_coverage"][key] = dict(
            input_cloud_count=len(clouds), output_count=len(ts),
            before_first_output_count=int((clouds < ts[0]-1).sum()),
            missing_cloud_stamps_within_output_ns=missing,
            after_last_output_count=int((clouds > ts[-1]+1).sum()),
            final_cloud_has_output=bool(abs(ts[-1]-clouds[-1]) <= 1))
        if not args.characterize_overload:
            assert abs(ts[-1]-clouds[-1]) <= 1, "final recorded cloud not drained"
    estimates = {m["header"]["stamp"]["sec"]*10**9+m["header"]["stamp"]["nanosec"]: m for m in canonical}
    stamps = set()
    for t in body_tf:
        assert (t["header"]["frame_id"], t["child_frame_id"]) == ("odom", "base_link")
        s = t["header"]["stamp"]["sec"]*10**9+t["header"]["stamp"]["nanosec"]
        assert s not in stamps and s in estimates, "ambiguous/missing canonical TF stamp"
        stamps.add(s)
        assert t["transform"]["translation"] == estimates[s]["pose"]["pose"]["position"]
        assert t["transform"]["rotation"] == estimates[s]["pose"]["pose"]["orientation"]
    assert stamps or args.characterize_overload
    result["tf_exact_body_matches"] = len(stamps)
    result["tf_unobserved_canonical_stamps"] = len(set(estimates)-stamps)
    result["output_counts"] = dict(canonical=len(canonical), native=len(native))
    if canonical_receipts:
        ages = [(row[2]-row[0])/1e9 for row in canonical_receipts]
        result["canonical_age_at_observer_receipt_s"] = dict(min=min(ages), max=max(ages),
            outside_existing_half_second_health_bound=sum(abs(a) > .5 for a in ages),
            meaning="latest published replay clock minus estimate stamp; not isolated processing latency")
    result["scope"] = "bounded accelerated-input overload characterization" if args.characterize_overload else "slower-than-real-time aggregate callback delivery; no per-sample integration/live throughput/mission accuracy claim"
    result["result"] = "CHARACTERIZED_OVERLOAD" if args.characterize_overload else "PASS_RECORD_REPLAY_FUNCTIONAL; accuracy comparison characterized separately"
    (folder/"measurements.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2), flush=True)


if __name__ == "__main__":
    main()
