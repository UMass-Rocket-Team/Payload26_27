"""Compare native clouds with two independent ROS subscriber processes.

Run inside the sourced devcontainer while the LiDAR-enabled simulator is running:
  python3 Rover/scripts/checks/check_lidar_equivalence.py /tmp/lidar-equivalence
Uses the caller's ROS_DOMAIN_ID and GZ_PARTITION. Publishes nothing.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def record(message, native=False):
    stamp = message.header.stamp
    frame = message.header.frame_id if not native else next(
        (entry.value[0] for entry in message.header.data
         if entry.key == "frame_id" and entry.value), "")
    fields = message.field if native else message.fields
    # Gazebo starts its datatype enum at zero; ROS reserves zero. Compare names.
    def datatype(field):
        if native:
            return field.DESCRIPTOR.fields_by_name["datatype"].enum_type.values_by_number[field.datatype].name
        from sensor_msgs.msg import PointField
        return next(name for name in ("INT8", "UINT8", "INT16", "UINT16", "INT32", "UINT32", "FLOAT32", "FLOAT64")
                    if getattr(PointField, name) == field.datatype)
    return {
        "stamp": stamp.sec * 1_000_000_000 + (stamp.nsec if native else stamp.nanosec),
        "frame": frame,
        "fields": [[f.name, f.offset, datatype(f), f.count] for f in fields],
        **{key: getattr(message, key) for key in
           ("width", "height", "point_step", "row_step", "is_dense", "is_bigendian")},
        "bytes": len(message.data),
        "sha256": hashlib.sha256(bytes(message.data)).hexdigest(),
    }


def observe(args):
    samples = []
    native = args.worker == "native"
    if native:
        from gz.transport13 import Node
        from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
        node = Node()
        if not node.subscribe(PointCloudPacked, "/lidar/scan/points",
                              lambda m: samples.append(record(m, True))):
            raise RuntimeError("Native subscription failed")
    else:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        rclpy.init()
        node = rclpy.create_node(f"lidar_equivalence_{args.worker}")
        subscription = node.create_subscription(
            PointCloud2, "/lidar/points", lambda m: samples.append(record(m)),
            qos_profile_sensor_data)
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            if native:
                time.sleep(0.05)
            else:
                rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if native:
            node.unsubscribe("/lidar/scan/points")
        else:
            node.destroy_node()
            rclpy.shutdown()
        args.output.write_text(json.dumps({"pid": os.getpid(), "samples": samples}, indent=2))


def compare(output):
    captures = [json.loads((output / f"{name}.json").read_text())
                for name in ("native", "ros1", "ros2")]
    streams = [{s["stamp"]: s for s in c["samples"]} for c in captures]
    if any(not stream for stream in streams):
        raise AssertionError("Missing clouds; check discovery, domain, partition, and launch")
    start = max(min(s) for s in streams)
    end = min(max(s) for s in streams)
    window = [{stamp: sample for stamp, sample in stream.items() if start <= stamp <= end}
              for stream in streams]
    common = set.intersection(*(set(s) for s in window))
    mismatches = [stamp for stamp in sorted(common)
                  if not window[0][stamp] == window[1][stamp] == window[2][stamp]]
    missing = [len(set(window[0]) - set(s)) for s in window[1:]]
    extra = [len(set(s) - set(window[0])) for s in window[1:]]
    result = {
        "pids": [c["pid"] for c in captures],
        "total_clouds": [len(c["samples"]) for c in captures],
        "common_window_clouds": [len(s) for s in window],
        "matched_clouds": len(common) - len(mismatches),
        "mismatched_stamps": mismatches,
        "ros_missing_native_stamps": missing,
        "ros_extra_stamps": extra,
        "simulation_seconds": (end - start) / 1e9,
        "example": streams[0][min(streams[0])],
    }
    result["passed"] = (len(common) >= 100 and end - start >= 10_000_000_000
                        and len(set(result["pids"])) == 3
                        and all(s["frame"] == "lidar_link" for w in window for s in w.values())
                        and not mismatches and not any(missing + extra))
    (output / "summary.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--worker", choices=("native", "ros1", "ros2"))
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    if args.worker:
        observe(args)
        return 0
    args.output.mkdir(parents=True, exist_ok=True)
    processes = []
    try:
        for name in ("native", "ros1", "ros2"):
            processes.append(subprocess.Popen([
                sys.executable, str(Path(__file__).resolve()), str(args.output / f"{name}.json"),
                "--seconds", str(args.seconds), "--worker", name]))
        for process in processes:
            if process.wait(timeout=args.seconds + 30) != 0:
                raise RuntimeError("Observer failed")
    finally:
        for process in processes:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
    return compare(args.output)


if __name__ == "__main__":
    sys.exit(main())
