"""Measure a running rover launch; publishes nothing and starts/stops no simulator.

Use in the sourced Linux devcontainer. Keep RViz closed and use the same Gazebo
camera and stationary view-only launch for both enabled/disabled measurements.
CPU is summed process CPU: 100 percent means one fully used logical CPU.
RSS sums resident process memory, so shared pages can be counted more than once.
"""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time


def processes():
    result = {}
    for directory in Path("/proc").iterdir():
        if not directory.name.isdecimal():
            continue
        try:
            # comm is parenthesized and may contain spaces or closing parentheses.
            stat = (directory / "stat").read_text().rsplit(")", 1)[1].split()
            result[int(directory.name)] = {
                "parent": int(stat[1]), "start": int(stat[19]),
                "cpu": (int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK"),
                "rss_mib": int(stat[21]) * os.sysconf("SC_PAGE_SIZE") / 1024**2,
                "command": (directory / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip(),
            }
        except (OSError, ValueError, IndexError):
            continue  # A process may exit while /proc is being read.
    return result


def family(table, root):
    selected = {root}
    while True:
        children = {pid for pid, p in table.items() if p["parent"] in selected}
        if children <= selected:
            return {pid: table[pid] for pid in selected}
        selected |= children


def role(command):
    if "rover_lidar_bridge" in command:
        return "lidar_bridge"
    if "rover_clock_bridge" in command:
        return "clock_bridge"
    if "gz sim -s" in command:
        return "gazebo_server"
    if "gz sim -g" in command:
        return "gazebo_gui"
    if "robot_state_publisher" in command:
        return "state_publisher"
    return "launch_and_other_children"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("enabled", "disabled"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--warmup", type=float, default=5)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not math.isfinite(args.warmup) or args.warmup < 0:
        parser.error("seconds must be positive and warmup nonnegative, both finite")
    table = processes()
    candidates = [pid for pid, p in table.items()
                  if "ros2 launch" in p["command"] and "view_rover_launch.py" in p["command"]]
    if len(candidates) != 1:
        parser.error("Expected exactly one running view_rover_launch.py; stop other launches first")
    root = candidates[0]

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import PointCloud2
    rclpy.init()
    node = rclpy.create_node("lidar_performance_check")
    clock = []
    clouds = []
    measuring = False

    def on_clock(message):
        if measuring:
            clock.append((time.monotonic(), message.clock.sec + message.clock.nanosec / 1e9))

    def on_cloud(message):
        if measuring:
            clouds.append((time.monotonic(), message.header.stamp.sec + message.header.stamp.nanosec / 1e9,
                           message.width * message.height, message.header.frame_id))

    subscriptions = [node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data),
                     node.create_subscription(PointCloud2, "/lidar/points", on_cloud, qos_profile_sensor_data)]
    resources = []
    try:
        print(f"Warming up {args.warmup:g}s; measuring {args.mode} for {args.seconds:g}s...", flush=True)
        deadline = time.monotonic() + args.warmup
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        previous = family(processes(), root)
        commands = {pid: p["command"] for pid, p in previous.items()}
        roles = {role(command) for command in commands.values()}
        if not {"gazebo_server", "gazebo_gui", "clock_bridge", "state_publisher"} <= roles:
            raise RuntimeError("Expected simulator processes are missing; wait for startup to finish")
        if ("lidar_bridge" in roles) != (args.mode == "enabled"):
            raise RuntimeError("Requested measurement mode does not match the running launch")
        began = last = time.monotonic()
        measuring = True
        while time.monotonic() - began < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last < 1 and now - began < args.seconds:
                continue
            current = family(processes(), root)
            if {pid: p["start"] for pid, p in current.items()} != {pid: p["start"] for pid, p in previous.items()}:
                raise RuntimeError("Simulator process tree changed during measurement; repeat after stable startup")
            groups = {}
            for pid, p in current.items():
                values = groups.setdefault(role(p["command"]), {"cpu_percent": 0.0, "rss_mib": 0.0})
                values["cpu_percent"] += 100 * (p["cpu"] - previous[pid]["cpu"]) / (now - last)
                values["rss_mib"] += p["rss_mib"]
            resources.append({"wall_seconds": now - began, "interval_seconds": now - last, "groups": groups})
            previous, last = current, now
        measuring = False
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if len(clock) < 2 or clock[-1][1] <= clock[0][1]:
        raise RuntimeError("No advancing /clock received; check that physics is running")
    if args.mode == "enabled" and (len(clouds) < 2 or clouds[-1][1] <= clouds[0][1]):
        raise RuntimeError("Missing or nonadvancing LiDAR clouds")
    if args.mode == "disabled" and clouds:
        raise RuntimeError("Received LiDAR clouds in disabled mode; check for another publisher")
    duration = sum(s["interval_seconds"] for s in resources)
    groups = {}
    for name in resources[0]["groups"]:
        rows = [s["groups"][name] for s in resources]
        groups[name] = {
            "cpu_percent_mean": sum(r["cpu_percent"] * s["interval_seconds"] for r, s in zip(rows, resources)) / duration,
            "cpu_percent_peak_interval": max(r["cpu_percent"] for r in rows),
            "rss_mib_mean": statistics.mean(r["rss_mib"] for r in rows),
            "rss_mib_peak": max(r["rss_mib"] for r in rows),
        }
    summary = {
        "mode": args.mode, "measurement_wall_seconds": duration,
        "real_time_factor": (clock[-1][1] - clock[0][1]) / (clock[-1][0] - clock[0][0]),
        "process_groups": groups,
        "total_cpu_percent_mean": sum(g["cpu_percent_mean"] for g in groups.values()),
        "total_rss_mib_mean": sum(g["rss_mib_mean"] for g in groups.values()),
        "cloud_count": len(clouds),
        "cloud_hz_wall": (len(clouds) - 1) / (clouds[-1][0] - clouds[0][0]) if clouds else None,
        "cloud_hz_sim": (len(clouds) - 1) / (clouds[-1][1] - clouds[0][1]) if clouds else None,
        "points_per_cloud": sorted({c[2] for c in clouds}),
        "frames": sorted({c[3] for c in clouds}),
        "max_cloud_gap_sim_seconds": max((b[1] - a[1] for a, b in zip(clouds, clouds[1:])), default=None),
        "notes": "CPU 100%=one logical CPU; summed RSS can double-count shared pages. Observer and RViz excluded from process totals. No performance pass/fail threshold.",
    }
    summary["points_per_wall_second"] = summary["cloud_hz_wall"] * statistics.mean(c[2] for c in clouds) if clouds else None
    summary["points_per_sim_second"] = summary["cloud_hz_sim"] * statistics.mean(c[2] for c in clouds) if clouds else None
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"summary": summary, "processes": commands, "resource_samples": resources,
                                       "clock_samples": clock, "cloud_samples": clouds}, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
