"""Print decoded XYZ hits from one cloud. Reads only; never republishes data."""
import argparse
import math

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_list


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limit", type=int, default=10, help="Number of finite hits to print; 0 prints all")
    args = parser.parse_args()
    if args.limit < 0:
        parser.error("--limit must be nonnegative")
    rclpy.init()
    node = rclpy.create_node("inspect_lidar_points")
    try:
        received, cloud = wait_for_message(
            PointCloud2, node, "/lidar/points",
            qos_profile=qos_profile_sensor_data, time_to_wait=15)
        if not received:
            raise SystemExit("No cloud received within 15 seconds. Is LiDAR enabled?")
        points = read_points_list(cloud, field_names=["x", "y", "z"])
        # Skip invalid entries only in this terminal display. The topic is untouched.
        hits = [point for point in points if all(math.isfinite(v) for v in point)]
        shown = hits if args.limit == 0 else hits[:args.limit]
        print(f"Frame: {cloud.header.frame_id}")
        print(f"Acquisition time: {cloud.header.stamp.sec}.{cloud.header.stamp.nanosec:09d} (simulation seconds)")
        print(f"{len(points)} entries; {len(hits)} finite hits; {len(points) - len(hits)} invalid entries")
        print(f"Showing {len(shown)} hits. Coordinates are metres relative to {cloud.header.frame_id}.")
        print("       x         y         z")
        for point in shown:
            print(f"{point.x:9.4f} {point.y:9.4f} {point.z:9.4f}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
