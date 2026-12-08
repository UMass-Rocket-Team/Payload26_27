"""Selective G4 test recorder and offline bag audit; never a runtime dependency."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import platform
import shutil
import subprocess
import time

ROVER = Path(__file__).resolve().parents[2]
TOPICS = {
    "/imu/data": "sensor_msgs/msg/Imu",
    "/lidar/points": "sensor_msgs/msg/PointCloud2",
    "/clock": "rosgraph_msgs/msg/Clock",
    "/tf_static": "tf2_msgs/msg/TFMessage",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/odom": "nav_msgs/msg/Odometry",
    "/localization/imu_odometry": "nav_msgs/msg/Odometry",
    "/aft_mapped_to_init": "nav_msgs/msg/Odometry",
    "/diff_drive_controller/odom": "nav_msgs/msg/Odometry",
    "/ground_truth/odom": "nav_msgs/msg/Odometry",
    "/rover/cmd_vel": "geometry_msgs/msg/TwistStamped",
    "/diff_drive_controller/cmd_vel": "geometry_msgs/msg/TwistStamped",
    "/robot_description": "std_msgs/msg/String",
}
INPUTS = ("/imu/data", "/lidar/points")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stamp(message):
    s = message.clock if hasattr(message, "clock") else message.header.stamp
    return s.sec*10**9+s.nanosec


def sensor_digest(message):
    """All sensor fields, excluding CDR padding (which is not measurement data)."""
    from rosidl_runtime_py.convert import message_to_ordereddict
    if hasattr(message, "data"):
        # Hash the original point bytes directly; avoid expanding them into JSON.
        fields = message_to_ordereddict(message.header)
        value = dict(header=fields, height=message.height, width=message.width,
                     fields=[message_to_ordereddict(f) for f in message.fields],
                     is_bigendian=message.is_bigendian, point_step=message.point_step,
                     row_step=message.row_step, is_dense=message.is_dense,
                     data_sha256=hashlib.sha256(bytes(message.data)).hexdigest())
    else:
        value = message_to_ordereddict(message)
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def qos_dict(q):
    return dict(history=q.history.name, depth=q.depth, reliability=q.reliability.name,
                durability=q.durability.name, deadline_ns=q.deadline.nanoseconds,
                lifespan_ns=q.lifespan.nanoseconds, liveliness=q.liveliness.name,
                liveliness_lease_duration_ns=q.liveliness_lease_duration.nanoseconds)


class SelectiveRecorder:
    def __init__(self, node, folder):
        import rosbag2_py
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        self.node, self.folder = node, Path(folder)
        self.counts, self.qos, self.graph = Counter(), {}, {}
        self.subscriptions = []
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(folder/"bag"), storage_id="sqlite3"),
                         rosbag2_py.ConverterOptions("cdr", "cdr"))
        for i, (topic, kind) in enumerate(TOPICS.items(), 1):
            # Actual source endpoint QoS is captured separately. Empty offered
            # QoS in bag metadata is intentional: use the saved replay profiles.
            self.writer.create_topic(rosbag2_py.TopicMetadata(i, topic, kind, "cdr"))
            profile = (QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                       if topic in ("/tf_static", "/robot_description") else qos_profile_sensor_data)
            self.qos[topic] = qos_dict(profile)
            self.subscriptions.append(node.create_subscription(
                get_message(kind), topic, lambda raw, topic=topic: self.receive(topic, raw),
                profile, raw=True))
        self.snapshot_sources()

    def receive(self, topic, raw):
        # Original serialized bytes; bag log time is SYSTEM receipt time, not
        # acquisition time. Replay indexes untouched sensor headers explicitly.
        self.writer.write(topic, raw, time.time_ns())
        self.counts[topic] += 1

    def snapshot_sources(self):
        root = ROVER.parent
        paths = subprocess.check_output(["git", "ls-files", "Rover/config", "Rover/launch",
                 "Rover/models", "Rover/urdf", "Rover/rover.repos", "Rover/scripts/localization",
                 "Rover/patches", "Rover/worlds", "Rover/src/rover_localization", "Rover/src/rover_control",
                 "Rover/tests/localization"], cwd=root, text=True).splitlines()
        paths += [str(p.relative_to(root)) for p in Path(__file__).parent.glob("*replay*.py")]
        paths += [str(Path(__file__).relative_to(root))]
        vendor = ROVER/"src/external/point_lio"
        paths += [str(p.relative_to(root)) for p in vendor.rglob("*")
                  if p.is_file() and p.suffix in (".cpp", ".h", ".hpp") and ".git" not in p.parts]
        hashes = {}
        for relative in sorted(set(paths)):
            path = root/relative
            if path.is_file():
                target = self.folder/"recorded-source"/relative
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(path, target)
                hashes[relative] = sha(path)
        versions = subprocess.check_output(["dpkg-query", "-W", "-f=${Package}\t${Version}\n",
                    "ros-jazzy-rclpy", "ros-jazzy-rosbag2*", "ros-jazzy-gz-sim-vendor",
                    "ros-jazzy-ros-gz-bridge"], text=True)
        self.metadata = dict(platform=platform.platform(), machine=platform.machine(),
            versions=versions, source_sha256=hashes,
            git_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
            dependency_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=vendor, text=True).strip(),
            binary_sha256={str(p.relative_to(ROVER)): sha(p) for p in (
                ROVER/"install/point_lio/lib/point_lio/pointlio_mapping",
                ROVER/"install/rover_localization/lib/rover_localization/body_odometry")},
            bag_timestamp="system receipt time (time.time_ns); original acquisition headers retained",
            recorded_bytes="original raw DDS CDR payloads; no sensor conversion/restamping",
            recorder_qos=self.qos)

    def snapshot_graph(self):
        self.graph = {topic: [dict(node=e.node_name, namespace=e.node_namespace,
                      gid=list(e.endpoint_gid), qos=qos_dict(e.qos_profile))
                     for e in self.node.get_publishers_info_by_topic(topic)] for topic in TOPICS}

    def close(self):
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)
        self.writer.close()
        self.metadata.update(counts=dict(self.counts), source_publishers=self.graph)
        self.metadata["bag_sha256"] = {p.name: sha(p) for p in (self.folder/"bag").iterdir() if p.is_file()}
        (self.folder/"bag-recording.json").write_text(json.dumps(self.metadata, indent=2)+"\n")
        return dict(path="bag", counts=dict(self.counts), metadata="bag-recording.json")


def read_bag(folder):
    """Yield bag order, topic, system receipt time, original bytes and message."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(Path(folder)/"bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    i = 0
    while reader.has_next():
        topic, raw, receipt = reader.read_next()
        i += 1
        yield i, topic, receipt, raw, deserialize_message(raw, types[topic])


def input_sequence(records):
    """Acquisition order, IMU before cloud on ties, stable original bag ID last."""
    records = list(records)
    previous = {}
    for row in records:
        if row[1] in INPUTS:
            t = stamp(row[4])
            assert t > 0 and t > previous.get(row[1], 0), "duplicate/regressing original sensor stream"
            previous[row[1]] = t
    rows = sorted((r for r in records if r[1] in INPUTS),
                  key=lambda r: (stamp(r[4]), INPUTS.index(r[1]), r[0]))
    last = {}
    for row in rows:
        t = stamp(row[4])
        assert t > 0 and t > last.get(row[1], 0), "duplicate/regressing input acquisition stamp"
        last[row[1]] = t
    assert all(any(r[1] == topic for r in rows) for topic in INPUTS), "missing sensor stream"
    return rows
