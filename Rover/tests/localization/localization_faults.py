"""G5 opt-in input faults in the existing test observer, never rover runtime."""
from collections import Counter, deque
import copy
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

FAULTS = ("drop_imu", "delay_lidar", "bad_imu_frame", "bad_lidar_frame")
INPUT_TOPICS = {"imu": "/g5/imu", "lidar": "/g5/lidar"}


class FaultProbe:
    """Forward raw sensors into private estimator inputs; retain independent raw.

    Exactly one three-wall-second fault starts one second after normal startup.
    Delayed clouds keep their acquisition stamps and order. End-of-window flush
    is an intentional backlog release, recorded separately from normal flow.
    """
    def __init__(self, node, folder, latest_clock, fault):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, PointCloud2
        from nav_msgs.msg import Odometry
        self.node, self.folder, self.clock, self.fault = node, Path(folder), latest_clock, fault
        check_path = Path(__file__).resolve().parents[2]/"scripts/checks/check_localization.py"
        spec = importlib.util.spec_from_file_location("g5_existing_health", check_path)
        self.check = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.check)
        self.streams = {key: self.check.Stream() for key in
                        ("raw_imu", "raw_lidar", "input_imu", "input_lidar", "native", "canonical", "wheel")}
        self.counts, self.invalid = Counter(), Counter()
        self.queue = deque()
        self.start_wall = self.end_wall = None
        self.phase, self.next_sample = "startup", 0
        self.pids, self.health_process, self.health_log = {}, None, None
        self.closed = False
        self.samples, self.messages, self.actions = [], [], []
        self.publishers = {}
        self.journal = (self.folder/"fault-receipts.jsonl").open("w")
        for key, kind in (("imu", Imu), ("lidar", PointCloud2)):
            self.publishers[key] = node.create_publisher(kind, INPUT_TOPICS[key], qos_profile_sensor_data)
            node.create_subscription(kind, "/imu/data" if key == "imu" else "/lidar/points",
                                     lambda m, key=key: self.raw(key, m), qos_profile_sensor_data)
            node.create_subscription(kind, INPUT_TOPICS[key],
                                     lambda m, key=key: self.receive("input_"+key, m), qos_profile_sensor_data)
        for key, topic in (("native", "/localization/imu_odometry"), ("canonical", "/odom"),
                           ("wheel", "/diff_drive_controller/odom")):
            node.create_subscription(Odometry, topic, lambda m, key=key: self.receive(key, m), qos_profile_sensor_data)

    def receive(self, key, message):
        if self.closed:
            return
        wall = time.monotonic()
        stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
        if key.endswith("imu"):
            error = self.check.imu_error(message)
        elif key.endswith("lidar"):
            error = self.check.cloud_error(message)
        elif key in ("native", "canonical"):
            error = self.check.pose_error(message, key == "canonical")
        else:
            # Wheel pose/frame checks are already in the owning truth probe;
            # this stream observes freshness only, not calibrated covariance.
            error = None
        self.streams[key].receive(stamp, error, wall)
        self.counts[key] += 1
        self.invalid[key] += bool(error)
        row = dict(stream=key, stamp_ns=stamp, wall=wall, clock_ns=self.clock[0], phase=self.phase, error=error)
        self.messages.append(row)
        self.journal.write(json.dumps(row)+"\n")

    def raw(self, key, message):
        if self.closed:
            return
        self.receive("raw_"+key, message)
        if self.phase == "fault" and self.fault == "drop_imu" and key == "imu":
            self.actions.append(dict(action="drop", stream=key, stamp_ns=self.stamp(message)))
            return
        if self.phase == "fault" and self.fault == "delay_lidar" and key == "lidar":
            self.queue.append(message)
            return
        if self.phase == "fault" and self.fault == "bad_"+key+"_frame":
            original = message
            message = copy.deepcopy(message)
            message.header.frame_id = "g5_intentionally_wrong_frame"
            assert original.header.frame_id != message.header.frame_id
            self.actions.append(dict(action="wrong_frame", stream=key, stamp_ns=self.stamp(message)))
        self.publishers[key].publish(message)

    @staticmethod
    def stamp(message):
        return message.header.stamp.sec*10**9+message.header.stamp.nanosec

    def arm(self):
        self.start_wall = time.monotonic()+1
        self.end_wall = self.start_wall+3
        self.phase = "before"
        self.samples.clear()

    def tick(self):
        wall = time.monotonic()
        if self.start_wall is not None:
            if self.phase == "before" and wall >= self.start_wall:
                self.phase = "fault"
                self.actions.append(dict(action="begin", wall=wall, clock_ns=self.clock[0], counts=dict(self.counts)))
            if self.phase == "fault" and wall >= self.end_wall:
                # Flush before allowing new undelayed clouds, preserving their
                # acquisition order. These are originals, not regenerated data.
                while self.queue:
                    message = self.queue.popleft()
                    self.publishers["lidar"].publish(message)
                    self.actions.append(dict(action="flush_delayed", stamp_ns=self.stamp(message), clock_ns=self.clock[0]))
                self.phase = "after"
                self.actions.append(dict(action="end", wall=wall, clock_ns=self.clock[0], counts=dict(self.counts)))
            if self.phase == "fault" and self.fault == "delay_lidar":
                while self.queue and self.clock[0]-self.stamp(self.queue[0]) >= 750_000_000:
                    message = self.queue.popleft()
                    self.publishers["lidar"].publish(message)
                    self.actions.append(dict(action="release_delayed", stamp_ns=self.stamp(message), clock_ns=self.clock[0]))
            if self.phase == "fault" and wall >= self.start_wall+.8 and self.health_process is None:
                self.health_log = (self.folder/"fault-health.log").open("w")
                command = [sys.executable, str(Path(self.check.__file__)), "--timeout", "1.2",
                           "--imu-topic", INPUT_TOPICS["imu"], "--lidar-topic", INPUT_TOPICS["lidar"]]
                self.health_process = subprocess.Popen(command, stdout=self.health_log, stderr=subprocess.STDOUT,
                    env={**os.environ, "ROS_LOG_DIR": str(self.folder/"health-ros-logs")}, start_new_session=True)
                self.actions.append(dict(action="health_check", command=command, wall=wall, clock_ns=self.clock[0]))
        if wall < self.next_sample:
            return
        self.next_sample = wall+.1
        ready = {k: s.ready(self.clock[0], wall, 8, .5) for k, s in self.streams.items()}
        states = {}
        for key, pid in self.pids.items():
            try:
                status = Path(f"/proc/{pid}/status").read_text()
                states[key] = next(line.split(":", 1)[1].strip() for line in status.splitlines() if line.startswith("State:"))
            except FileNotFoundError:
                states[key] = "exited"
        self.samples.append(dict(wall=wall, clock_ns=self.clock[0], phase=self.phase, ready=ready,
             reasons={k: s.reason for k, s in self.streams.items()}, counts=dict(self.counts), process_states=states))

    def close(self):
        self.closed = True
        if self.health_process is not None and self.health_process.poll() is None:
            self.health_process.send_signal(signal.SIGINT)
            try:
                self.health_process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.health_process.kill()
                self.health_process.wait(timeout=3)
        if self.health_log:
            self.health_log.close()
        self.journal.close()
        result = dict(fault=self.fault, requested_start_wall=self.start_wall, requested_end_wall=self.end_wall,
                      samples=self.samples, actions=self.actions, counts=dict(self.counts), invalid_counts=dict(self.invalid),
                      health_exit=None if self.health_process is None else self.health_process.returncode,
                      clock="independent live Gazebo /clock", input_topics=INPUT_TOPICS,
                      freshness="existing Stream.ready: 8 increasing valid samples, abs(sim age)<=0.5s, wall age<=0.5s")
        target = "input_imu" if self.fault in ("drop_imu", "bad_imu_frame") else "input_lidar"
        stable = [s for s in self.samples if s["phase"] == "fault" and s["wall"] >= self.start_wall+.75]
        result["stable_fault"] = dict(samples=len(stable), ready_counts={k: sum(s["ready"][k] for s in stable) for k in self.streams},
            canonical_ready_while_input_unhealthy=sum(s["ready"]["canonical"] and not s["ready"][target] for s in stable))
        result["during_fault_counts"] = dict(Counter(m["stream"] for m in self.messages if m["phase"] == "fault"))
        result["after_fault_counts"] = dict(Counter(m["stream"] for m in self.messages if m["phase"] == "after"))
        (self.folder/"fault-measurements.json").write_text(json.dumps(result, indent=2)+"\n")
        assert stable, "fault interval not observed"
        for key in ("raw_imu", "raw_lidar", "wheel"):
            assert result["during_fault_counts"].get(key, 0) > 5, "independent healthy stream stopped: "+key
        assert all(s["process_states"] and all(v != "exited" for v in s["process_states"].values()) for s in stable), "estimator/converter exited"
        assert any(not s["ready"][target] for s in stable), "intended fault did not make input health unavailable"
        assert result["health_exit"] == 1, "on-demand fault health did not report unavailable"
        return {k: v for k, v in result.items() if k not in ("samples", "actions")}
