"""Exercise the real C++ node over DDS; no Gazebo required."""
import os
import signal
from pathlib import Path
import subprocess
import sys
import time

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped


def test_gateway_transport_limits_and_source_failure() -> None:
    executable = os.environ["GATEWAY_EXECUTABLE"]
    config = Path(__file__).resolve().parents[2] / "config/rover_control/cnc.yaml"
    # Isolate these synthetic requests from any developer's running rover.
    os.environ["ROS_DOMAIN_ID"] = "173"
    process = subprocess.Popen([executable, "--ros-args", "--params-file", str(config),
                                "-p", "use_sim_time:=false"])
    rclpy.init()
    node = rclpy.create_node("cnc_integration_probe")
    received: list[tuple[float, TwistStamped]] = []
    node.create_subscription(TwistStamped, "/diff_drive_controller/cmd_vel",
                             lambda msg: received.append((time.monotonic(), msg)), 100)
    publisher = node.create_publisher(TwistStamped, "/rover/cmd_vel", 1)

    def pump(
        duration: float, target: tuple[float, float] | None = None, invalid: bool = False
    ) -> None:
        end = time.monotonic() + duration
        next_send = 0
        while time.monotonic() < end:
            if target is not None and time.monotonic() >= next_send:
                msg = TwistStamped()
                msg.header.frame_id = "base_link"
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.twist.linear.x, msg.twist.angular.z = target
                if invalid:
                    msg.twist.linear.y = 1.0
                publisher.publish(msg)
                next_send = time.monotonic() + .04
            rclpy.spin_once(node, timeout_sec=.01)

    try:
        deadline = time.monotonic() + 10
        while node.count_subscribers("/rover/cmd_vel") == 0 and time.monotonic() < deadline:
            pump(.1)
        assert node.count_subscribers("/rover/cmd_vel") == 1
        pump(.3)
        assert received and all(msg.twist.linear.x == 0 for _, msg in received)
        assert node.count_publishers("/diff_drive_controller/cmd_vel") == 1
        pump(1.5, (.9, .9))
        assert received[-1][1].twist.linear.x == pytest.approx(.3)
        assert received[-1][1].twist.angular.z == pytest.approx(.75)
        assert received[-1][1].header.frame_id == "base_link"
        for (_, previous), (_, current) in zip(received, received[1:]):
            p = previous.header.stamp
            c = current.header.stamp
            dt = (c.sec - p.sec) + (c.nanosec - p.nanosec) / 1e9
            assert abs(current.twist.linear.x - previous.twist.linear.x) <= .3 * min(dt, .1) + .002
            assert abs(current.twist.angular.z - previous.twist.angular.z) <= .75 * min(dt, .1) + .005
        # No new request (source crash): hold until stale, then ramp, keep publishing.
        count = len(received)
        pump(.4)
        assert 0 < received[-1][1].twist.linear.x < .3
        pump(1.1)
        assert received[-1][1].twist.linear.x == pytest.approx(0)
        assert len(received) > count + 20
        pump(1.4, (-.3, -.75))
        assert received[-1][1].twist.linear.x == pytest.approx(-.3)
        # Invalid traffic must neither retain its target nor refresh freshness.
        pump(1.3, (.3, .75), invalid=True)
        assert received[-1][1].twist.linear.x == pytest.approx(0)
        pump(.4, (.3, 0.0))
        assert received[-1][1].twist.linear.x > 0
        pump(1.2, (0.0, 0.0))
        assert received[-1][1].twist.linear.x == pytest.approx(0)
    finally:
        process.terminate()
        process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


def test_real_scripted_source_and_final_stop(tmp_path: Path) -> None:
    root = Path(__file__).resolve().parents[2]
    script = tmp_path / "maneuver.yaml"
    script.write_text("steps:\n"
                      "  - {linear_mps: 0.0, angular_radps: 0.0, duration_sec: 1.0}\n"
                      "  - {linear_mps: 0.2, angular_radps: -0.4, duration_sec: 0.5}\n"
                      "  - {linear_mps: -0.2, angular_radps: 0.4, duration_sec: 0.5}\n")
    os.environ["ROS_DOMAIN_ID"] = "175"
    env = os.environ.copy()
    rclpy.init()
    node = rclpy.create_node("source_probe")
    messages: list[TwistStamped] = []
    node.create_subscription(TwistStamped, "/rover/cmd_vel", messages.append, 100)
    process = subprocess.Popen([sys.executable, str(root / "scripts/rover_control/command_source"),
        "--ros-args", "--params-file", str(root / "config/rover_control/cnc.yaml"),
        "-p", "input_mode:=scripted", "-p", "use_sim_time:=false",
        "-p", f"script_path:={script}"], env=env)
    try:
        end = time.monotonic() + 4
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        assert process.poll() is None
        assert len(messages) >= 40
        assert messages[0].twist.linear.x == 0
        assert any(msg.twist.linear.x == .2 and msg.twist.angular.z == -.4 for msg in messages)
        assert any(msg.twist.linear.x == -.2 and msg.twist.angular.z == .4 for msg in messages)
        assert all(msg.twist.linear.x == 0 and msg.twist.angular.z == 0 for msg in messages[-5:])
        assert all(msg.header.frame_id == "base_link" for msg in messages)
    finally:
        process.send_signal(signal.SIGINT)
        assert process.wait(timeout=10) == 0
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("override", ["publish_rate_hz:=0.0", "linear_acceleration.min:=0.0",
                                     "downstream_type:=geometry_msgs/msg/Twist"])
def test_gateway_rejects_invalid_startup_parameters(override: str) -> None:
    config = Path(__file__).resolve().parents[2] / "config/rover_control/cnc.yaml"
    result = subprocess.run([os.environ["GATEWAY_EXECUTABLE"], "--ros-args",
                             "--params-file", str(config), "-p", override],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode != 0
    assert "FATAL" in result.stderr
