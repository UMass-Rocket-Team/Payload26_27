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
                                     "angular_acceleration.max:=0.0", "angular_velocity.min:=0.0",
                                     "downstream_type:=geometry_msgs/msg/Twist"])
def test_gateway_rejects_invalid_startup_parameters(override: str) -> None:
    config = Path(__file__).resolve().parents[2] / "config/rover_control/cnc.yaml"
    result = subprocess.run([os.environ["GATEWAY_EXECUTABLE"], "--ros-args",
                             "--params-file", str(config), "-p", override],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode != 0
    assert "ERROR" in result.stderr
    assert "Configuration failure" in result.stderr


def test_gateway_event_logs() -> None:
    """Repeated traffic must not repeat logs or change the existing stop behavior."""
    root = Path(__file__).resolve().parents[2]
    os.environ["ROS_DOMAIN_ID"] = "173"
    rclpy.init(args=["--ros-args", "--disable-external-lib-logs", "--disable-rosout-logs"])
    node = rclpy.create_node("logging_probe")
    publisher = node.create_publisher(TwistStamped, "/rover/cmd_vel", 1)
    outputs: list[TwistStamped] = []
    node.create_subscription(TwistStamped, "/diff_drive_controller/cmd_vel", outputs.append, 100)
    process = subprocess.Popen([os.environ["GATEWAY_EXECUTABLE"], "--ros-args",
        "--params-file", str(root / "config/rover_control/cnc.yaml"),
        "-p", "use_sim_time:=false"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def pump(duration: float, linear: float | None = None, angular: float = 0.0) -> None:
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if linear is not None:
                message = TwistStamped()
                message.header.frame_id = "base_link"
                message.header.stamp = node.get_clock().now().to_msg()
                message.twist.linear.x = linear
                message.twist.angular.z = angular
                publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=.01)
            time.sleep(.03)

    try:
        deadline = time.monotonic() + 10
        while node.count_subscribers("/rover/cmd_vel") == 0 and time.monotonic() < deadline:
            pump(.05)
        assert node.count_subscribers("/rover/cmd_vel") == 1
        pump(1.2, .5, 1.0)  # same excessive request: one warning per axis
        pump(.3, .6, 1.1)   # materially different violations after the throttle interval
        pump(1.2, 0.0)     # first normal stop
        assert outputs[-1].twist.linear.x == pytest.approx(0)
        pump(.4, .2)
        pump(1.0, 0.0)     # second normal stop
        pump(1.2, .5, 1.0) # warning rearmed after valid in-range requests
        pump(1.5)          # one timeout and timeout stop
        assert outputs[-1].twist.linear.x == pytest.approx(0)
        pump(.5, .2)
        pump(.15, float("nan"))
        pump(.15, 0.0, float("inf"))
        pump(1.2, float("nan"))  # invalid traffic cannot refresh the valid receipt
        assert outputs[-1].twist.linear.x == pytest.approx(0)
        pump(.4, .2)       # valid recovery rearms errors and timeout
        pump(.15, float("nan"))
        pump(1.3)
    finally:
        process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
    assert process.returncode == 0
    assert output.count("C&C started") == 1
    assert output.count("Requested linear") == 3
    assert output.count("Requested angular") == 3
    assert output.count("Decelerating to zero (zero command)") == 2
    assert output.count("Decelerating to zero (source timeout)") == 1
    assert output.count("Decelerating to zero (invalid command)") == 2
    assert output.count("No valid commands received") == 3
    assert output.count("Rejected command: linear velocity is not finite") == 2
    assert output.count("Rejected command: angular velocity is not finite") == 1
    assert "[WARN]" in output and "[ERROR]" in output and "[INFO]" in output


@pytest.mark.parametrize("mode", ["gateway", "source", "console", "keyboard", "quiet"])
def test_console_only_no_log_files(tmp_path: Path, mode: str) -> None:
    """Check real processes, with both existing logs and an absent ROS_LOG_DIR."""
    root = Path(__file__).resolve().parents[2]
    config = str(root / "config/rover_control/cnc.yaml")
    env = os.environ.copy()
    env.pop("ROS_LOG_DIR", None)
    env.pop("ROS_HOME", None)
    env["HOME"] = str(tmp_path)
    env["ROS_DOMAIN_ID"] = "175"
    env["SDL_VIDEODRIVER"] = "dummy"
    log_dir = tmp_path / ".ros/log"
    log_dir.mkdir(parents=True)
    sentinel = log_dir / "existing.log"
    sentinel.write_text("must remain unchanged\n")
    before = {p.relative_to(tmp_path): (p.read_bytes(), p.stat().st_mtime_ns)
              for p in tmp_path.rglob("*") if p.is_file()}
    if mode in ("console", "keyboard", "quiet"):
        command = ["ros2", "run", "rover_control", "cnc_console",
                   "use_sim_time:=false", f"input_mode:={'keyboard' if mode == 'keyboard' else 'scripted'}"]
    else:
        command = ([os.environ["GATEWAY_EXECUTABLE"]] if mode == "gateway" else
                   [sys.executable, str(root / "scripts/rover_control/command_source")])
        command += ["--ros-args", "--params-file", config, "-p", "use_sim_time:=false"]
        if mode == "source":
            command += ["-p", "input_mode:=scripted", "-p",
                        f"script_path:={root / 'config/rover_control/example_script.yaml'}"]
    if mode == "quiet":
        command.append("log_level:=warn")
    process = subprocess.Popen(command, env=env, cwd=tmp_path, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        time.sleep(3)
        assert process.poll() is None
    finally:
        # A real terminal sends Ctrl+C to the whole foreground process group,
        # including the ros2 run wrapper and its launched executable.
        os.killpg(process.pid, signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate()
            raise
    assert process.returncode == 0, output
    if mode == "quiet":
        assert "C&C started" not in output and "Active source:" not in output
    elif mode != "source":
        assert output.count("C&C started") == 1, output
    if mode not in ("gateway", "quiet"):
        assert output.count("Active source:") == 1, output
        expected_mode = "keyboard" if mode == "keyboard" else "scripted"
        assert f"Active source: {expected_mode}" in output, output
    assert "All log files can be found below" not in output
    after = {p.relative_to(tmp_path): (p.read_bytes(), p.stat().st_mtime_ns)
             for p in tmp_path.rglob("*") if p.is_file()}
    assert after == before, (output, after.keys())


@pytest.mark.parametrize("kind,parameter", [
    ("gateway", "linear_acceleration.min"),
    ("gateway", "angular_acceleration.max"),
    ("source", "linear_velocity.min"),
    ("source", "angular_velocity.max"),
])
def test_configuration_errors_are_console_only(tmp_path: Path, kind: str, parameter: str) -> None:
    root = Path(__file__).resolve().parents[2]
    command = ([os.environ["GATEWAY_EXECUTABLE"]] if kind == "gateway" else
               [sys.executable, str(root / "scripts/rover_control/command_source")])
    command += ["--ros-args", "--params-file", str(root / "config/rover_control/cnc.yaml"),
                "-p", f"{parameter}:=0.0"]
    env = os.environ.copy()
    env.pop("ROS_LOG_DIR", None)
    env.pop("ROS_HOME", None)
    env["HOME"] = str(tmp_path)
    result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=10)
    assert result.returncode != 0
    assert "[ERROR]" in result.stderr and "Configuration failure" in result.stderr
    assert parameter.split(".")[0] in result.stderr
    assert not list(tmp_path.rglob("*"))
