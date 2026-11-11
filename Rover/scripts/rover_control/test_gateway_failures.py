#!/usr/bin/env python3
"""Manually exercise a standalone gateway; observe its console and output topic."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import time
from typing import Any

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.publisher import Publisher
import yaml


@dataclass(frozen=True)
class Phase:
    description: str
    duration: float
    linear: float = 0.0
    angular: float = 0.0
    fault: str = ""


def scenarios(config: dict[str, Any]) -> dict[str, list[Phase]]:
    """Use configured limits so the requested violations track YAML edits."""
    linear = config["linear_velocity"]
    angular = config["angular_velocity"]
    acceleration = config["linear_acceleration"]
    angular_acceleration = config["angular_acceleration"]
    timeout = float(config["source_timeout_sec"])
    # Allow enough time to reach or stop from either configured speed limit.
    ramp = max(abs(linear["min"]), linear["max"]) / min(
        abs(acceleration["min"]), acceleration["max"])
    angular_ramp = max(abs(angular["min"]), angular["max"]) / min(
        abs(angular_acceleration["min"]), angular_acceleration["max"])
    settle = max(ramp, angular_ramp) + timeout + 1.0
    moving = Phase("Valid forward command; expect acceleration-limited motion", settle,
                   linear=linear["max"])
    stopped = Phase("Zero command; expect one controlled-stop INFO if moving", settle)

    def rejection(fault: str, description: str) -> list[Phase]:
        return [moving, Phase(description, settle, linear=linear["max"], fault=fault), stopped]

    return {
        "within_limits": [Phase("Accepted: no limit warning", settle,
                                linear=linear["max"] / 2, angular=angular["max"] / 2), stopped],
        "positive_limits": [Phase("WARN once per axis; repeated requests must not flood logs",
                                   settle, linear=linear["max"] * 2,
                                   angular=angular["max"] * 2), stopped],
        "negative_limits": [Phase("WARN once per axis; negative requests clamp to minima",
                                   settle, linear=linear["min"] * 2,
                                   angular=angular["min"] * 2), stopped],
        "normal_stop": [moving, stopped],
        "reversal": [moving, Phase("Accepted reversal; output must ramp through zero",
                                    2 * settle, linear=linear["min"]), stopped],
        "nan": rejection("nan", "ERROR for non-finite linear velocity; controlled stop"),
        "infinity": rejection("infinity", "ERROR for non-finite angular velocity; controlled stop"),
        "unsupported_axis": rejection("axis", "ERROR: unsupported linear.y; controlled stop"),
        "wrong_frame": rejection("frame", "ERROR: body frame mismatch; controlled stop"),
        "zero_timestamp": rejection("zero_stamp", "ERROR: zero timestamp; controlled stop"),
        "stale_timestamp": rejection("stale", "ERROR: old timestamp; controlled stop"),
        "future_timestamp": rejection("future", "ERROR: future timestamp; controlled stop"),
        "timeout_recovery": [
            moving, Phase("No publication: expect one timeout WARN and controlled stop", settle,
                          fault="silence"),
            moving, Phase("Recovered, then silent again: expect a second timeout WARN", settle,
                          fault="silence"), stopped],
        "warning_recovery": [
            Phase("First limit violation: expect WARN", settle, linear=linear["max"] * 2),
            moving,
            Phase("Violation after valid input: expect WARN again", settle,
                  linear=linear["max"] * 2), stopped],
    }


def publish(node: Node, publisher: Publisher, phase: Phase, config: dict[str, Any]) -> None:
    # Silence deliberately sends nothing, exercising the gateway watchdog.
    if phase.fault == "silence":
        return
    message = TwistStamped()
    message.header.frame_id = str(config["body_frame"])
    message.header.stamp = node.get_clock().now().to_msg()
    message.twist.linear.x = float(phase.linear)
    message.twist.angular.z = float(phase.angular)
    if phase.fault == "nan":
        message.twist.linear.x = float("nan")
    elif phase.fault == "infinity":
        message.twist.angular.z = float("inf")
    elif phase.fault == "axis":
        message.twist.linear.y = 1.0
    elif phase.fault == "frame":
        message.header.frame_id = "deliberately_wrong_frame"
    elif phase.fault == "zero_stamp":
        message.header.stamp.sec = message.header.stamp.nanosec = 0
    elif phase.fault in ("stale", "future"):
        offset = int(float(config["source_timeout_sec"]) * 2) + 2
        message.header.stamp.sec += offset if phase.fault == "future" else -offset
    publisher.publish(message)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[2]
                        / "config/rover_control/cnc.yaml")
    parser.add_argument("--scenario", default="all", help="Scenario name, or all (default)")
    parser.add_argument("--list", action="store_true", help="List scenarios without starting ROS")
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())["command_gateway"]["ros__parameters"]
    cases = scenarios(config)
    if args.list:
        parser.exit(message="\n".join(cases) + "\n")
    if args.scenario != "all" and args.scenario not in cases:
        parser.error("Unknown scenario; use --list to see available names")
    selected = cases if args.scenario == "all" else {args.scenario: cases[args.scenario]}
    rclpy.init(args=["--ros-args", "--disable-external-lib-logs", "--disable-rosout-logs"])
    node = Node("gateway_failure_driver")
    publisher = node.create_publisher(TwistStamped, "/rover/cmd_vel", 1)
    started = False
    try:
        deadline = time.monotonic() + 5.0
        while node.count_subscribers("/rover/cmd_vel") == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if node.count_subscribers("/rover/cmd_vel") == 0:
            node.get_logger().error("No gateway subscriber found; start the standalone gateway first")
            return 1
        if node.count_publishers("/rover/cmd_vel") > 1:
            node.get_logger().error("Another command publisher exists; stop keyboard/script sources first")
            return 1
        node.get_logger().info("Manual observation run, not an automated pass/fail check. "
                               "Gateway must use use_sim_time:=false and the same YAML config.")
        node.get_logger().info("Invalid traffic also causes one timeout warning after the last valid request.")
        started = True
        period = 1.0 / float(config["publish_rate_hz"])
        for name, phases in selected.items():
            node.get_logger().info(f"SCENARIO: {name}")
            for phase in phases:
                node.get_logger().info(f"{phase.description} ({phase.duration:.1f}s)")
                deadline = time.monotonic() + phase.duration
                while time.monotonic() < deadline:
                    publish(node, publisher, phase, config)
                    time.sleep(period)
        node.get_logger().info("Finished. Final zero command sent; exiting publication will also "
                               "produce one gateway timeout warning while already stopped.")
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted; requesting zero. Gateway timeout provides the fallback stop.")
    finally:
        if started and rclpy.ok():
            publish(node, publisher, Phase("stop", 0.0), config)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
