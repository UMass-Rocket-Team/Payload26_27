from __future__ import annotations

import math
import signal
import time
from typing import TYPE_CHECKING, Literal, cast, overload

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import TwistStamped

from .inputs import KeyboardInput, MotionCommand, ScriptedInput, validate_bounds


if TYPE_CHECKING:
    # Editors need this type, but scripted mode should not load the window code.
    from .keyboard_window import KeyboardWindow


# ROS wrapper: choose one input strategy, then publish its requests on a timer.
class CommandSource(Node):
    def __init__(self) -> None:
        super().__init__("command_source")

        # These overloads tell the editor which type each parameter returns.
        # Only the implementation below them executes at runtime.
        @overload
        def parameter(name: str, kind: Literal[Parameter.Type.STRING]) -> str: ...

        @overload
        def parameter(name: str, kind: Literal[Parameter.Type.DOUBLE]) -> float: ...

        def parameter(name: str, kind: Parameter.Type) -> str | float:
            return cast(str | float, self.declare_parameter(
                name, kind, ParameterDescriptor(read_only=True)).value)

        mode = parameter("input_mode", Parameter.Type.STRING)
        rate = parameter("publish_rate_hz", Parameter.Type.DOUBLE)
        self.frame = parameter("body_frame", Parameter.Type.STRING)
        script = parameter("script_path", Parameter.Type.STRING)
        self.input_timeout = parameter("input_timeout_sec", Parameter.Type.DOUBLE)
        linear = validate_bounds(parameter("linear_velocity.min", Parameter.Type.DOUBLE),
                                 parameter("linear_velocity.max", Parameter.Type.DOUBLE))
        angular = validate_bounds(parameter("angular_velocity.min", Parameter.Type.DOUBLE),
                                  parameter("angular_velocity.max", Parameter.Type.DOUBLE))
        if not math.isfinite(rate) or rate <= 0 or not self.frame:
            raise ValueError("positive finite rate and nonempty body_frame required")
        if not math.isfinite(self.input_timeout) or self.input_timeout <= 1.0 / rate:
            raise ValueError("input_timeout_sec must exceed the source publish period")
        self.window: KeyboardWindow | None = None
        if mode == "keyboard":
            from .keyboard_window import KeyboardWindow
            self.window = KeyboardWindow(KeyboardInput(linear, angular))
        elif mode == "scripted":
            self.script = ScriptedInput.from_file(script)
        else:
            raise ValueError("input_mode must be keyboard or scripted")
        # A topic is a named message channel. The gateway subscribes to this one.
        self.publisher = self.create_publisher(TwistStamped, "/rover/cmd_vel", 1)
        self.first = True
        self.last_tick: float | None = None
        # The timer keeps refreshing requests even while the target is constant.
        # Steady time keeps it running when Gazebo's simulation clock is paused.
        self.timer = self.create_timer(1.0 / rate, self.tick,
                                      clock=Clock(clock_type=ClockType.STEADY_TIME))

    def tick(self) -> None:
        now = time.monotonic()
        # Pump GUI on this same thread. A stalled GUI cannot leave a publisher
        # thread refreshing stale held-key targets indefinitely.
        if self.window and self.last_tick is not None and now - self.last_tick > self.input_timeout:
            self.window.strategy.clear()
            self.window.pg.event.clear([self.window.pg.KEYDOWN, self.window.pg.KEYUP])
        self.last_tick = now
        target = self.window.target() if self.window else MotionCommand()
        if self.window and self.window.closed:
            self.timer.cancel()
        # With sim time, don't start a timed script until /clock is available.
        stamp = self.get_clock().now()
        if not self.first and stamp.nanoseconds > 0 and not self.window:
            target = self.script.target(now)
        if self.first or stamp.nanoseconds <= 0:
            target = MotionCommand()
        self.first = False
        # TwistStamped carries a velocity request plus its timestamp and frame.
        # These speeds are relative to the rover body: x is forward, z is yaw.
        msg = TwistStamped()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame
        msg.twist.linear.x = target.linear_mps
        msg.twist.angular.z = target.angular_radps
        self.publisher.publish(msg)

    def destroy_node(self) -> None:
        if self.window:
            self.window.close()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: CommandSource | None = None
    try:
        node = CommandSource()
        # spin waits for ROS work and runs callbacks such as the publishing timer.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A terminal and ROS launch can both deliver SIGINT. Do not interrupt
        # resource cleanup with the second signal.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
