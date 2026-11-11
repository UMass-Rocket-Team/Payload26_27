"""ROS-independent target generation. Durations describe requests, not travel."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from os import PathLike
from typing import Self
import math

import yaml


# A dataclass bundles values; frozen=True means each request cannot be edited
# after creation. A change in desired motion produces a new request instead.
@dataclass(frozen=True)
class MotionCommand:
    # mps = meters per second
    linear_mps: float = 0.0
    # radps = radians per second
    angular_radps: float = 0.0


@dataclass(frozen=True)
class TimedCommand:
    # This is time spent requesting a speed, including any gateway ramp-up.
    motion: MotionCommand
    duration_sec: float


def finite_number(value: object) -> float:
    # Python treats bool as a kind of int, so reject True/False explicitly.
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def validate_bounds(low: float, high: float) -> tuple[float, float]:
    low, high = finite_number(low), finite_number(high)
    if not low < 0 < high:
        raise ValueError("bounds must satisfy min < 0 < max")
    return low, high


# Tracks held keys and translates them into speeds. The window supplies key
# events; this class can be used and tested without pygame or ROS.
class KeyboardInput:
    def __init__(
        self, linear_bounds: tuple[float, float], angular_bounds: tuple[float, float]
    ) -> None:
        self.linear = validate_bounds(*linear_bounds)
        self.angular = validate_bounds(*angular_bounds)
        self.held: set[str] = set()

    def key(self, key: str, down: bool) -> None:
        if down:
            self.held.add(key)
        else:
            self.held.discard(key)

    def clear(self) -> None:
        self.held.clear()

    def target(self) -> MotionCommand:
        def axis(positive: str, negative: str, bounds: tuple[float, float]) -> float:
            # Both held or neither held gives zero; opposite keys cancel.
            if (positive in self.held) == (negative in self.held):
                return 0.0
            return bounds[1] if positive in self.held else bounds[0]
        return MotionCommand(axis("w", "s", self.linear), axis("a", "d", self.angular))


# Selects a target from a sequence without sleeping. The ROS node separately
# decides how often to ask for that target and publish it.
class ScriptedInput:
    def __init__(self, steps: Iterable[TimedCommand]) -> None:
        self.steps = list(steps)
        for step in self.steps:
            finite_number(step.motion.linear_mps)
            finite_number(step.motion.angular_radps)
            if finite_number(step.duration_sec) <= 0:
                raise ValueError("step durations must be positive")
        self.started: float | None = None
        self.last: float | None = None

    @classmethod
    def from_file(cls, path: str | PathLike[str]) -> Self:
        with open(path, encoding="utf-8") as stream:
            data = yaml.safe_load(stream)
        # Require the expected fields so a misspelled setting fails visibly.
        if not isinstance(data, dict) or set(data) != {"steps"} or not isinstance(data["steps"], list):
            raise ValueError("script must contain a steps list")
        steps: list[TimedCommand] = []
        for row in data["steps"]:
            if not isinstance(row, dict) or set(row) != {"linear_mps", "angular_radps", "duration_sec"}:
                raise ValueError("each step needs linear_mps, angular_radps, duration_sec")
            steps.append(TimedCommand(MotionCommand(finite_number(row["linear_mps"]),
                                                    finite_number(row["angular_radps"])),
                                      finite_number(row["duration_sec"])))
        return cls(steps)

    def target(self, now: float) -> MotionCommand:
        finite_number(now)
        if self.last is not None and now < self.last:
            raise ValueError("monotonic clock moved backward")
        self.last = now
        if self.started is None:
            self.started = now
        elapsed = now - self.started
        # Subtract completed steps to find where we are in the sequence. This
        # also skips over steps if a delayed update arrives after they ended.
        for step in self.steps:
            if elapsed < step.duration_sec:
                return step.motion
            elapsed -= step.duration_sec
        # Finishing the sequence keeps requesting zero on every later update.
        return MotionCommand()
