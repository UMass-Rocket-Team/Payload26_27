"""F selector. The owner drives tick independently of the executive."""

from dataclasses import dataclass
import math
from uuid import UUID

from .authority import Command, CommandAuthority
from .reference import Pose2, ReferenceError, validate_evidence, wrap


@dataclass(frozen=True)
class Snapshot:
    epoch: int
    generation: int
    stamp_ns: int
    receipt_ns: int
    # The adapter supplies the results of mirror and pipeline validation.
    matched: bool
    healthy: bool
    relevant_revision: int
    path_clear: object
    swept_clear: object

    @property
    def key(self):
        return self.epoch, self.generation

    def current(self, ros, mono):
        return (self.matched is True and self.healthy is True
                and self.epoch > 0 and self.generation > 0
                and self.stamp_ns > 0 and self.receipt_ns > 0
                and 0 <= ros - self.stamp_ns <= 300_000_000
                and 0 <= mono - self.receipt_ns <= 300_000_000)


@dataclass(frozen=True)
class Binding:
    generation: int
    source: str
    goal: UUID
    map_key: tuple


@dataclass(frozen=True)
class Renewal:
    binding: Binding
    stamp_ns: int
    issued_ns: int


@dataclass(frozen=True)
class Candidate:
    binding: Binding
    pose: Pose2
    pose_stamp_ns: int
    command: Command


class AutonomousSelector:
    """One serialized decision path for timer, renewal and candidate events."""

    def __init__(self, config, publish, *, timeout_s=.25):
        self.core = CommandAuthority(config, timeout_s)
        self.publish = publish
        self.snapshot = self.grant = self.last_renewal = None
        self.moving = False
        self.fault = None
        self.feedback_history = {}

    def hold(self, ros, mono):
        """Request zero while retaining the current grant."""
        zero = Command(ros, self.core.config.body_frame, (0.,)*3, (0.,)*3)
        self.publish(mono, zero)
        self.moving = False

    def stop(self, reason, ros, mono):
        self.core.revoke(reason, mono)
        self.grant = self.last_renewal = None
        self.hold(ros, mono)

    def select(self, source, ros, mono):
        return self.core.select(source, self.core.generation, ros, mono)

    def ready_for_start(self, ros, mono):
        return True

    @property
    def selection_confirmed(self):
        return True

    def terminal(self, goal, ros, mono):
        self.core.terminal(self.core.pending_action[0], str(goal), mono)
        return True

    def fail(self, reason, ros, mono):
        if self.fault is None:
            self.fault = reason
            self.stop(reason, ros, mono)

    def tick(self, ros, mono):
        armed = self.core.armed
        self.core.tick(ros, mono)
        if armed and not self.core.armed:
            self.fail(self.core.reason, ros, mono)
        elif self.last_renewal and (mono - self.last_renewal.issued_ns >= self.core.budget
                                    or ros - self.last_renewal.stamp_ns >= self.core.budget):
            self.fail('executive authorization expired', ros, mono)
        elif self.core.armed and self.core.source in ('track', 'spin') and not self.snapshot.current(ros, mono):
            self.fail('map evidence expired', ros, mono)

    def observe(self, evidence, snapshot, ros, mono):
        self.observe_feedback(evidence, ros, mono)
        self.update_map(snapshot, ros, mono)

    def observe_feedback(self, evidence, ros, mono):
        self.tick(ros, mono)
        armed = self.core.armed
        self.core.observe(evidence, ros, mono)
        if armed and not self.core.armed:
            self.fail(self.core.reason, ros, mono)
        if self.core.feedback is None:
            self.feedback_history.clear()
        else:
            self.feedback_history[evidence.stamp_ns] = evidence
            for stamp, sample in tuple(self.feedback_history.items()):
                if mono - sample.receipt_ns > 300_000_000:
                    del self.feedback_history[stamp]

    def update_map(self, snapshot, ros, mono):
        self.tick(ros, mono)
        previous = self.snapshot
        if previous and snapshot != previous:
            if (snapshot.epoch != previous.epoch or snapshot.generation <= previous.generation
                    or snapshot.stamp_ns <= previous.stamp_ns
                    or snapshot.receipt_ns <= previous.receipt_ns):
                self.fail('map epoch changed or conflicting generation', ros, mono)
                return
            self.withdraw(ros, mono)
        self.snapshot = snapshot
        if self.core.armed and self.core.source in ('track', 'spin') and not snapshot.current(ros, mono):
            self.fail('invalid map evidence', ros, mono)

    def withdraw(self, ros, mono):
        self.grant = None
        if self.moving:
            self.hold(ros, mono)

    def arm(self, goal, ros, mono):
        self.tick(ros, mono)
        if self.fault or not self.snapshot or not self.snapshot.current(ros, mono):
            return False
        if not isinstance(goal, UUID) or not goal.int or self.core.source not in ('track', 'spin'):
            return False
        self.core.arm(self.core.generation, ros, mono)
        self.core.bind_action(self.core.generation, str(goal))
        return True

    def binding(self, goal):
        return Binding(self.core.generation, self.core.source, goal, self.snapshot.key)

    def renew(self, renewal, ros, mono):
        self.tick(ros, mono)
        binding = renewal.binding
        if (not self.core.armed or binding != self.binding(binding.goal)
                or self.core.pending_action != (binding.generation, str(binding.goal))
                or not self.core.fence_ros <= renewal.stamp_ns <= ros
                or not self.core.fence_mono <= renewal.issued_ns <= mono
                or ros - renewal.stamp_ns >= self.core.budget
                or mono - renewal.issued_ns >= self.core.budget
                or self.last_renewal and (renewal.issued_ns <= self.last_renewal.issued_ns
                                          or renewal.stamp_ns <= self.last_renewal.stamp_ns)):
            return False
        self.core.heartbeat(binding.generation, ros, mono)
        self.grant = self.last_renewal = renewal
        return True

    def receive(self, candidate, ros, mono, *, recheck=None, receipt=None):
        self.tick(ros, mono)
        if not self.grant or candidate.binding != self.grant.binding:
            return False
        if (not self.core.armed or self.core.pending_action != (
                candidate.binding.generation, str(candidate.binding.goal))
                or self.binding(candidate.binding.goal) != candidate.binding):
            self.fail('authority changed', ros, mono)
            return False
        feedback = self.feedback_history.get(candidate.pose_stamp_ns)
        if feedback is None:
            return False
        try:
            pose = validate_evidence(feedback, self.core.config, ros, mono)
        except ReferenceError:
            return False
        config = self.core.config
        if (math.hypot(candidate.pose.x - pose.x, candidate.pose.y - pose.y) > config.tf_position_tolerance_m
                or abs(wrap(candidate.pose.yaw - pose.yaw)) > config.tf_angle_tolerance_rad
                or self.snapshot.swept_clear(candidate) is not True):
            self.fail('candidate pose or swept corridor invalid', ros, mono)
            return False
        command = candidate.command
        # The swept check can consume the remainder of a short lease.
        if recheck is not None:
            ros, mono = recheck()
            self.tick(ros, mono)
            if not self.grant:
                return False
        if not self.core.receive(candidate.binding.source, command, ros, mono, receipt=receipt):
            if not self.core.armed:
                self.fail(self.core.reason, ros, mono)
            return False
        self.publish(mono, command)
        self.moving = any(command.linear + command.angular)
        return True
