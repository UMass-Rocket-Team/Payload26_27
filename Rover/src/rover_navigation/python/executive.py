"""F supervision for a bound route and disconnected action and planner ports.

The selector receives evidence and ticks independently. This executive issues
goals and plan requests for the caller to dispatch, and consumes their results.
All times are integer nanoseconds. No ROS or drivetrain connections are made.
"""

from dataclasses import dataclass
import math
from uuid import UUID, uuid4

from .autonomous import Renewal, Snapshot
from .reference import Pose2, ReferenceError, planar_pose, wrap
from .route import BoundSegment
from .tracking import SegmentTracker


@dataclass(frozen=True)
class Goal:
    uuid: UUID
    source: str
    segment_id: str
    start: Pose2
    target: Pose2
    angle: float
    token: int | None  # nominal tracker callback only


@dataclass(frozen=True)
class PlanRequest:
    segment: BoundSegment
    progress: float
    pose: Pose2
    snapshot: Snapshot


@dataclass(frozen=True)
class Detour:
    request: PlanRequest
    side: int
    corners: tuple[Pose2, ...]
    rejoin_m: float


def along(start, pose):
    return ((pose.x - start.x) * math.cos(start.yaw)
            + (pose.y - start.y) * math.sin(start.yaw))


class Executive:
    def __init__(self, session, route, config, selector):
        self.tracker = SegmentTracker(session, route, config, supervised=True)
        self.selector = selector
        self.state = 'DISARMED'
        self.reason = ''
        self.events = []
        self.bypassed = []
        self.goal = self.plan = self.detour = None
        self.leg = 0
        self.progress = 0.
        self.ready_since = self.last_sample = None
        self.deadline = self.stop_ack = self.rest = None
        self.after_stop = None
        self.retry = False
        self.issued = []
        self.cancellations = []

    @property
    def segment(self):
        return self.tracker.route.segments[self.tracker.segment_index]

    @property
    def pose(self):
        return planar_pose(self.selector.core.feedback.pose, self.tracker.session.config)

    def transition(self, state, mono, reason=''):
        self.state, self.reason = state, reason
        self.events.append((mono, state, self.segment.nominal.segment_id, reason))

    def step(self, ros, mono, *, servers_ready=True):
        """Run after each fresh matched sample and on the executive timer."""
        selector = self.selector
        selector.tick(ros, mono)
        sample = selector.core.feedback
        clocks = dict(ros_ns=ros, monotonic_ns=mono)
        if self.state in ('FAULT', 'BLOCKED', 'CANCELLED', 'COMPLETE'):
            return
        if selector.fault:
            self.fault(selector.fault, ros, mono)
            return
        if sample and sample != self.last_sample:
            self.last_sample = sample
            self.tracker.observe(sample, **clocks)
        if (not servers_ready or not sample or not selector.snapshot
                or not selector.snapshot.current(ros, mono)
                or not selector.core._feedback_fresh(ros, mono)):
            if self.state in ('DISARMED', 'READY', 'SUSPENDED'):
                self.ready_since = None
                if self.state != 'SUSPENDED':
                    self.state = 'DISARMED'
            else:
                self.fault('missing or stale health evidence', ros, mono)
            return
        if self.state == 'WAIT_MAP' and mono >= self.deadline:
            self.transition('BLOCKED', mono, 'no relevant map change')
            return
        if self.deadline is not None and mono >= self.deadline:
            self.fault('phase deadline exceeded', ros, mono)
            return
        self.tracker.tick(**clocks)
        if self.tracker.phase == 'FAULT':
            self.fault(self.tracker.reason, ros, mono)
            return
        if self.state in ('DISARMED', 'READY', 'SUSPENDED'):
            if math.hypot(*sample.linear) > .01 or math.hypot(*sample.angular) > .03:
                self.ready_since = None
                if self.state != 'SUSPENDED':
                    self.state = 'DISARMED'
            elif self.ready_since is None:
                self.ready_since = sample.stamp_ns, sample.receipt_ns
            elif (self.state == 'DISARMED' and self.stable(sample)
                  and selector.ready_for_start(ros, mono)):
                self.transition('READY', mono)
        elif self.state == 'SETTLE':
            self.settle(sample, ros, mono)
        elif self.state == 'WAIT_MAP':
            if selector.snapshot.relevant_revision != self.blocked_revision:
                self.retry = True
                self.request_plan(mono)
        elif self.state == 'ARMING':
            if selector.core.generation != self.generation:
                self.fault('authority changed during handover', ros, mono)
            elif selector.selection_confirmed and selector.core.ready_to_arm(ros, mono):
                self.activate(ros, mono)
        elif self.state in ('TRACK', 'SPIN', 'TRACK_DETOUR', 'ALIGN_DETOUR'):
            self.supervise(ros, mono)

    def stable(self, sample):
        return (self.ready_since is not None
                and sample.stamp_ns - self.ready_since[0] >= 500_000_000
                and sample.receipt_ns - self.ready_since[1] >= 500_000_000)

    def start(self, ros, mono):
        if self.state == 'READY' and not self.selector.ready_for_start(ros, mono):
            self.state = 'DISARMED'
        if self.state != 'READY':
            raise ReferenceError('explicit start requires stable readiness')
        self.tracker.begin(ros_ns=ros, monotonic_ns=mono)
        self.nominal_goal(ros, mono)

    def nominal_goal(self, ros, mono):
        request, = self.tracker.take_requests()
        if request.kind == 'spin':
            target = self.tracker.route.segments[self.tracker.segment_index + 1].path.odom_points[0]
            self.prepare('spin', target, request.token, ros, mono)
        else:
            self.prepare('track', self.segment.path.odom_points[-1], request.token, ros, mono)

    def prepare(self, source, target, token, ros, mono):
        self.generation = self.selector.select(source, ros, mono)
        self.goal = Goal(uuid4(), source, self.segment.nominal.segment_id, self.pose, target,
                         wrap(target.yaw - self.pose.yaw), token)
        self.deadline = mono + round(self.tracker.config.settle_timeout_s * 1e9)
        self.transition('ARMING', mono)

    def activate(self, ros, mono):
        goal = self.goal
        if not self.path_clear():
            self.obstructed(ros, mono)
            return
        armed = self.selector.arm(goal.uuid, ros, mono)
        if armed is None:
            return  # waiting for the independent selector's acknowledgement
        if not armed:
            self.fault('selector refused arm', ros, mono)
            return
        config = self.tracker.config
        distance = math.hypot(goal.target.x - goal.start.x, goal.target.y - goal.start.y)
        duration = distance / config.translation_mps if goal.source == 'track' else abs(goal.angle) / config.spin_radps
        self.deadline = mono + round((config.action_timeout_factor * duration
                                      + config.action_timeout_margin_s) * 1e9)
        self.progress_check = mono, 0.
        if self.detour:
            self.transition('TRACK_DETOUR' if goal.source == 'track' else 'ALIGN_DETOUR', mono)
        else:
            self.transition('TRACK' if goal.source == 'track' else 'SPIN', mono)
        self.issued.append(goal)
        self.supervise(ros, mono)

    def path_clear(self):
        return self.selector.snapshot.path_clear(self.goal, self.pose, self.detour, self.leg) is True

    def obstructed(self, ros, mono):
        if self.goal.token is not None and self.goal.source == 'track':
            self.tracker.suspend_segment(mono)
            outcome = 'plan'
        else:
            if self.goal.token is not None:
                self.tracker.cancel(monotonic_ns=mono)
            outcome = 'blocked'
        self.stop(outcome, ros, mono)

    def supervise(self, ros, mono):
        goal, pose = self.goal, self.pose
        if not self.selector.core.armed:
            self.fault('authority lost', ros, mono)
            return
        if self.state == 'TRACK':
            start = self.segment.path.odom_points[0]
            self.progress = max(self.progress, min(self.segment.nominal.length_m, along(start, pose)))
        if not self.path_clear():
            self.obstructed(ros, mono)
            return
        if goal.source == 'track':
            progress = along(goal.start, pose)
            near = math.hypot(goal.target.x - pose.x, goal.target.y - pose.y) <= .05
            minimum = .05
        else:
            remaining = abs(wrap(goal.target.yaw - pose.yaw))
            progress = abs(goal.angle) - remaining
            near = remaining <= math.radians(5)
            minimum = math.radians(5)
        since, previous = self.progress_check
        if near or progress - previous >= minimum:
            self.progress_check = mono, progress
        elif mono - since >= 3_000_000_000:
            self.fault('no progress', ros, mono)
            return
        grant = self.selector.grant
        if not grant or mono - grant.issued_ns >= 50_000_000:
            renewal = Renewal(self.selector.binding(goal.uuid), ros, mono)
            if not self.selector.renew(renewal, ros, mono):
                self.fault('authorization rejected', ros, mono)

    def stop(self, outcome, ros, mono):
        self.selector.stop(outcome, ros, mono)
        self.after_stop = outcome
        self.plan = None
        self.deadline = mono + round(self.tracker.config.settle_timeout_s * 1e9)
        self.transition('SETTLE', mono, outcome)
        if self.selector.core.pending_action:
            self.cancellations.append(self.goal.uuid)
        else:
            # A prepared nominal request may be withdrawn before dispatch.
            if self.tracker.phase == 'CANCELLING':
                self.tracker.action_terminal(self.tracker.active_token, False, monotonic_ns=mono)
            self.acknowledge(ros, mono)

    def acknowledge(self, ros, mono):
        self.stop_ack = ros, mono
        self.rest = None
        self.tracker.acknowledge_stop(ros, mono)
        self.tracker.take_requests()

    def terminal(self, uuid, success, ros, mono):
        core = self.selector.core
        if not self.goal or uuid != self.goal.uuid or not core.pending_action:
            return
        self.selector.tick(ros, mono)
        if not self.selector.terminal(uuid, ros, mono):
            return False
        if self.state == 'FAULT':
            return
        if mono >= self.deadline:
            self.fault('late terminal acknowledgement', ros, mono)
            return
        if self.goal.token is not None:
            self.tracker.action_terminal(self.goal.token, success, monotonic_ns=mono)
        if self.selector.fault or self.tracker.phase == 'FAULT':
            self.fault(self.selector.fault or self.tracker.reason, ros, mono)
        elif self.state == 'SETTLE':
            self.acknowledge(ros, mono)
        elif not success:
            self.fault('action failed', ros, mono)
        else:
            self.stop('detour' if self.detour else 'nominal', ros, mono)
        return True

    def settle(self, sample, ros, mono):
        if self.selector.core.pending_action:
            return
        if (sample.stamp_ns <= self.stop_ack[0] or sample.receipt_ns <= self.stop_ack[1]
                or math.hypot(*sample.linear) > .01 or math.hypot(*sample.angular) > .03):
            self.rest = None
            return
        if not self.rest:
            self.rest = sample.stamp_ns, sample.receipt_ns
        if (sample.stamp_ns - self.rest[0] < 200_000_000
                or sample.receipt_ns - self.rest[1] < 200_000_000):
            return
        outcome = self.after_stop
        if outcome == 'plan':
            self.retry = False
            self.request_plan(mono)
        elif outcome == 'nominal':
            if self.tracker.phase == 'COMPLETE':
                self.transition('COMPLETE', mono)
            else:
                if self.tracker.phase == 'TRACK':
                    self.progress = 0.
                self.nominal_goal(ros, mono)
        elif outcome == 'detour':
            self.advance_detour(ros, mono)
        else:
            if outcome == 'suspended':
                self.deadline = self.ready_since = None
            self.transition(outcome.upper(), mono)

    def request_plan(self, mono):
        self.plan = PlanRequest(self.segment, self.progress, self.pose, self.selector.snapshot)
        self.deadline = mono + 2_000_000_000
        self.transition('PLAN_DETOUR', mono)

    def planned(self, request, detour, ros, mono):
        if self.state != 'PLAN_DETOUR' or request is not self.plan:
            return
        self.selector.tick(ros, mono)
        if (self.selector.fault or mono >= self.deadline or request.snapshot != self.selector.snapshot
                or not request.snapshot.current(ros, mono)
                or not self.selector.core._feedback_fresh(ros, mono)):
            self.fault('expired or superseded plan', ros, mono)
            return
        self.plan = None
        if detour is None:
            self.blocked_revision = request.snapshot.relevant_revision
            self.deadline = mono + 3_000_000_000
            self.transition('BLOCKED' if self.retry else 'WAIT_MAP', mono, 'no feasible path')
            return
        if (detour.request is not request or not detour.corners or detour.side not in (-1, 1)
                or not all(isinstance(corner, Pose2) for corner in detour.corners)
                or not self.progress < detour.rejoin_m <= self.segment.nominal.length_m):
            self.fault('invalid detour', ros, mono)
            return
        start = self.segment.path.odom_points[0]
        end = detour.corners[-1]
        if (math.hypot(end.x - start.x - detour.rejoin_m * math.cos(start.yaw),
                       end.y - start.y - detour.rejoin_m * math.sin(start.yaw)) > 1e-6):
            self.fault('detour ends outside nominal segment', ros, mono)
            return
        self.detour, self.leg = detour, 0
        self.align(ros, mono)

    def align(self, ros, mono):
        pose = self.pose
        if self.leg == len(self.detour.corners):
            yaw = self.segment.start_heading_rad
        else:
            target = self.detour.corners[self.leg]
            yaw = math.atan2(target.y - pose.y, target.x - pose.x)
        self.prepare('spin', Pose2(pose.x, pose.y, yaw), None, ros, mono)

    def advance_detour(self, ros, mono):
        goal, pose = self.goal, self.pose
        if (math.hypot(goal.target.x - pose.x, goal.target.y - pose.y) > .05
                or abs(wrap(goal.target.yaw - pose.yaw)) > math.radians(5)):
            self.fault('detour endpoint outside tolerance', ros, mono)
        elif goal.source == 'track':
            self.leg += 1
            self.align(ros, mono)
        elif self.leg < len(self.detour.corners):
            corner = self.detour.corners[self.leg]
            self.prepare('track', Pose2(corner.x, corner.y, goal.target.yaw), None, ros, mono)
        else:
            distance = self.detour.rejoin_m
            end = self.detour.corners[-1]
            if math.hypot(pose.x - end.x, pose.y - end.y) > .05 or not self.path_clear():
                self.fault('rejoin or continuation invalid', ros, mono)
                return
            self.bypassed.append((goal.segment_id, self.progress, distance))
            self.progress = distance
            self.detour = None
            self.tracker.resume_segment(mono)
            self.nominal_goal(ros, mono)

    def cancel(self, ros, mono, *, takeover=False):
        if self.state in ('FAULT', 'COMPLETE', 'CANCELLED', 'BLOCKED', 'SUSPENDED'):
            return
        if takeover and self.state == 'TRACK':
            self.tracker.suspend_segment(mono)
        elif self.tracker.phase in ('TRACK', 'SPIN', 'CANCELLING', 'STOPPING'):
            self.tracker.cancel(monotonic_ns=mono)
        self.stop('suspended' if takeover else 'cancelled', ros, mono)
        if takeover:
            self.selector.select('manual', ros, mono)

    def resume(self, ros, mono):
        """Resume a retained nominal translation after explicit manual release."""
        core = self.selector.core
        if (self.state != 'SUSPENDED' or self.tracker.phase != 'SUSPENDED'
                or self.detour or self.goal.source != 'track' or self.goal.token is None):
            raise ReferenceError('resume requires a suspended nominal translation')
        self.step(ros, mono)
        if (self.state != 'SUSPENDED' or core.source != 'manual' or core.armed
                or core.pending_action or not core.neutral or not core.feedback
                or not self.stable(core.feedback) or not core.ready_to_arm(ros, mono)):
            raise ReferenceError('manual release and fresh stationary readiness required')
        self.tracker.session.validate_path(self.segment.path, ros_ns=ros, monotonic_ns=mono)
        start = self.segment.path.odom_points[0]
        pose = self.pose
        distance = along(start, pose)
        offset = (pose.y-start.y)*math.cos(start.yaw) - (pose.x-start.x)*math.sin(start.yaw)
        config = self.tracker.config
        if (abs(distance-self.progress) > config.position_tolerance_m
                or abs(offset) > config.position_tolerance_m
                or abs(wrap(pose.yaw-start.yaw)) > config.heading_tolerance_rad
                or not self.path_clear()):
            raise ReferenceError('retained segment or continuation invalid')
        self.tracker.resume_segment(mono)
        self.nominal_goal(ros, mono)

    def fault(self, reason, ros, mono):
        if reason == 'clock rewind':
            self.tracker.session.invalidate(reason)
        self.selector.fail(reason, ros, mono)
        if self.selector.core.pending_action and self.goal.uuid not in self.cancellations:
            self.cancellations.append(self.goal.uuid)
        self.transition('FAULT', mono, reason)
