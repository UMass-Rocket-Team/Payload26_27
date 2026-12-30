"""C's segment/action sequencing and estimated settling guards, without ROS.

This is not the F navigation executive or D command selector. Requests have
internal callback tokens; those tokens are NOT attached to velocity messages.
The caller must feed original canonical evidence and tick on monotonic time.
"""

from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from .reference import ReferenceError, planar_pose, wrap
from .route import validate_bound_route


@dataclass(frozen=True)
class TrackingConfig:
    controller_rate_hz: float
    translation_mps: float
    lookahead_m: float
    spin_radps: float
    position_tolerance_m: float
    heading_tolerance_deg: float
    settle_timeout_s: float
    action_timeout_factor: float
    action_timeout_margin_s: float
    minimum_approach_mps: float
    approach_distance_m: float
    curvature_radius_m: float
    curvature_min_mps: float
    spin_min_radps: float

    def __post_init__(self):
        if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
               for v in vars(self).values()):
            raise ValueError('tracking settings must be finite positive SI values')
        if self.heading_tolerance_deg >= 180:
            raise ValueError('heading tolerance must be below 180 degrees')
        if max(self.minimum_approach_mps, self.curvature_min_mps) > self.translation_mps:
            raise ValueError('minimum translation speeds exceed desired speed')
        if self.spin_min_radps > self.spin_radps:
            raise ValueError('minimum spin speed exceeds desired spin speed')

    @property
    def heading_tolerance_rad(self):
        return math.radians(self.heading_tolerance_deg)


def load_tracking_config(path):
    try:
        values = yaml.safe_load(Path(path).read_text())
        if not isinstance(values, dict):
            raise ValueError('tracking settings must be a mapping')
        return TrackingConfig(**values)
    except (TypeError, yaml.YAMLError) as exc:
        raise ValueError('missing, malformed or unexpected tracking configuration') from exc


@dataclass(frozen=True)
class Request:
    kind: str  # follow_path, spin, stop, cancel
    token: int
    segment_index: int
    angle_rad: float = 0.0
    timeout_s: float = 0.0


class SegmentTracker:
    """Explicit begin -> track -> stopped dwell -> Spin -> stopped dwell.

    Terminal action status is acknowledged separately from measured stop.
    Fault/cancel never starts another action. The helper cannot stop a drivetrain
    or revoke a publisher: its stop/cancel requests need the later D/F integration.
    """

    def __init__(self, session, route, config, *, prototype_final_stop=False, supervised=False):
        if prototype_final_stop and len(route.segments) != 1:
            raise ValueError('prototype settling requires a single lane')
        self.prototype_final_stop = prototype_final_stop
        self.supervised = supervised
        self.stop_ack = self.accepted_dwell = None
        self.session, self.route, self.config = session, route, config
        self.phase = 'IDLE'
        self.segment_index = 0
        self.reason = ''
        self.stop_verified = False
        self.active_token = None
        self._action_kind = None
        self._next_token = 1
        self._deadline = None
        self._stop_deadline = None
        self._after_stop = None
        self._stationary_since = None
        self._feedback = None
        self._requests = []

    def take_requests(self):
        requests, self._requests = tuple(self._requests), []
        return requests

    def _stop(self, now_ns):
        self.stop_ack = self.accepted_dwell = None
        self._requests.append(Request('stop', self.active_token or 0, self.segment_index))
        self.stop_verified = False
        self._stationary_since = None
        self._stop_deadline = now_ns + round(self.config.settle_timeout_s*1e9)

    def _prototype_stop(self):
        return (self.prototype_final_stop and self.phase == 'STOPPING'
                and self._action_kind == 'follow_path' and self._after_stop == 'complete'
                and self.active_token is None)

    def acknowledge_stop(self, ros_ns, monotonic_ns):
        # Called only on successful revoke after terminal action acknowledgement.
        if self._requires_ack() and self.stop_ack is None:
            if monotonic_ns > self._stop_deadline or ros_ns <= 0:
                self.fault('invalid or late stop acknowledgment', monotonic_ns)
                return
            self.stop_ack = ros_ns, monotonic_ns
            self._stationary_since = None

    def _requires_ack(self):
        return self._prototype_stop() or (
            self.supervised and self.phase == 'STOPPING' and self.active_token is None)

    def suspend_segment(self, monotonic_ns):
        if not self.supervised or self.phase != 'TRACK':
            raise ReferenceError('suspension requires an active supervised translation')
        self.cancel(monotonic_ns=monotonic_ns)
        self._after_stop = 'suspend'

    def resume_segment(self, monotonic_ns):
        if self.phase != 'SUSPENDED' or not self.stop_verified:
            raise ReferenceError('verified suspension required')
        self._action('follow_path', monotonic_ns)

    def _action(self, kind, now_ns, angle=0.0):
        if self.active_token is not None:
            raise RuntimeError('cannot overlap actions before terminal acknowledgment')
        self.active_token = self._next_token
        self._next_token += 1
        self._action_kind = kind
        nominal = (self.route.segments[self.segment_index].nominal.length_m / self.config.translation_mps
                   if kind == 'follow_path' else abs(angle) / self.config.spin_radps)
        timeout = self.config.action_timeout_factor*nominal + self.config.action_timeout_margin_s
        self._deadline = now_ns + round(timeout*1e9)
        self.phase = 'TRACK' if kind == 'follow_path' else 'SPIN'
        self.stop_verified = False
        self._requests.append(Request(kind, self.active_token, self.segment_index, angle, timeout))

    def begin(self, *, ros_ns, monotonic_ns):
        if self.phase != 'IDLE':
            raise ReferenceError('tracker requires a new instance and explicit begin')
        validate_bound_route(self.session, self.route, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
        if self._feedback is None or not self._settled(self._feedback):
            raise ReferenceError('initial advancing stationary dwell required')
        self._verify_pose(self.route.segments[0].path.odom_points[0])
        self._action('follow_path', monotonic_ns)

    def observe(self, evidence, *, ros_ns, monotonic_ns):
        try:
            self.session.observe(evidence, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
            validate_bound_route(self.session, self.route, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
        except (ValueError, TypeError) as exc:
            self.fault(str(exc), monotonic_ns)
            return
        self._feedback = evidence
        limit = self.session.config.stationary_linear_mps
        if self._requires_ack():
            if monotonic_ns > self._stop_deadline:
                self.fault('stop or cancellation acknowledgment deadline exceeded', monotonic_ns)
                return
            if (self.stop_ack is None or evidence.stamp_ns <= self.stop_ack[0]
                    or evidence.receipt_ns <= self.stop_ack[1]):
                self._stationary_since = None
                return
            if self._prototype_stop():
                limit = .015
        stationary = (math.hypot(*evidence.linear) <= limit
                      and math.hypot(*evidence.angular) <= self.session.config.stationary_angular_radps)
        if not stationary:
            self._stationary_since = None
        elif self._stationary_since is None:
            self._stationary_since = evidence.stamp_ns, evidence.receipt_ns
        if self.phase in ('STOPPING', 'CANCELLING', 'FAULT') and self.active_token is None:
            if self._settled(evidence):
                self.stop_verified = True
                if self.phase == 'FAULT':
                    return
                if self._after_stop == 'cancelled':
                    self.phase = 'CANCELLED'
                    return
                if self._after_stop == 'suspend':
                    self.phase = 'SUSPENDED'
                    return
                try:
                    target = self.route.segments[self.segment_index].path.odom_points[-1]
                    if self._after_stop == 'track':
                        target = self.route.segments[self.segment_index + 1].path.odom_points[0]
                    self._verify_pose(target)
                except ReferenceError as exc:
                    self.fault(str(exc), monotonic_ns)
                    return
                if self._after_stop == 'complete':
                    if self._prototype_stop():
                        self.accepted_dwell = dict(ack=self.stop_ack, start=self._stationary_since,
                                                   end=(evidence.stamp_ns, evidence.receipt_ns))
                    self.phase = 'COMPLETE'
                elif self._after_stop == 'align':
                    next_heading = self.route.segments[self.segment_index + 1].start_heading_rad
                    current = planar_pose(evidence.pose, self.session.config)
                    self._action('spin', monotonic_ns, wrap(next_heading - current.yaw))
                elif self._after_stop == 'track':
                    self.segment_index += 1
                    self._action('follow_path', monotonic_ns)

    def _settled(self, evidence):
        if self._stationary_since is None:
            return False
        dwell = round(self.session.config.stationary_dwell_s*1e9)
        return (evidence.stamp_ns - self._stationary_since[0] >= dwell
                and evidence.receipt_ns - self._stationary_since[1] >= dwell)

    def _verify_pose(self, target):
        pose = planar_pose(self._feedback.pose, self.session.config)
        if math.hypot(pose.x - target.x, pose.y - target.y) > self.config.position_tolerance_m:
            raise ReferenceError('estimated endpoint outside tolerance')
        if abs(wrap(pose.yaw - target.yaw)) > self.config.heading_tolerance_rad:
            raise ReferenceError('estimated heading outside tolerance')

    def action_terminal(self, token, succeeded, *, monotonic_ns):
        if token is None or token != self.active_token:
            return  # late callback cannot affect a newer action
        if (self.prototype_final_stop and self.phase == 'TRACK'
                and monotonic_ns > self._deadline):
            self.fault('action deadline exceeded', monotonic_ns)
        self.active_token = None
        self._deadline = None
        if self.phase == 'FAULT':
            self._stop(monotonic_ns)
            return
        if self.phase == 'CANCELLING':
            self.phase = 'STOPPING'
            self._stop(monotonic_ns)
            return
        if not succeeded:
            self.fault('action rejected, aborted or unsuccessful', monotonic_ns)
            return
        self.phase = 'STOPPING'
        self._after_stop = ('track' if self._action_kind == 'spin' else
                            'complete' if self.segment_index + 1 == len(self.route.segments) else 'align')
        self._stop(monotonic_ns)

    def cancel(self, *, monotonic_ns):
        if self.phase in ('COMPLETE', 'CANCELLED', 'FAULT'):
            return
        self.reason = 'explicit cancellation'
        self._after_stop = 'cancelled'
        self.phase = 'CANCELLING' if self.active_token is not None else 'STOPPING'
        if self.active_token is not None:
            self._requests.append(Request('cancel', self.active_token, self.segment_index))
        self._stop(monotonic_ns)

    def fault(self, reason, monotonic_ns):
        if self.phase == 'FAULT':
            return
        self.reason, self.phase = str(reason), 'FAULT'
        if self.active_token is not None:
            self._requests.append(Request('cancel', self.active_token, self.segment_index))
        self._stop(monotonic_ns)

    def tick(self, *, ros_ns, monotonic_ns):
        if self.phase in ('IDLE', 'COMPLETE', 'CANCELLED', 'FAULT'):
            return
        try:
            validate_bound_route(self.session, self.route, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
        except (ValueError, TypeError) as exc:
            self.fault(str(exc), monotonic_ns)
            return
        if self._deadline is not None and monotonic_ns > self._deadline:
            self.fault('action deadline exceeded', monotonic_ns)
        elif self.phase in ('STOPPING', 'CANCELLING') and monotonic_ns > self._stop_deadline:
            self.fault('stop or cancellation acknowledgment deadline exceeded', monotonic_ns)
