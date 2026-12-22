"""ROS-independent Component A contract; no command or motion authorization API.

Call observe for each matched odometry/TF acquisition, and check at each use
and while waiting for data. The caller supplies original acquisition stamps,
monotonic receipt time, and a localization generation token. A reset notification
must call invalidate even when ROS stamps continue to increase.
"""

from dataclasses import dataclass
import math


class ReferenceError(ValueError):
    """Invalid evidence or reference operation; motion consumers must inhibit."""


def finite(values):
    if not all(isinstance(v, (float, int)) and not isinstance(v, bool)
               and math.isfinite(v) for v in values):
        raise ReferenceError("nonfinite or nonnumeric geometry")


def positive_ns(value):
    if type(value) is not int or value <= 0:
        raise ReferenceError("timestamp must be a positive integer in nanoseconds")


def wrap(angle):
    finite((angle,))
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class ReferenceConfig:
    odom_frame: str
    body_frame: str
    max_pose_age_s: float
    max_receipt_age_s: float
    stationary_linear_mps: float
    stationary_angular_radps: float
    stationary_dwell_s: float
    quaternion_norm_tolerance: float
    min_heading_projection: float
    tf_position_tolerance_m: float
    tf_angle_tolerance_rad: float

    def __post_init__(self):
        if (not isinstance(self.odom_frame, str) or not self.odom_frame
                or not isinstance(self.body_frame, str) or not self.body_frame
                or self.odom_frame == self.body_frame
                or any(f.startswith('/') or f.strip() != f or any(c.isspace() for c in f)
                       for f in (self.odom_frame, self.body_frame))):
            raise ReferenceError("invalid reference frames")
        values = tuple(v for k, v in vars(self).items() if not k.endswith('frame'))
        finite(values)
        if any(v <= 0 for v in values):
            raise ReferenceError("reference configuration values must be positive")
        if self.quaternion_norm_tolerance >= 1 or self.min_heading_projection >= 1:
            raise ReferenceError("invalid orientation validation tolerances")


@dataclass(frozen=True)
class Pose2:
    x: float
    y: float
    yaw: float

    def __post_init__(self):
        finite((self.x, self.y, self.yaw))
        object.__setattr__(self, 'yaw', wrap(self.yaw))


@dataclass(frozen=True)
class RigidPose:
    position: tuple  # x, y, z in parent frame
    orientation: tuple  # quaternion x, y, z, w

    def __post_init__(self):
        object.__setattr__(self, 'position', tuple(self.position))
        object.__setattr__(self, 'orientation', tuple(self.orientation))
        if len(self.position) != 3 or len(self.orientation) != 4:
            raise ReferenceError("invalid pose dimensions")


@dataclass(frozen=True)
class Evidence:
    stamp_ns: int
    receipt_ns: int
    localization_epoch: str
    frame: str
    child_frame: str
    pose: RigidPose
    linear: tuple  # all three body-frame components
    angular: tuple
    tf_stamp_ns: int
    tf_frame: str
    tf_child_frame: str
    tf_pose: RigidPose

    def __post_init__(self):
        object.__setattr__(self, 'linear', tuple(self.linear))
        object.__setattr__(self, 'angular', tuple(self.angular))


@dataclass(frozen=True)
class Reference:
    mission_id: str
    epoch: int
    localization_epoch: str
    stamp_ns: int
    frame: str
    origin: Pose2

    def to_odom(self, point):
        c, s = math.cos(self.origin.yaw), math.sin(self.origin.yaw)
        return Pose2(self.origin.x + c * point.x - s * point.y,
                     self.origin.y + s * point.x + c * point.y,
                     self.origin.yaw + point.yaw)

    def to_mission(self, point):
        dx, dy = point.x - self.origin.x, point.y - self.origin.y
        c, s = math.cos(self.origin.yaw), math.sin(self.origin.yaw)
        return Pose2(c * dx + s * dy, -s * dx + c * dy,
                     point.yaw - self.origin.yaw)


@dataclass(frozen=True)
class ReferencePath:
    reference: Reference
    mission_points: tuple
    odom_points: tuple


def normalized_quaternion(pose, config):
    finite(pose.position + pose.orientation)
    norm = math.hypot(*pose.orientation)
    if abs(norm - 1) > config.quaternion_norm_tolerance:
        raise ReferenceError("orientation is not normalized")
    return tuple(v / norm for v in pose.orientation)


def planar_pose(pose, config):
    x, y, z, w = normalized_quaternion(pose, config)
    # First column of the body-to-odom rotation: body +X projected onto XY.
    forward_x, forward_y = 1 - 2 * (y*y + z*z), 2 * (x*y + w*z)
    if math.hypot(forward_x, forward_y) < config.min_heading_projection:
        raise ReferenceError("initial forward direction has no valid horizontal projection")
    return Pose2(pose.position[0], pose.position[1], math.atan2(forward_y, forward_x))


def validate_evidence(e, config, ros_ns, monotonic_ns):
    for value in (e.stamp_ns, e.receipt_ns, e.tf_stamp_ns):
        positive_ns(value)
    if not isinstance(e.localization_epoch, str) or not e.localization_epoch.strip():
        raise ReferenceError("missing localization epoch")
    if (e.frame, e.child_frame, e.tf_frame, e.tf_child_frame) != (
            config.odom_frame, config.body_frame, config.odom_frame, config.body_frame):
        raise ReferenceError("odometry/TF frame mismatch")
    if e.tf_stamp_ns != e.stamp_ns:
        raise ReferenceError("TF must match the original odometry acquisition stamp")
    if not 0 <= ros_ns - e.stamp_ns <= round(config.max_pose_age_s * 1e9):
        raise ReferenceError("stale or future odometry")
    if not 0 <= monotonic_ns - e.receipt_ns <= round(config.max_receipt_age_s * 1e9):
        raise ReferenceError("stale or future monotonic receipt")
    if len(e.linear) != 3 or len(e.angular) != 3:
        raise ReferenceError("invalid twist dimensions")
    finite(e.linear + e.angular)
    q = normalized_quaternion(e.pose, config)
    tq = normalized_quaternion(e.tf_pose, config)
    if math.dist(e.pose.position, e.tf_pose.position) > config.tf_position_tolerance_m:
        raise ReferenceError("odometry/TF position mismatch")
    # Quaternion sign is irrelevant. Chord distance is stable near zero angle.
    chord = min(math.dist(q, tq), math.dist(q, tuple(-v for v in tq)))
    angle = 4 * math.asin(min(1, chord / 2))
    if angle > config.tf_angle_tolerance_rad:
        raise ReferenceError("odometry/TF orientation mismatch")
    return planar_pose(e.pose, config)


class ReferenceSession:
    """Explicit-start, immutable-origin lifetime. Never starts on construction.

    Pausing has no authority semantics. Fresh evidence must continue during pause.
    Repeated, regressing, invalid or missing evidence invalidates the reference;
    recovery can collect a new stationary window but cannot resurrect the old one.
    """

    def __init__(self, config):
        self.config = config
        self._epoch = 1
        self._reference = None
        self._sample = None
        self._pose = None
        self._stationary_since = None
        self._last_ros = None
        self._last_monotonic = None
        self._localization_epoch = None
        self.paused = False
        self.invalid_reason = "not explicitly started"

    def invalidate(self, reason):
        self._epoch += 1
        self._reference = None
        self._sample = None
        self._pose = None
        self._stationary_since = None
        self.paused = False
        self.invalid_reason = str(reason)

    def _clocks(self, ros_ns, monotonic_ns):
        positive_ns(ros_ns)
        positive_ns(monotonic_ns)
        previous = self._last_ros, self._last_monotonic
        self._last_ros, self._last_monotonic = ros_ns, monotonic_ns
        if ((previous[0] is not None and ros_ns < previous[0])
                or (previous[1] is not None and monotonic_ns < previous[1])):
            raise ReferenceError("clock rewind; explicit new reference required")

    def observe(self, evidence, *, ros_ns, monotonic_ns):
        try:
            self._clocks(ros_ns, monotonic_ns)
            pose = validate_evidence(evidence, self.config, ros_ns, monotonic_ns)
            if self._localization_epoch not in (None, evidence.localization_epoch):
                self._localization_epoch = evidence.localization_epoch
                raise ReferenceError("localization epoch changed")
            self._localization_epoch = evidence.localization_epoch
            previous = self._sample
            if previous is not None:
                if evidence.stamp_ns <= previous.stamp_ns or evidence.receipt_ns <= previous.receipt_ns:
                    raise ReferenceError("duplicate or regressing acquisition/receipt")
                if (ros_ns - previous.stamp_ns > round(self.config.max_pose_age_s * 1e9)
                        or monotonic_ns - previous.receipt_ns > round(self.config.max_receipt_age_s * 1e9)):
                    raise ReferenceError("evidence gap exceeded freshness budget")
            self._sample, self._pose = evidence, pose
            stationary = (math.hypot(*evidence.linear) <= self.config.stationary_linear_mps
                          and math.hypot(*evidence.angular) <= self.config.stationary_angular_radps)
            if not stationary:
                self._stationary_since = None
            elif self._stationary_since is None:
                self._stationary_since = evidence.stamp_ns, evidence.receipt_ns
        except (ValueError, TypeError, OverflowError) as exc:
            self.invalidate(str(exc))
            raise ReferenceError(str(exc)) from exc

    def check(self, *, ros_ns, monotonic_ns):
        """Check cached evidence even with a paused ROS clock or no new messages."""
        try:
            self._clocks(ros_ns, monotonic_ns)
            if self._sample is None:
                raise ReferenceError("no valid matched odometry/TF evidence")
            validate_evidence(self._sample, self.config, ros_ns, monotonic_ns)
        except (ValueError, TypeError, OverflowError) as exc:
            self.invalidate(str(exc))
            raise ReferenceError(str(exc)) from exc

    def start(self, mission_id, *, ros_ns, monotonic_ns):
        self.check(ros_ns=ros_ns, monotonic_ns=monotonic_ns)
        if self._reference is not None:
            raise ReferenceError("duplicate start cannot replace a valid origin")
        if not isinstance(mission_id, str) or not mission_id.strip():
            raise ReferenceError("mission ID must be nonempty")
        dwell = round(self.config.stationary_dwell_s * 1e9)
        if (self._stationary_since is None
                or self._sample.stamp_ns - self._stationary_since[0] < dwell
                or self._sample.receipt_ns - self._stationary_since[1] < dwell):
            raise ReferenceError("fresh advancing stationary dwell not satisfied")
        self._reference = Reference(mission_id, self._epoch, self._localization_epoch,
                                    self._sample.stamp_ns, self.config.odom_frame, self._pose)
        self.invalid_reason = ""
        return self._reference

    def current(self, *, ros_ns, monotonic_ns):
        self.check(ros_ns=ros_ns, monotonic_ns=monotonic_ns)
        if self._reference is None:
            raise ReferenceError("explicit new start required")
        return self._reference

    def pause(self, **clocks):
        self.current(**clocks)
        self.paused = True

    def resume(self, **clocks):
        reference = self.current(**clocks)
        if not self.paused:
            raise ReferenceError("reference is not paused")
        self.paused = False
        return reference

    def bind_path(self, mission_points, **clocks):
        reference = self.current(**clocks)
        points = tuple(mission_points)
        if not points or any(not isinstance(p, Pose2) for p in points):
            raise ReferenceError("path requires finite mission-frame Pose2 points")
        return ReferencePath(reference, points, tuple(reference.to_odom(p) for p in points))

    def validate_path(self, path, **clocks):
        if path.reference != self.current(**clocks):
            raise ReferenceError("path belongs to a different reference epoch")
