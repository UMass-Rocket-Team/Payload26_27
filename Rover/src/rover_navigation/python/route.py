"""Pure immutable lawnmower geometry. No execution state, timing or commands.

Each translational segment has one tangent heading and forward body travel.
Shared endpoints belong once to each adjacent segment. Heading transitions
describe required stopped pivots separately; never concatenate these paths
into one continuously driven corner or treat nominal turn angles as commands.
"""

from dataclasses import dataclass
import math

from .reference import Pose2, Reference, ReferencePath, wrap


class RouteError(ValueError):
    """Invalid or excessively large construction request."""


def _positive(value):
    try:
        if (not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(value) or value <= 0):
            raise RouteError("geometry/limit values must be finite positive numbers")
    except OverflowError as exc:
        raise RouteError("geometry/limit value is not representable") from exc


@dataclass(frozen=True)
class RouteParameters:
    lane_length_m: float
    lane_count: int
    lane_spacing_m: float
    lateral_direction: int
    sample_spacing_m: float

    def __post_init__(self):
        for value in (self.lane_length_m, self.lane_spacing_m, self.sample_spacing_m):
            _positive(value)
        if type(self.lane_count) is not int or self.lane_count <= 0:
            raise RouteError("lane_count must be a positive integer")
        if type(self.lateral_direction) is not int or self.lateral_direction not in (-1, 1):
            raise RouteError("lateral_direction must be integer +1 (left) or -1 (right)")


@dataclass(frozen=True)
class ConstructionLimits:
    max_lane_count: int
    max_segment_length_m: float
    max_centerline_extent_m: float
    max_translation_length_m: float
    max_samples: int

    def __post_init__(self):
        for value in (self.max_segment_length_m, self.max_centerline_extent_m,
                      self.max_translation_length_m):
            _positive(value)
        if type(self.max_lane_count) is not int or self.max_lane_count < 1:
            raise RouteError("max_lane_count must be a positive integer")
        if type(self.max_samples) is not int or self.max_samples < 2:
            raise RouteError("max_samples must be an integer >= 2")


@dataclass(frozen=True)
class Segment:
    segment_id: str
    index: int
    kind: str  # lane or connector
    start_lane_id: str
    end_lane_id: str
    start_lane_index: int
    end_lane_index: int
    longitudinal_sign: int  # mission X: +1/-1 lanes, 0 connectors; body travel always forward
    points: tuple[Pose2, ...]
    sample_s_m: tuple[float, ...]  # segment-local arc length
    route_start_s_m: float
    route_end_s_m: float
    length_m: float

    @property
    def travel_direction(self):
        return 'forward'

    @property
    def start_heading_rad(self):
        return self.points[0].yaw

    @property
    def end_heading_rad(self):
        return self.points[-1].yaw


@dataclass(frozen=True)
class HeadingTransition:
    transition_id: str
    before_segment_id: str
    after_segment_id: str
    position: tuple[float, float]
    before_heading_rad: float
    after_heading_rad: float

    @property
    def requires_stationary(self):
        return True

    @property
    def nominal_turn_rad(self):
        # Geometry only. C must compute the actual relative Spin from current odom.
        return wrap(self.after_heading_rad - self.before_heading_rad)


@dataclass(frozen=True)
class NominalRoute:
    route_id: str
    parameters: RouteParameters
    segments: tuple[Segment, ...]
    transitions: tuple[HeadingTransition, ...]
    lane_ids: tuple[str, ...]
    centerline_extent_m: float
    translation_length_m: float

    @property
    def frame(self):
        return 'mission'  # internal coordinates, not a ROS TF frame

    @property
    def sample_count(self):
        return sum(len(s.points) for s in self.segments)


@dataclass(frozen=True)
class BoundSegment:
    nominal: Segment
    path: ReferencePath

    @property
    def start_heading_rad(self):
        return self.path.odom_points[0].yaw

    @property
    def end_heading_rad(self):
        return self.path.odom_points[-1].yaw


@dataclass(frozen=True)
class BoundRoute:
    nominal: NominalRoute
    reference: Reference
    segments: tuple[BoundSegment, ...]
    transitions: tuple[HeadingTransition, ...]

    @property
    def frame(self):
        return self.reference.frame


def _intervals(length, spacing, max_samples):
    ratio = length / spacing
    if not math.isfinite(ratio) or ratio > max_samples - 1:
        raise RouteError("sample budget exceeded before construction")
    return max(1, math.ceil(ratio))


def generate_route(route_id, parameters, limits):
    """Build deterministic mission-frame geometry after a complete size preflight.

    Use ceil(length / spacing) evenly sized intervals, exact endpoints, and
    tangent yaw. This avoids an almost-duplicate endpoint at floating-point
    multiples. The requested spacing is an upper bound, not a timed cadence.
    """
    if not isinstance(route_id, str) or not route_id.strip():
        raise RouteError("route_id must be a nonempty string")
    if not isinstance(parameters, RouteParameters) or not isinstance(limits, ConstructionLimits):
        raise RouteError("validated route parameters and construction limits required")
    p = parameters
    if p.lane_count > limits.max_lane_count:
        raise RouteError("lane count exceeds construction limit")
    if max(p.lane_length_m, p.lane_spacing_m) > limits.max_segment_length_m:
        raise RouteError("segment length exceeds construction limit")
    width = (p.lane_count - 1) * p.lane_spacing_m
    nominal_length = p.lane_count*p.lane_length_m + (p.lane_count - 1)*p.lane_spacing_m
    if not math.isfinite(width) or width > limits.max_centerline_extent_m:
        raise RouteError("centerline extent exceeds construction limit")
    if not math.isfinite(nominal_length) or nominal_length > limits.max_translation_length_m:
        raise RouteError("translation length exceeds construction limit")
    lane_intervals = _intervals(p.lane_length_m, p.sample_spacing_m, limits.max_samples)
    connector_intervals = (_intervals(p.lane_spacing_m, p.sample_spacing_m, limits.max_samples)
                           if p.lane_count > 1 else 0)
    sample_count = (p.lane_count*(lane_intervals + 1)
                    + (p.lane_count - 1)*(connector_intervals + 1))
    if sample_count > limits.max_samples:
        raise RouteError("total sample budget exceeded before construction")

    lengths = tuple(p.lane_length_m if i % 2 == 0 else p.lane_spacing_m
                    for i in range(2*p.lane_count - 1))
    route_s = (0.0,) + tuple(math.fsum(lengths[:i+1]) for i in range(len(lengths)))
    if any(end <= start for start, end in zip(route_s, route_s[1:])):
        raise RouteError("segment arc lengths are not representable at this route scale")

    lane_ids = tuple(f'{route_id}/lane/{i:04d}' for i in range(p.lane_count))
    segments = []

    def add(kind, lane_from, lane_to, start, end, length, intervals, sign):
        dx, dy = end[0] - start[0], end[1] - start[1]
        yaw = math.atan2(dy, dx)
        # Assign endpoints directly, preserving exact connector continuity.
        xy = (start,) + tuple((start[0] + dx*(i/intervals), start[1] + dy*(i/intervals))
                              for i in range(1, intervals)) + (end,)
        points = tuple(Pose2(x, y, yaw) for x, y in xy)
        if any(a.x == b.x and a.y == b.y for a, b in zip(points, points[1:])):
            raise RouteError("sample spacing is not representable at this geometry scale")
        local_s = (0.0,) + tuple(length*(i/intervals) for i in range(1, intervals)) + (length,)
        index = len(segments)
        segments.append(Segment(f'{route_id}/segment/{index:04d}', index, kind,
                                lane_ids[lane_from], lane_ids[lane_to], lane_from, lane_to,
                                sign, points, local_s, route_s[index], route_s[index+1], length))

    for i in range(p.lane_count):
        y = p.lateral_direction*i*p.lane_spacing_m
        start_x, end_x = (0.0, p.lane_length_m) if i % 2 == 0 else (p.lane_length_m, 0.0)
        add('lane', i, i, (start_x, y), (end_x, y), p.lane_length_m,
            lane_intervals, 1 if i % 2 == 0 else -1)
        if i + 1 < p.lane_count:
            next_y = p.lateral_direction*(i + 1)*p.lane_spacing_m
            add('connector', i, i + 1, (end_x, y), (end_x, next_y),
                p.lane_spacing_m, connector_intervals, 0)
    transitions = tuple(
        HeadingTransition(f'{route_id}/transition/{i:04d}', before.segment_id, after.segment_id,
                          (before.points[-1].x, before.points[-1].y),
                          before.end_heading_rad, after.start_heading_rad)
        for i, (before, after) in enumerate(zip(segments, segments[1:])))
    return NominalRoute(route_id, p, tuple(segments), transitions, lane_ids, width, route_s[-1])


def bind_route(session, nominal, **clocks):
    """Apply A once per segment; retain nominal geometry and epoch metadata."""
    if not isinstance(nominal, NominalRoute):
        raise RouteError("only mission-frame NominalRoute can be bound; no second transform")
    reference = session.current(**clocks)
    segments = tuple(BoundSegment(s, session.bind_path(s.points, **clocks)) for s in nominal.segments)
    if any(a.x == b.x and a.y == b.y
           for segment in segments
           for a, b in zip(segment.path.odom_points, segment.path.odom_points[1:])):
        raise RouteError("bound segment spacing is not representable in odom")
    transitions = []
    for transition in nominal.transitions:
        before = reference.to_odom(Pose2(*transition.position, transition.before_heading_rad))
        after = reference.to_odom(Pose2(*transition.position, transition.after_heading_rad))
        transitions.append(HeadingTransition(transition.transition_id, transition.before_segment_id,
                                             transition.after_segment_id, (before.x, before.y),
                                             before.yaw, after.yaw))
    return BoundRoute(nominal, reference, segments, tuple(transitions))


def validate_bound_route(session, route, **clocks):
    if not isinstance(route, BoundRoute):
        raise RouteError("bound route required")
    for segment in route.segments:
        session.validate_path(segment.path, **clocks)
