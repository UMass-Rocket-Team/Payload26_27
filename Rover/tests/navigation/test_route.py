"""B gate: independent expected geometry, metadata and bounded construction."""

from dataclasses import FrozenInstanceError, replace
import math
import random

import pytest

import rover_navigation.route as geometry
from rover_navigation.reference import ReferenceError, wrap
from rover_navigation.route import (
    ConstructionLimits, RouteError, RouteParameters, bind_route, generate_route,
    validate_bound_route,
)
from rover_navigation.route_config import load_route_config


def assert_geometry(route):
    p = route.parameters
    assert len(route.segments) == 2*p.lane_count - 1
    assert len(route.transitions) == 2*(p.lane_count - 1)
    assert route.centerline_extent_m == (p.lane_count - 1)*p.lane_spacing_m
    expected_total = p.lane_count*p.lane_length_m + (p.lane_count - 1)*p.lane_spacing_m
    assert route.translation_length_m == pytest.approx(expected_total, abs=1e-12)
    measured_total = 0.0
    for index, segment in enumerate(route.segments):
        assert segment.index == index
        assert segment.kind == ('lane' if index % 2 == 0 else 'connector')
        assert segment.travel_direction == 'forward'
        assert segment.start_lane_index == index//2
        assert segment.end_lane_index == index//2 + index % 2
        assert segment.start_lane_id == route.lane_ids[segment.start_lane_index]
        assert segment.end_lane_id == route.lane_ids[segment.end_lane_index]
        assert segment.start_heading_rad == segment.end_heading_rad
        assert segment.sample_s_m[0] == 0
        assert segment.sample_s_m[-1] == segment.length_m
        assert segment.route_end_s_m - segment.route_start_s_m == pytest.approx(segment.length_m, abs=1e-12)
        assert len(segment.sample_s_m) == len(segment.points)
        xy = [(point.x, point.y) for point in segment.points]
        assert len(set(xy)) == len(xy)  # no rotation encoded by duplicate XY
        for i, (a, b) in enumerate(zip(segment.points, segment.points[1:])):
            delta = math.hypot(b.x - a.x, b.y - a.y)
            assert 0 < delta <= p.sample_spacing_m + 1e-12
            assert segment.sample_s_m[i+1] > segment.sample_s_m[i]
            assert segment.sample_s_m[i+1] - segment.sample_s_m[i] == pytest.approx(delta, abs=1e-12)
            # Forward translation even when mission X is decreasing.
            assert (b.x - a.x)*math.cos(a.yaw) + (b.y - a.y)*math.sin(a.yaw) > 0
            assert a.yaw == b.yaw
            measured_total += delta
        if index:
            before = route.segments[index - 1]
            assert (before.points[-1].x, before.points[-1].y) == xy[0]
            assert before.route_end_s_m == segment.route_start_s_m
            assert abs(wrap(segment.start_heading_rad - before.end_heading_rad)) == pytest.approx(math.pi/2)
    assert measured_total == pytest.approx(expected_total, abs=1e-11)
    assert route.segments[0].route_start_s_m == 0
    assert route.segments[-1].route_end_s_m == route.translation_length_m


def test_approved_fixture_exact_endpoints_metadata_and_pivots(route_config):
    route = generate_route('fixture', route_config.parameters, route_config.limits)
    assert_geometry(route)
    assert route.frame == 'mission'
    assert route.centerline_extent_m == 1.6
    assert route.translation_length_m == 8.8
    assert route.sample_count == 181
    assert [len(s.points) for s in route.segments] == [49, 17, 49, 17, 49]
    expected = [((0., 0.), (2.4, 0.)), ((2.4, 0.), (2.4, 0.8)),
                ((2.4, 0.8), (0., 0.8)), ((0., 0.8), (0., 1.6)),
                ((0., 1.6), (2.4, 1.6))]
    for segment, (start, end) in zip(route.segments, expected):
        assert (segment.points[0].x, segment.points[0].y) == start
        assert (segment.points[-1].x, segment.points[-1].y) == end
    assert [s.longitudinal_sign for s in route.segments] == [1, 0, -1, 0, 1]
    assert [s.start_heading_rad for s in route.segments] == [0, math.pi/2, -math.pi, math.pi/2, 0]
    assert [t.nominal_turn_rad for t in route.transitions] == pytest.approx(
        [math.pi/2, math.pi/2, -math.pi/2, -math.pi/2])
    for transition, before, after in zip(route.transitions, route.segments, route.segments[1:]):
        assert transition.requires_stationary
        assert transition.before_segment_id == before.segment_id
        assert transition.after_segment_id == after.segment_id
        assert transition.position == (before.points[-1].x, before.points[-1].y)
        assert transition.before_heading_rad == before.end_heading_rad
        assert transition.after_heading_rad == after.start_heading_rad


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('lanes', [1, 2, 3, 6])
def test_alternating_lanes_and_left_right_shifts(route_config, direction, lanes):
    p = replace(route_config.parameters, lateral_direction=direction, lane_count=lanes)
    route = generate_route('mirror', p, route_config.limits)
    assert_geometry(route)
    for i, segment in enumerate(route.segments[::2]):
        assert all(point.y == direction*i*p.lane_spacing_m for point in segment.points)
        assert segment.points[0].x == (0 if i % 2 == 0 else p.lane_length_m)
        assert segment.points[-1].x == (p.lane_length_m if i % 2 == 0 else 0)
    for segment in route.segments[1::2]:
        assert segment.start_heading_rad == direction*math.pi/2


@pytest.mark.parametrize('length,spacing,step', [(0.023, 0.017, 0.05), (0.23, 0.13, 0.05),
                                                (0.28, 0.11, 0.01), (1.0, 0.7, 0.3)])
def test_short_nondivisible_and_floating_multiple_sampling(route_config, length, spacing, step):
    p = replace(route_config.parameters, lane_length_m=length, lane_spacing_m=spacing, sample_spacing_m=step)
    route = generate_route('sampling', p, route_config.limits)
    assert_geometry(route)
    for segment in route.segments:
        assert len(segment.points) == math.ceil(segment.length_m/step) + 1
        assert segment.sample_s_m[-1] == segment.length_m


def test_single_lane_has_no_connector_or_unused_connector_sample_budget(route_config):
    p = replace(route_config.parameters, lane_count=1, lane_length_m=1e-9,
                lane_spacing_m=99.0, sample_spacing_m=1e-9)
    route = generate_route('single', p, replace(route_config.limits, max_samples=2))
    assert_geometry(route)
    assert len(route.segments) == 1
    assert route.transitions == ()
    assert route.centerline_extent_m == 0
    assert route.sample_count == 2


def test_stable_unique_ids_and_nested_immutability(route_config):
    route = generate_route('identity', route_config.parameters, route_config.limits)
    again = generate_route('identity', route_config.parameters, route_config.limits)
    assert again == route
    assert len({s.segment_id for s in route.segments}) == len(route.segments)
    assert len(set(route.lane_ids)) == route.parameters.lane_count
    assert len({t.transition_id for t in route.transitions}) == len(route.transitions)
    other = generate_route('other', route_config.parameters, route_config.limits)
    assert not set(route.lane_ids).intersection(other.lane_ids)
    with pytest.raises(FrozenInstanceError):
        route.translation_length_m = 0
    with pytest.raises(FrozenInstanceError):
        route.segments[0].points = ()
    with pytest.raises(FrozenInstanceError):
        route.segments[0].points[0].yaw = 1
    with pytest.raises(TypeError):
        route.segments[0] = route.segments[1]


@pytest.mark.parametrize('field,value', [
    ('lane_length_m', 0), ('lane_length_m', -1), ('lane_length_m', float('inf')),
    ('lane_length_m', float('nan')), ('lane_length_m', True), ('lane_length_m', '2.4'),
    ('lane_spacing_m', 0), ('lane_spacing_m', float('-inf')),
    ('sample_spacing_m', 0), ('sample_spacing_m', -0.05), ('sample_spacing_m', float('nan')),
    ('lane_count', 0), ('lane_count', -1), ('lane_count', 1.5), ('lane_count', 3.0),
    ('lane_count', True), ('lateral_direction', 0), ('lateral_direction', 2),
    ('lateral_direction', 1.0), ('lateral_direction', True),
])
def test_invalid_parameters(route_config, field, value):
    with pytest.raises(RouteError):
        replace(route_config.parameters, **{field: value})


@pytest.mark.parametrize('field,value', [('max_lane_count', 0), ('max_lane_count', 1.0),
                                       ('max_samples', 1), ('max_samples', True),
                                       ('max_segment_length_m', float('inf')),
                                       ('max_centerline_extent_m', -1),
                                       ('max_translation_length_m', 0)])
def test_invalid_limits(route_config, field, value):
    with pytest.raises(RouteError):
        replace(route_config.limits, **{field: value})


@pytest.mark.parametrize('change', [dict(lane_count=101), dict(lane_count=10**100),
                                   dict(lane_length_m=100.01), dict(lane_spacing_m=100.01),
                                   dict(lane_count=3, lane_spacing_m=50.01),
                                   dict(lane_count=100, lane_length_m=11),
                                   dict(sample_spacing_m=1e-300),
                                   dict(sample_spacing_m=5e-324)])
def test_bounds_fail_before_sampling(route_config, monkeypatch, change):
    p = replace(route_config.parameters, **change)
    def forbidden(*args, **kwargs):
        pytest.fail('must reject the construction request before allocating poses')
    monkeypatch.setattr(geometry, 'Pose2', forbidden)
    with pytest.raises(RouteError):
        generate_route('oversize', p, route_config.limits)


def test_total_sample_budget_and_exact_limit_boundaries(route_config, monkeypatch):
    p = route_config.parameters
    with monkeypatch.context() as patch:
        patch.setattr(geometry, 'Pose2', lambda *args: pytest.fail('allocation before sample-budget rejection'))
        with pytest.raises(RouteError, match='total sample budget'):
            generate_route('oversize', p, replace(route_config.limits, max_samples=180))
    route = generate_route('boundary', p, ConstructionLimits(3, 2.4, 1.6, 8.8, 181))
    assert route.sample_count == 181
    assert_geometry(route)


@pytest.mark.parametrize('change', [dict(lane_length_m=1e-300), dict(lane_spacing_m=1e-300)])
def test_unrepresentable_route_arc_lengths_fail_before_sampling(route_config, monkeypatch, change):
    p = replace(route_config.parameters, **change)
    monkeypatch.setattr(geometry, 'Pose2', lambda *args: pytest.fail('allocation before precision rejection'))
    with pytest.raises(RouteError, match='arc lengths are not representable'):
        generate_route('unrepresentable', p, route_config.limits)


@pytest.mark.parametrize('route_id', ['', ' ', None, 1])
def test_invalid_route_id(route_config, route_id):
    with pytest.raises(RouteError):
        generate_route(route_id, route_config.parameters, route_config.limits)


@pytest.mark.parametrize('text', [
    '[]', '{}', 'geometry: {}', 'geometry: []\nconstruction_limits: {}',
    'geometry: {}\nconstruction_limits: {}',
    'geometry: {}\nconstruction_limits: {}\nextra: 1', 'geometry: [',
])
def test_strict_config_loading(tmp_path, text):
    path = tmp_path / 'route.yaml'
    path.write_text(text)
    with pytest.raises(RouteError):
        load_route_config(path)


@pytest.mark.parametrize('x,y,yaw', [(0, 0, 0), (4, -2, math.pi/2),
                                   (-5, 7, -math.pi/2), (1.2, -3.4, 3.12)])
@pytest.mark.parametrize('direction', [-1, 1])
def test_transform_once_and_bound_heading_transitions(route_config, make_session, x, y, yaw, direction):
    p = replace(route_config.parameters, lateral_direction=direction)
    route = generate_route('deployment', p, route_config.limits)
    session, ref, clocks = make_session(x, y, yaw)
    bound = bind_route(session, route, **clocks)
    assert bound.nominal is route
    assert bound.reference is ref
    assert bound.frame == 'odom'
    c, s = math.cos(yaw), math.sin(yaw)
    for segment, bound_segment in zip(route.segments, bound.segments):
        assert bound_segment.nominal is segment
        assert bound_segment.path.mission_points == segment.points
        for mission, odom in zip(segment.points, bound_segment.path.odom_points):
            assert odom.x == pytest.approx(x + c*mission.x - s*mission.y, abs=1e-12)
            assert odom.y == pytest.approx(y + s*mission.x + c*mission.y, abs=1e-12)
            assert abs(wrap(odom.yaw - yaw - mission.yaw)) < 1e-12
        assert bound_segment.start_heading_rad == bound_segment.path.odom_points[0].yaw
    for pivot, before, after in zip(bound.transitions, bound.segments, bound.segments[1:]):
        endpoint = before.path.odom_points[-1]
        assert pivot.position == (endpoint.x, endpoint.y)
        assert pivot.before_heading_rad == before.end_heading_rad
        assert pivot.after_heading_rad == after.start_heading_rad
        assert abs(pivot.nominal_turn_rad) == pytest.approx(math.pi/2)
    validate_bound_route(session, bound, **clocks)
    with pytest.raises(RouteError, match='no second transform'):
        bind_route(session, bound, **clocks)
    session.pause(**clocks)
    assert session.resume(**clocks) is ref
    assert bind_route(session, route, **clocks) == bound
    session.invalidate('test reset')
    with pytest.raises(ReferenceError):
        validate_bound_route(session, bound, **clocks)
    assert bound.nominal is route  # retained for evidence, never silently regenerated


def test_no_route_binding_without_explicit_reference(route_config, make_session):
    route = generate_route('requires-start', route_config.parameters, route_config.limits)
    session, _, clocks = make_session(0, 0, 0)
    session.invalidate('not authorized reference')
    with pytest.raises(ReferenceError):
        bind_route(session, route, **clocks)


def test_bound_path_rejects_collapsed_samples_at_extreme_odom_scale(route_config, make_session):
    route = generate_route('large-origin', route_config.parameters, route_config.limits)
    session, _, clocks = make_session(1e20, 1e20, 0)
    with pytest.raises(RouteError, match='not representable in odom'):
        bind_route(session, route, **clocks)


def test_seeded_geometry_matrix(route_config):
    rng = random.Random(221227)
    for index in range(200):
        p = RouteParameters(rng.uniform(0.01, 4), rng.randint(1, 8), rng.uniform(0.03, 1.2),
                            rng.choice((-1, 1)), rng.uniform(0.03, 0.2))
        assert_geometry(generate_route(f'matrix-{index}', p, route_config.limits))
