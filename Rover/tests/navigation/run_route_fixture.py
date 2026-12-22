#!/usr/bin/env python3
"""Deterministic Component B geometry and reference-binding evidence, no ROS."""

import argparse
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path
import platform
import random
import sys

import yaml

from rover_navigation.reference import Evidence, ReferenceConfig, ReferenceError, ReferenceSession, RigidPose, wrap
from rover_navigation.route import RouteParameters, bind_route, generate_route, validate_bound_route
from rover_navigation.route_config import load_route_config


def start(config, x, y, yaw):
    session = ReferenceSession(config)
    pose = RigidPose((x, y, 0.0), (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2)))
    for t in (20_000_000_000, 20_100_000_000, 20_200_000_000):
        sample = Evidence(t, t, 'fixture-localization', 'odom', 'base_link', pose,
                          (0., 0., 0.), (0., 0., 0.), t, 'odom', 'base_link', pose)
        session.observe(sample, ros_ns=t, monotonic_ns=t)
    session.start('route-fixture-mission', ros_ns=t, monotonic_ns=t)
    return session, dict(ros_ns=t, monotonic_ns=t)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='new directory only')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parents[2]
    fixture_path = root / 'config/navigation/lawnmower_fixture.yaml'
    reference_path = root / 'config/navigation/reference.yaml'
    config = load_route_config(fixture_path)
    reference_config = ReferenceConfig(**yaml.safe_load(reference_path.read_text()))
    rng = random.Random(221227)
    rows, approved = [], []
    maxima = dict(transform_error_m=0., heading_error_rad=0., translation_length_error_m=0.,
                  arc_length_error_m=0., spacing_excess_m=0., continuity_error_m=0.)
    rejected, forward, endpoints, metadata = 0, True, True, True
    for index in range(202):
        if index < 2:
            p = replace(config.parameters, lateral_direction=1 if index == 0 else -1)
            x, y, yaw = 4.0, -2.0, 0.7
        else:
            p = RouteParameters(rng.uniform(0.01, 4), rng.randint(1, 8), rng.uniform(0.03, 1.2),
                                rng.choice((-1, 1)), rng.uniform(0.03, 0.2))
            x, y, yaw = rng.uniform(-20, 20), rng.uniform(-20, 20), rng.uniform(-math.pi, math.pi)
        nominal = generate_route(f'fixture-{index:04d}', p, config.limits)
        session, clocks = start(reference_config, x, y, yaw)
        bound = bind_route(session, nominal, **clocks)
        c, s = math.cos(yaw), math.sin(yaw)
        expected_length = p.lane_count*p.lane_length_m + (p.lane_count - 1)*p.lane_spacing_m
        maxima['translation_length_error_m'] = max(maxima['translation_length_error_m'],
                                                    abs(nominal.translation_length_m - expected_length))
        metadata &= len(nominal.segments) == 2*p.lane_count - 1
        metadata &= len(nominal.transitions) == 2*(p.lane_count - 1)
        for segment, transformed in zip(nominal.segments, bound.segments):
            i = segment.start_lane_index
            lane_y = p.lateral_direction*i*p.lane_spacing_m
            x0, x1 = (0., p.lane_length_m) if i % 2 == 0 else (p.lane_length_m, 0.)
            if segment.kind == 'lane':
                expected_start, expected_end = (x0, lane_y), (x1, lane_y)
            else:
                expected_start = (x1, lane_y)
                expected_end = (x1, p.lateral_direction*(i + 1)*p.lane_spacing_m)
            endpoints &= (segment.points[0].x, segment.points[0].y) == expected_start
            endpoints &= (segment.points[-1].x, segment.points[-1].y) == expected_end
            for point, odom in zip(segment.points, transformed.path.odom_points):
                error = math.hypot(odom.x - (x + c*point.x - s*point.y),
                                   odom.y - (y + s*point.x + c*point.y))
                maxima['transform_error_m'] = max(maxima['transform_error_m'], error)
                maxima['heading_error_rad'] = max(maxima['heading_error_rad'], abs(wrap(odom.yaw - yaw - point.yaw)))
            for j, (a, b) in enumerate(zip(segment.points, segment.points[1:])):
                delta = math.hypot(b.x - a.x, b.y - a.y)
                maxima['arc_length_error_m'] = max(maxima['arc_length_error_m'],
                                                   abs(delta - (segment.sample_s_m[j+1] - segment.sample_s_m[j])))
                maxima['spacing_excess_m'] = max(maxima['spacing_excess_m'], delta - p.sample_spacing_m)
                forward &= (b.x - a.x)*math.cos(a.yaw) + (b.y - a.y)*math.sin(a.yaw) > 0
        for before, after in zip(bound.segments, bound.segments[1:]):
            a, b = before.path.odom_points[-1], after.path.odom_points[0]
            maxima['continuity_error_m'] = max(maxima['continuity_error_m'], math.hypot(a.x - b.x, a.y - b.y))
        if index < 2:
            name = 'approved-left' if index == 0 else 'approved-right'
            (args.output / f'{name}.json').write_text(json.dumps(asdict(bound), indent=2) + '\n')
            approved.append(dict(name=name, segments=len(nominal.segments), samples=nominal.sample_count,
                                 pivots=len(nominal.transitions), translation_length_m=nominal.translation_length_m,
                                 centerline_extent_m=nominal.centerline_extent_m))
        rows.append(dict(index=index, parameters=asdict(p), origin=dict(x=x, y=y, yaw=yaw),
                         segments=len(nominal.segments), samples=nominal.sample_count,
                         translation_length_m=nominal.translation_length_m))
        session.invalidate('fixture reset')
        try:
            validate_bound_route(session, bound, **clocks)
        except ReferenceError:
            rejected += 1
    status = 'PASS' if (all(v < 1e-12 for v in maxima.values()) and rejected == 202
                        and forward and endpoints and metadata) else 'FAIL'
    sources = sorted((root / 'src/rover_navigation/python').glob('*.py'))
    sources += sorted((root / 'tests/navigation').glob('*.py')) + [fixture_path, reference_path]
    summary = dict(status=status, evidence_class='synthetic geometry only; no physical motion',
                   seed=221227, randomized_cases=200, approved_fixtures=approved, max_errors=maxima,
                   invalidated_routes_rejected=rejected, all_travel_forward=forward,
                   all_endpoints_exact=endpoints, all_segment_transition_counts_match=metadata,
                   configuration=asdict(config), reference_config=asdict(reference_config),
                   python=sys.version, architecture=platform.machine(), command=sys.argv,
                   source_sha256={str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    (args.output / 'cases.json').write_text(json.dumps(rows, indent=2) + '\n')
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items() if k not in ('source_sha256', 'configuration', 'reference_config')}, indent=2))
    return 0 if status == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
