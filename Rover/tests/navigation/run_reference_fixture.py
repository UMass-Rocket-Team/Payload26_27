#!/usr/bin/env python3
"""Emit deterministic, non-actuating Component A geometry and epoch evidence."""

import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import platform
import random
import sys

import yaml

from rover_navigation.reference import (
    Evidence, Pose2, ReferenceConfig, ReferenceError, ReferenceSession, RigidPose,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='new directory only')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parents[2]
    config_path = root / 'config/navigation/reference.yaml'
    config = ReferenceConfig(**yaml.safe_load(config_path.read_text()))
    rng = random.Random(221226)
    cases, max_xy, max_yaw = [], 0.0, 0.0
    for i in range(200):
        x, y, yaw = rng.uniform(-20, 20), rng.uniform(-20, 20), rng.uniform(-math.pi, math.pi)
        pose = RigidPose((x, y, 0.0), (0.0, 0.0, math.sin(yaw/2), math.cos(yaw/2)))
        session = ReferenceSession(config)
        for t in (10_000_000_000, 10_100_000_000, 10_200_000_000):
            evidence = Evidence(t, t, 'fixture-localization', 'odom', 'base_link', pose,
                                (0., 0., 0.), (0., 0., 0.), t, 'odom', 'base_link', pose)
            session.observe(evidence, ros_ns=t, monotonic_ns=t)
        ref = session.start(f'fixture-{i}', ros_ns=t, monotonic_ns=t)
        mission = Pose2(rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(-math.pi, math.pi))
        path = session.bind_path([mission], ros_ns=t, monotonic_ns=t)
        point = path.odom_points[0]
        back = ref.to_mission(point)
        max_xy = max(max_xy, math.hypot(back.x - mission.x, back.y - mission.y))
        max_yaw = max(max_yaw, abs(math.atan2(math.sin(back.yaw - mission.yaw),
                                             math.cos(back.yaw - mission.yaw))))
        session.invalidate('fixture reset notification')
        rejected = False
        try:
            session.validate_path(path, ros_ns=t, monotonic_ns=t)
        except ReferenceError:
            rejected = True
        cases.append(dict(reference=asdict(ref), mission=asdict(mission), odom=asdict(point),
                          roundtrip=asdict(back), invalidated_path_rejected=rejected))
    status = 'PASS' if max_xy < 1e-12 and max_yaw < 1e-12 and all(
        c['invalidated_path_rejected'] for c in cases) else 'FAIL'
    sources = sorted((root / 'src/rover_navigation').rglob('*.py'))
    sources += sorted((root / 'tests/navigation').glob('*.py')) + [config_path]
    summary = dict(status=status, evidence_class='deterministic geometry, not physical motion',
                   seed=221226, cases=len(cases), max_xy_roundtrip_error_m=max_xy,
                   max_yaw_roundtrip_error_rad=max_yaw, invalidated_paths_rejected=sum(
                       c['invalidated_path_rejected'] for c in cases),
                   python=sys.version, architecture=platform.machine(), configuration=asdict(config),
                   source_sha256={str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                                  for p in sources}, command=sys.argv)
    (args.output / 'cases.json').write_text(json.dumps(cases, indent=2) + '\n')
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items() if k not in ('source_sha256', 'configuration')}, indent=2))
    return 0 if status == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
