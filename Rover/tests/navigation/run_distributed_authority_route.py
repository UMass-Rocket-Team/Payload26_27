#!/usr/bin/env python3
"""Full D route with opt-in distributed contacts and original SegmentTracker.

Reuse PivotRig's profile/recording/inspection facilities, never PivotTracker.
No truth is consumed at runtime; use score_authority_sim.py after cleanup.
"""

import argparse
import hashlib
import json
from pathlib import Path
import shutil

from run_authority_pivot import PivotRig, ROOT
from run_authority_sim import offline_score
from rover_navigation.tracking import SegmentTracker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rig = PivotRig(args.output, False, False, distributed=True)
    # Augment the existing pre-start snapshot with this route entrypoint and
    # inherited fixtures/configuration. Preserve the exact route being scored.
    sources = rig.folder/'sources'
    manifest = json.loads((sources/'manifest.json').read_text())
    paths = [Path(__file__), ROOT/'tests/navigation/run_authority_sim.py',
             ROOT/'tests/navigation/investigate_authority_sim.py',
             ROOT/'tests/navigation/authority_fixture.py',
             ROOT/'tests/navigation/nav2_fixture_config.py',
             ROOT/'tests/navigation/score_authority_sim.py',
             ROOT/'config/navigation/lawnmower_fixture.yaml',
             ROOT/'src/rover_navigation/python/route.py',
             ROOT/'src/rover_navigation/python/route_config.py']
    for path in paths:
        relative = path.relative_to(ROOT)
        dest = sources/relative
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, dest)
        manifest[str(relative)] = hashlib.sha256(path.read_bytes()).hexdigest()
    (sources/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    report = dict(status='INCOMPLETE', distributed_drive=True,
                  lifecycle='original rclpy client',
                  profile='stock sensors; response off; synthetic free map; truth offline')
    try:
        rig.start(start_actions=True)
        assert not rig.call('status')['armed']
        rig.inspect()
        rig.until(rig.initial_ready, rig.config.settle_timeout_s)
        route = rig.prepare()
        assert type(rig.tracker) is SegmentTracker
        (rig.folder/'route-origin.json').write_text(json.dumps(dict(
            x=route.reference.origin.x, y=route.reference.origin.y,
            yaw=route.reference.origin.yaw, stamp_ns=route.reference.stamp_ns), indent=2)+'\n')
        rig.begin()
        rig.until(lambda: rig.tracker.phase in ('COMPLETE', 'FAULT'), 150)
        report['route'] = dict(outcome=rig.tracker.phase, reason=rig.tracker.reason,
                              stop_verified=rig.tracker.stop_verified,
                              actions=list(rig.port.results))
        report.update(status='PASS' if rig.tracker.phase == 'COMPLETE' and
                      rig.tracker.stop_verified else 'FAIL', final_ros_ns=rig.now_ns)
        rig.pump(.5)
        report['stop_verified_after_observation'] = rig.tracker.stop_verified
        report['authority_after'] = rig.call('status')
    except Exception as exc:
        report.update(status='FAIL', reason=str(exc), error_type=type(exc).__name__)
        if rig.tracker is not None:
            report['route'] = dict(outcome=rig.tracker.phase, reason=rig.tracker.reason,
                                  stop_verified=rig.tracker.stop_verified,
                                  actions=list(rig.port.results))
    finally:
        rig.close()
        if rig.native_poses:
            report['offline'] = offline_score(rig, [])
        (rig.folder/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    if report['status'] != 'PASS':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
