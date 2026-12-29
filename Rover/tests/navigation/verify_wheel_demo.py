"""Read-only recording verification and original route accuracy comparison."""
import argparse
import json
from pathlib import Path
import tempfile

import numpy as np

from audit_wheel_demo import audit
from run_wheel_demo import STAGES, check_graph, digest, feedback_checks, fingerprint, manifest, read
from score_authority_sim import score as native_score
from score_wheel_demo import physics, score


def outside_motion(folder, commands):
    """Also check planar motion from spawn through shutdown, including discovery."""
    times, xy, yaw, _, _ = physics(folder)
    idle = np.ones(len(times)-1, dtype=bool)
    for action in commands['actions']:
        idle &= (times[1:] < action['first_downstream']) | (times[1:] >= action['dwell_start'])
    # The body initially drops vertically onto the ground at spawn.
    v = np.linalg.norm(np.diff(xy, axis=0)[idle], axis=1) * 1000
    w = np.abs(np.diff(yaw)[idle]) * 1000
    assert v.max() <= .01 and w.max() <= .03
    return dict(samples=len(v), peak_mps=float(v.max()), peak_yaw_radps=float(w.max()))


def native_comparison(route):
    """Expose the wheel run's real completion state and origin to the original scorer."""
    report = read(route/'summary.json')
    assert report['phase'] == 'COMPLETE' and report['stopped']
    with tempfile.TemporaryDirectory() as tmp:
        dest = Path(tmp)
        for name in ['model.urdf', 'native_poses.json', 'selected.json', 'downstream.json',
                     'statuses.json', 'poses.json', 'states.json']:
            (dest/name).symlink_to(route/name)
        report['route'] = {'outcome': report['phase']}
        (dest/'summary.json').write_text(json.dumps(report))
        origin = {'stamp_ns': report['reference']}
        (dest/'route-origin.json').write_text(json.dumps(origin))
        return native_score(dest)


def verify(base):
    assert __debug__
    pins = manifest(base)
    key = fingerprint(pins)[:12]
    assert pins == read(base/f'sources-{key}/manifest.json')
    previous, partitions, idle = {}, set(), {}
    for stage in STAGES:
        folder = base/f'{stage}-{key}'
        assert read(folder/'manifest.json') == pins
        assert read(folder/'prerequisites.json') == previous
        check_graph(read(folder/'owners.json'))
        partitions.add(read(folder/'environment.json')['GZ_PARTITION'])
        result = score(folder, read, feedback_checks)
        assert result == read(folder/'score.json') and result['status'] == 'PASS'
        commands = audit(folder)
        assert commands == read(folder/'command-audit.json')
        idle[stage] = outside_motion(folder, commands)
        previous[stage] = digest(folder/'score.json')
    assert len(partitions) == len(STAGES)
    return dict(manifest=key, scores=previous, idle=idle, native=native_comparison(base/f'route-{key}'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path)
    print(json.dumps(verify(parser.parse_args().base.resolve()), indent=2))
