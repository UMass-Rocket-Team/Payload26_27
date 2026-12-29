"""Offline Gazebo demonstration review. Never changes a score or starts a drive."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys

from prepare_lane_prototype import NAV, REPAIR, read, save, sha
from score_lane_prototype import score


def functional_result(prototype, reports):
    """Separate the post-stop estimate from actual motion, using the whole window."""
    checks = prototype['checks']
    required = {'original_inputs', 'transport', 'collection', 'cleanup', 'successful_track',
                'authority', 'waits', 'dwell_present', 'stop_order', 'dwell'}
    if set(checks) != required | {'both_full_scores'} or not all(checks[k] for k in required):
        return 'FAIL'
    if len(reports) != 2 or reports[0]['status'] != reports[1]['status']:
        return 'FAIL'
    for r in reports:
        physical = r['offline_physical_late_stop']
        estimate = r['full_predefined_late_stop']
        if not (r['input_fidelity']['status'] == 'PASS'
                and r['offline_physical_objectives']['status'] == 'PASS'
                and physical['samples'] > 200 and physical['linear_max_mps'] <= .010
                and physical['angular_max_radps'] <= .03 and estimate['samples'] > 2
                and estimate['angular_max_radps'] <= .03 and estimate['linear_max_mps'] <= .015):
            return 'FAIL'
        failed = estimate['linear_max_mps'] > .010
        expected = 'FAIL' if failed else 'PASS'
        if r['status'] != expected or prototype['status'] != expected or checks['both_full_scores'] == failed:
            return 'FAIL'
    return 'COMPLETE_WITH_ESTIMATE_LIMITATION' if failed else 'COMPLETE'


def review(folder):
    subprocess.run([sys.executable, '-B', str(REPAIR/'verify-recording.py'), str(folder)], check=True)
    prototype = score(folder)
    assert prototype == read(folder/'prototype-score.json')
    reports = [read(folder/(name+'-score.json')) for name in ('original', 'qualified')]
    result = functional_result(prototype, reports)
    return dict(outcome=result, original_scores=prototype['original_scores'],
                prototype=prototype['status'], late_estimate=reports[0].get('full_predefined_late_stop'),
                review_sha256=sha(Path(__file__)))


def prepare_confirmation(first, result):
    # Separate from strict lane2. Permit only one explicit simulation comparison
    # after a successful action and stop with an estimate-only offline failure.
    assert first.parent == NAV and first.name.startswith('d-prototype-') and first.name.endswith('-lane1')
    assert result['outcome'] == 'COMPLETE_WITH_ESTIMATE_LIMITATION'
    base = first.name.removesuffix('-lane1')
    assert not (NAV/(base+'-lane2')).exists()
    out = NAV/(base+'-functional-confirmation')
    protocol = read(first/'protocol.json')
    assert protocol['maximum_attempts'] == 1 and protocol['attempts'] == ['first-lane']
    out.mkdir()
    (out/'COLCON_IGNORE').touch()
    for script in ('preflight.py', 'run-once.py', 'audit_lane.py', 'export-scores.py'):
        shutil.copyfile(first/script, out/script)
    subprocess.run([sys.executable, '-B', str(out/'preflight.py')], check=True)
    original, current = (read(d/'preflight.json') for d in (first, out))
    command = original['command']
    command[command.index('--output')+1] = str(out/'first-lane')
    assert original == current
    protocol.update(scope='One functional confirmation, first lane only. No retry or turns.',
                    first_review=result, result_sha256=sha(out/'preflight.json'))
    save(out/'protocol.json', protocol)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--prepare-confirmation', action='store_true')
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError('Verification requires assertions')
    folder = args.folder.resolve()
    result = review(folder)
    print(result)
    if args.prepare_confirmation:
        prepare_confirmation(folder, result)
    if result['outcome'] == 'FAIL':
        raise SystemExit(1)
