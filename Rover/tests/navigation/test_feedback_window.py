import gc
import pytest

from feedback_window import observation, defer_full_collection


@pytest.mark.parametrize('case', ['complete', 'short', 'gap', 'late_fault', 'aborted', 'empty',
                                  'transform_late', 'missing'])
def test_post_stop(case):
    phases = [dict(name='validation_start'), dict(name='zero_request', monotonic_ns=100),
              dict(name='validation_end', monotonic_ns=6_000_000_100 - int(case=='short'))]
    poses = [dict(receipt_ns=i*100_000_000+100, ready_ns=i*100_000_000+100) for i in range(61)]
    if case == 'transform_late':
        del poses[1:3]
        poses[1]['ready_ns'] += 1
    if case == 'missing':
        del poses[1]['ready_ns']
    states = [dict(phase='COMPLETE', stop_verified=True)]
    if case == 'gap':
        del poses[24:27]
    if case == 'late_fault':
        states.append(dict(phase='FAULT', stop_verified=False))
    if case == 'aborted':
        phases.pop()
    if case == 'empty':
        poses.clear()
    assert observation(phases, poses, states)['valid'] == (case=='complete')


def test_restore_thresholds_after_fault():
    saved = gc.get_threshold()
    with pytest.raises(RuntimeError):
        with defer_full_collection():
            assert gc.get_threshold() == (*saved[:2], 2**31-1)
            raise RuntimeError('fault')
    assert gc.get_threshold() == saved
