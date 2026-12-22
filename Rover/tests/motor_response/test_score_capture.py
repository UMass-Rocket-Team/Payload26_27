"""Check integration boundaries and an acquisition-aliasing counterexample."""
import numpy as np
import pytest
from score_capture import impulse, spacing


def test_constant_vector_impulse_with_interpolated_boundaries():
    t = np.arange(11)*.1
    a = np.tile([2., -3., 4.], (len(t), 1))
    np.testing.assert_allclose(impulse(t, a, .025, .925), [1.8, -2.7, 3.6], atol=1e-14)


def test_missing_boundary_is_rejected_instead_of_cropping():
    with pytest.raises(AssertionError, match='boundary coverage'):
        impulse(np.array([.01, .02, .03]), np.zeros((3, 3)), 0., .03)


def test_instantaneous_phase_can_miss_complete_physics_impulse():
    ticks = np.arange(1001); t = ticks*.001
    a = np.zeros((1001, 3)); a[ticks%10 == 1, 0] = 10.
    np.testing.assert_allclose(impulse(t, a, 0., 1.)[0], 1., atol=1e-13)
    phase_zero = ticks%10 == 0
    assert impulse(t[phase_zero], a[phase_zero], 0., 1.)[0] == 0.


def test_spacing_reports_gaps_and_duplicate_stamps():
    result = spacing(np.array([0, 1_000_000, 1_000_000, 4_000_000]), 1_000_000)
    assert result['duplicate_or_regressing'] == 1
    assert result['unexpected_intervals'] == 2
