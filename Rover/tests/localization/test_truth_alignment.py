"""Offline G1 numerical controls; no ROS/Gazebo or estimator internals."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

spec = importlib.util.spec_from_file_location(
    "truth_probe", Path(__file__).with_name("verify_localization_truth.py"))
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


def rows(times, positions=None, rotations=None):
    n = len(times)
    if positions is None:
        positions = np.zeros((n, 3))
    if rotations is None:
        rotations = np.tile([0, 0, 0, 1], (n, 1))
    return np.column_stack([times, positions, rotations]).astype(float)


def test_interpolation_rejects_gaps_and_extrapolation_but_accepts_exact_endpoints():
    data = rows([1e9, 1.02e9, 1.1e9], [[0, 0, 0], [2, 0, 0], [10, 0, 0]])
    valid, positions, _ = probe.interpolate(data, [.99e9, 1e9, 1.01e9, 1.02e9, 1.05e9, 1.1e9, 1.11e9], 20e6)
    assert valid.tolist() == [False, True, True, True, False, True, False]
    np.testing.assert_allclose(positions[:, 0], [0, 1, 2, 10])


def test_slerp_preserves_full_attitude_and_takes_short_path_across_yaw_wrap():
    rotations = Rotation.from_euler("z", [170, -170], degrees=True).as_quat()
    _, _, middle = probe.interpolate(rows([1e9, 1.02e9], rotations=rotations), [1.01e9], 20e6)
    np.testing.assert_allclose(middle.apply([1, 0, 0]), [[-1, 0, 0]], atol=1e-12)
    rotations = Rotation.from_euler("xyz", [[20, 30, 0], [20, 30, 0]], degrees=True).as_quat()
    _, _, tilted = probe.interpolate(rows([1e9, 1.02e9], rotations=rotations), [1.01e9], 20e6)
    np.testing.assert_allclose(tilted.as_matrix(), Rotation.from_quat(rotations[:1]).as_matrix(), atol=1e-12)


def test_ambiguous_duplicate_is_removed_entirely_and_sign_flip_is_not_ambiguous():
    data = rows([1e9, 1.01e9, 1.01e9, 1.02e9, 1.02e9, 1.03e9])
    data[2, 1] = .1
    data[4, 4:] *= -1
    clean, report = probe.clean_poses(data)
    assert clean[:, 0].tolist() == [1e9, 1.02e9, 1.03e9]
    assert report["ambiguous_stamp_count"] == 1
    assert report["repeated_stamp_count"] == 2


@pytest.mark.parametrize("invalid", ["regression", "nan", "quaternion"])
def test_invalid_truth_is_rejected(invalid):
    data = rows([1e9, 1.01e9, 1.02e9])
    if invalid == "regression":
        data[-1, 0] = .99e9
    if invalid == "nan":
        data[1, 2] = np.nan
    if invalid == "quaternion":
        data[1, 4:] = 0
    with pytest.raises(AssertionError):
        probe.clean_poses(data)


def test_initial_rigid_alignment_removes_mounting_frame_but_retains_later_drift():
    times = np.arange(6)*10e6+1e9
    p = np.column_stack([np.arange(6)*.1, np.arange(6)*.02, np.arange(6)*.03])
    q = Rotation.from_euler("xyz", np.column_stack([np.arange(6)*.02, np.arange(6)*.03, np.arange(6)*.1]))
    frame = Rotation.from_euler("xyz", [.3, -.2, .7])
    offset = np.array([2, -1, 3])
    estimate = rows(times, frame.inv().apply(p-offset), (frame.inv()*q).as_quat())
    truth = rows(times, p, q.as_quat())
    exact = probe.compare(estimate, truth, times[0], 20e6)
    assert exact["position_max_m"] < 1e-12
    assert exact["orientation_max_rad"] < 1e-12
    # A final metre of error cannot be fitted away by the initial transform.
    estimate[-1, 1:4] += frame.inv().apply([1, 0, 0])
    drift = probe.compare(estimate, truth, times[0], 20e6)
    assert drift["position_final_m"] == pytest.approx(1)
    np.testing.assert_allclose(drift["alignment_translation_m"], exact["alignment_translation_m"], atol=1e-12)


def test_coverage_reports_pre_alignment_and_unsupported_samples_separately():
    truth = rows([1e9, 1.01e9, 1.02e9])
    estimate = rows([.99e9, 1e9, 1.01e9, 1.02e9, 1.03e9])
    report = probe.compare(estimate, truth, 1.01e9, 20e6)
    assert report["before_alignment_count"] == 2
    assert report["unsupported_truth_count"] == 1
    assert report["whole_capture_unsupported_truth_count"] == 2
    assert report["paired_count"] == 2
    assert report["paired_fraction"] == .4
