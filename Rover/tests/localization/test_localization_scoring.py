"""G3 metric controls using synthetic motion, never third-party filter internals."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from score_localization import observed_fresh_fraction, receipt_statistics, relative_pose_error


def pose_rows(times, positions, rotations=None):
    if rotations is None:
        rotations = np.tile([0, 0, 0, 1], (len(times), 1))
    return np.column_stack([times, positions, rotations])


def test_relative_error_cancels_world_frame_and_retains_motion_scale_error():
    times = np.array([1e9, 2e9, 3e9])
    positions = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]])
    truth = pose_rows(times, positions)
    frame = Rotation.from_euler("xyz", [.3, -.2, .7])
    offset = np.array([2, -1, 3])
    orientations = np.tile(frame.inv().as_quat(), (3, 1))
    estimate = pose_rows(times, frame.inv().apply(positions-offset), orientations)
    exact = relative_pose_error(estimate, truth)
    assert exact["paired_count"] == 2
    assert exact["translation_rmse_m"] < 1e-12
    scaled = pose_rows(times, frame.inv().apply(1.2*positions-offset), orientations)
    assert relative_pose_error(scaled, truth)["translation_rmse_m"] == pytest.approx(.2)


def test_relative_error_reports_unsupported_pairs_without_crossing_large_gaps():
    estimate = pose_rows([1e9, 1.01e9, 2.05e9], np.zeros((3, 3)))
    truth = pose_rows([1e9, 1.5e9, 2.05e9], np.zeros((3, 3)))
    result = relative_pose_error(estimate, truth)
    assert result["paired_count"] == 0
    assert result["unsupported_count"] == result["candidate_pairs"] == 2
    assert result["translation_rmse_m"] is None


def test_delayed_output_cannot_count_as_known_before_its_wall_receipt():
    clocks = [[1e9, 10], [2e9, 11], [3e9, 12], [4e9, 13]]
    receipts = [[1e9, 11.5, 2e9], [3.8e9, 12.8, 4e9]]
    result = observed_fresh_fraction(clocks, receipts, 1e9)
    assert result["fraction"] == .25
    assert result["missing_observations"] == 2
    assert result["stale_observations"] == 1


def test_clock_age_proxy_keeps_negative_values_visible():
    result = receipt_statistics([[2e9, 10, 1.9e9], [3e9, 11, 3.1e9]])
    age = result["latest_received_clock_minus_stamp_s"]
    assert age["negative_count"] == 1
    assert age["minimum"] == pytest.approx(-.1)
    assert age["maximum"] == pytest.approx(.1)
    assert result["max_wall_receipt_gap_s"] == 1


def test_freshness_preserves_existing_absolute_clock_and_wall_age_contract():
    ahead = observed_fresh_fraction([[1e9, 10]], [[1.01e9, 9.9, .99e9]], 1e9)
    assert ahead["fraction"] == 1
    assert ahead["ahead_of_received_clock"] == 1
    # A fresh-looking acquisition stamp cannot hide a wall-time delivery pause.
    paused = observed_fresh_fraction([[1e9, 10]], [[1e9, 9, 1e9]], 1e9)
    assert paused["fraction"] == 0
    assert paused["stale_observations"] == 1
