"""Serial real-server C action gate in isolated domain 218; no Gazebo/actuators."""

import os
from pathlib import Path

from tracking_fixture import run_validation


def test_stock_nav2_tracking_and_explicit_spin(tmp_path):
    output = Path(os.environ['NAVIGATION_C_OUTPUT']) if 'NAVIGATION_C_OUTPUT' in os.environ else tmp_path / 'tracking'
    summary = run_validation(output)
    assert summary['status'] == 'PASS'
    assert len(summary['scenarios']) == 7
