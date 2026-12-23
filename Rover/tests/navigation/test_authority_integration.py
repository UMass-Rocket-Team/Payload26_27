"""Serial D process gate in C's reserved domain 218; no concurrent C/D rig."""

import os
from pathlib import Path

from authority_fixture import command_validation, action_validation, handover_validation


def test_selector_gateway_and_acknowledged_handovers(tmp_path):
    output = Path(os.environ['NAVIGATION_D_OUTPUT']) if 'NAVIGATION_D_OUTPUT' in os.environ else tmp_path/'authority'
    output.mkdir(parents=True, exist_ok=False)
    assert command_validation(output/'commands')['status'] == 'PASS'
    assert action_validation(output/'actions')['status'] == 'PASS'
    assert handover_validation(output/'handovers')['status'] == 'PASS'
