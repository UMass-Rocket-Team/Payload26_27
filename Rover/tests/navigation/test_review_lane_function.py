"""The functional comparison can isolate only the offline late speed error."""
from copy import deepcopy

import pytest

from review_lane_function import functional_result


@pytest.fixture
def lane():
    checks = dict(original_inputs=True, transport=True, collection=True, cleanup=True,
                  successful_track=True, authority=True, waits=True, dwell_present=True,
                  stop_order=True, dwell=True, both_full_scores=False)
    report = dict(status='FAIL', input_fidelity=dict(status='PASS'),
                  offline_physical_objectives=dict(status='PASS'),
                  offline_physical_late_stop=dict(samples=250, linear_max_mps=0., angular_max_radps=0.),
                  full_predefined_late_stop=dict(samples=10, linear_max_mps=.01013, angular_max_radps=.001))
    return dict(status='FAIL', checks=checks), [report, deepcopy(report)]


def test_estimate_only(lane):
    prototype, reports = lane
    assert functional_result(*lane) == 'COMPLETE_WITH_ESTIMATE_LIMITATION'
    for report in reports:
        report['status'] = 'PASS'
        report['full_predefined_late_stop']['linear_max_mps'] = .010
    prototype['checks']['both_full_scores'] = True
    prototype['status'] = 'PASS'
    assert functional_result(*lane) == 'COMPLETE'


@pytest.mark.parametrize('key', ['authority', 'waits', 'successful_track', 'transport', 'collection',
                                 'cleanup', 'dwell_present', 'dwell', 'original_inputs', 'stop_order'])
def test_required_checks(lane, key):
    lane[0]['checks'][key] = False
    assert functional_result(*lane) == 'FAIL'


@pytest.mark.parametrize('key, field, value', [
    ('offline_physical_objectives', 'status', 'FAIL'),
    ('input_fidelity', 'status', 'FAIL'),
    ('offline_physical_late_stop', 'linear_max_mps', .01001),
    ('offline_physical_late_stop', 'angular_max_radps', .03001),
    ('offline_physical_late_stop', 'samples', 200),
    ('full_predefined_late_stop', 'linear_max_mps', .01501),
    ('full_predefined_late_stop', 'angular_max_radps', .03001),
    ('full_predefined_late_stop', 'samples', 2),
])
def test_both_reports_required(lane, key, field, value):
    lane[1][1][key][field] = value
    assert functional_result(*lane) == 'FAIL'
