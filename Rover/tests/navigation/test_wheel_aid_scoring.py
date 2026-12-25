"""A passing receipt window must not authorize a candidate with no wheel aid."""
import copy
import csv
import json

from score_wheel_aid_gate import geometry_qualification, stationary_qualification, score

BEGIN, END = 1000000000, 6400000000


def evidence():
    events, fits = [], []
    for stamp in range(BEGIN+300000000, END+1, 300000000):
        events.extend([dict(event='registration', stamp_ns=stamp, reason='valid', kind=0),
                       dict(event='update', stamp_ns=stamp, reason='qualified rest', kind=2)])
        fits.append(dict(begin_ns=stamp-300000000, end_ns=stamp,
                         receipt_begin_ns=10000000000+stamp-300000000,
                         receipt_end_ns=10000000000+stamp, points=554, matches=230,
                         condition=.01, rms=0, sigma_m=.0001, valid=1))
    return events, fits


def test_complete_static_evidence_passes():
    events, fits = evidence()
    assert geometry_qualification(events, fits, BEGIN, END)['status'] == 'PASS'


def test_input_or_registration_alone_cannot_qualify_geometry():
    events, fits = evidence()
    assert geometry_qualification([], [], BEGIN, END)['status'] == 'FAIL'
    assert geometry_qualification([e for e in events if e['event']=='registration'], fits, BEGIN, END)['status'] == 'FAIL'
    assert geometry_qualification(events, [], BEGIN, END)['status'] == 'FAIL'


def test_cannot_crop_a_few_passing_pairs_or_skip_a_rejected_pair():
    events, fits = evidence()
    assert geometry_qualification(events[:6], fits[:3], BEGIN, END)['status'] == 'FAIL'
    events[8]['reason']='unavailable'
    assert geometry_qualification(events, fits, BEGIN, END)['status'] == 'FAIL'


def test_coverage_uncertainty_and_filter_rejection_are_enforced():
    events, fits = evidence()
    for field, value in [('matches',193),('condition',1e-6),('rms',.02),('sigma_m',.001),('valid',0)]:
        invalid=copy.deepcopy(fits);invalid[3][field]=value
        assert geometry_qualification(events, invalid, BEGIN, END)['status']=='FAIL'
    events[7]['reason']='filter correction rejected'
    assert geometry_qualification(events, fits, BEGIN, END)['status']=='FAIL'


def test_canonical_stop_requires_full_window_and_full_velocity_norm():
    samples=[dict(stamp_ns=t,linear=[0,0,0],angular=[0,0,0]) for t in range(BEGIN,END+1,100000000)]
    assert stationary_qualification(samples,BEGIN,END)['status']=='PASS'
    assert stationary_qualification(samples[:5],BEGIN,END)['status']=='FAIL'
    samples[20]['linear']=[0,.02,0]
    assert stationary_qualification(samples,BEGIN,END)['status']=='FAIL'


def test_actual_score_rejects_input_only_pass(tmp_path):
    (tmp_path/'summary.json').write_text(json.dumps(dict(status='COLLECTED',stage='fidelity',candidate=True,
        phases=[dict(name='validation_start',ros_ns=BEGIN),dict(name='validation_end',ros_ns=END)])))
    (tmp_path/'gate-manifest.json').write_text(json.dumps({'estimator_binary':'synthetic-unit-fixture'}))
    native=[dict(stamp_ns=t) for t in range(BEGIN,END+1,1000000)]
    (tmp_path/'native_imu.json').write_text(json.dumps(native))
    fields=['event','stamp_ns','receipt_ns','processing_ns','ros_ns','queue','state_time','dt']
    with (tmp_path/'imu-fidelity.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
        writer.writerow(dict(event='admission',stamp_ns=BEGIN,receipt_ns=10000000000+BEGIN,
                             processing_ns=10000000000+BEGIN,ros_ns=BEGIN,queue=0,state_time=0,dt=0))
        for item in native:
            t=item['stamp_ns']
            for event in ('receive','callback'):
                writer.writerow(dict(event=event,stamp_ns=t,receipt_ns=10000000000+t,
                    processing_ns=10000000000+t,ros_ns=t,queue=0,state_time=0,dt=0))
            if t>BEGIN:
                writer.writerow(dict(event='integrated',stamp_ns=t-1000000,receipt_ns=0,
                    processing_ns=10000000000+t,ros_ns=t,queue=0,state_time=t*1e-9,dt=.001))
    (tmp_path/'simulation.log').write_text('')
    (tmp_path/'wheel-aid.csv').write_text('event,stamp_ns,reason,kind\n')
    samples=[dict(stamp_ns=t,linear=[0,0,0],angular=[0,0,0]) for t in range(BEGIN,END+1,100000000)]
    (tmp_path/'canonical_odometry.json').write_text(json.dumps(samples))
    result=score(tmp_path)
    assert result['input_fidelity']['status']=='PASS'
    assert result['geometry_qualification']['status']=='FAIL'
    assert result['status']=='FAIL'
