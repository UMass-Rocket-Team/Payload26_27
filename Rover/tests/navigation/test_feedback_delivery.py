"""No ROS or wall sleeps required for timestamp alignment."""
import json

import pytest

from analyze_feedback_delivery import analyze


@pytest.mark.parametrize('case', ['normal', 'between', 'inside', 'duplicate', 'missing',
                                  'matches', 'partial_match', 'early_match'])
def test_timestamp_alignment(tmp_path, case):
    def save(name, rows):
        (tmp_path/(name+'.json')).write_text(json.dumps(rows))

    save('summary', dict(phases=[dict(ros_ns=1_000_000), dict(ros_ns=3_000_000)]))
    ticks = ['stamp,steady_ns,wall_ns']
    events, poses = [], []
    for i in range(1,4):
        offset = 10**10 if i == 3 and case == 'between' else 0
        steady = i*2_000_000
        ticks.append(f'{i/1000},{steady},{steady+offset}')
        if i == 2:
            continue
        stamp = i*1_000_000
        poses.append(dict(ros_ns=stamp, receipt_ns=steady+600_000))
        if case in ('matches','early_match') or (case=='partial_match' and i==1):
            events.append(dict(stamp=stamp, stream='match',
                               ready=steady+(500_000 if case=='early_match' else 800_000)))
        for stream, delay in [('estimator', 300_000), ('body', 400_000)]:
            events.append(dict(stamp=stamp, stream=stream, source=steady+offset+delay,
                               received=steady+offset+delay+1, callback=steady+500_000,
                               wall=steady+offset+500_000))
    if case == 'inside':
        events[-1]['wall'] += 10**10
    if case == 'duplicate':
        events.append(events[-1])
    if case == 'missing':
        events.pop()
    save('poses', poses)
    save('delivery', events)
    (tmp_path/'physics.csv').write_text('\n'.join(ticks))
    if case in ('normal', 'between', 'matches'):
        report = analyze(tmp_path)
        assert report['gaps']['publish']['max_ms'] == 4
        assert report['delays']['publish_pose']['max_ms'] == .3
        assert bool(report['jump_ticks']) == (case=='between')
        if case=='matches':
            assert report['delays']['pose_ready']['max_ms'] == .2
            assert report['delays']['previous_pose_ready']['max_ms'] == 4.2
    else:
        with pytest.raises(ValueError):
            analyze(tmp_path)
