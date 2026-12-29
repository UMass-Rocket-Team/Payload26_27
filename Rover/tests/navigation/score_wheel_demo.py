"""Offline wheel-only functional and accuracy results. Requires stopped processes."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from score_lane_prototype import timing

MS = 1_000_000
SECOND = 1000*MS


def actions(stage):
    if stage.startswith('ready'):
        return []
    if stage in ('left', 'right'):
        return [('spin', 0)]
    if stage in ('lane1', 'lane2'):
        return [('follow_path', 0)]
    assert stage == 'route'
    return [('follow_path' if i%2 == 0 else 'spin', i//2) for i in range(9)]


def stationary(rows):
    return bool(rows) and all(math.hypot(*r['linear']) <= .01 and math.hypot(*r['angular']) <= .03
                              for r in rows)


def physics(folder):
    rows = np.loadtxt(folder/'physics.csv', delimiter=',', skiprows=1, usecols=range(9))
    times = np.rint(rows[:,0]*SECOND).astype(np.int64)
    assert np.all(np.isfinite(rows)) and np.all(np.diff(times)==MS)
    assert np.allclose(rows[:,1], .001) and np.allclose(np.linalg.norm(rows[:,5:9], axis=1), 1.)
    rot = Rotation.from_quat(rows[:,5:9])
    v = np.linalg.norm(np.diff(rows[:,2:5], axis=0), axis=1)*1000
    w = (rot[:-1].inv()*rot[1:]).magnitude()*1000
    return times, rows[:,2:4], np.unwrap(rot.as_euler('xyz')[:,2]), v, w


def score(folder, read, feedback_checks):
    def load(key):
        return read(folder/(key+'.json'))
    r = load('summary')
    stage = r['stage']
    result = dict(stage=stage, status='FAIL')
    if r['status'] != 'COLLECTED':
        result.update(reason=r.get('exception'), phase=r.get('phase'))
        return result
    checks = result['checks'] = {}
    checks['cleanup'] = all(c.get('returncode')==0 for c in load('cleanup'))
    poses, start, end = load('poses'), r['start'], r['end']
    result['coverage'] = feedback_checks(load('wheel'), load('received'), load('wire'),
                                         load('tf'), poses, start, end)
    times, xy, yaw, v, w = physics(folder)
    assert times[0] < start[0] < end[0] <= times[-1]
    streams = [load('selected'), load('downstream')]
    statuses = load('statuses')
    allowed = {'explicit source transition','explicit revoke','action terminal acknowledged'}
    faults = [s for s in statuses if start[1]<=s['wall']*SECOND<=end[1] and
              (s['rejected_timing'] or (not s['armed'] and s['reason'] not in allowed))]
    result['authority_faults'] = faults
    checks['authority'] = not faults and all(c['success'] for c in load('controls'))
    result['early_commands'] = timing(folder)
    checks['timing'] = all(c['valid'] for c in result['early_commands'])
    requests = load('requests')
    plan = actions(stage)
    checks['sequence'] = [(q['kind'],q['segment_index']) for q in requests] == [
        (kind, index) for action, index in plan for kind in (action, 'stop')]
    dwell = load('dwells')
    checks['stop_count'] = len(dwell) == len(plan)
    checks['output_coverage'] = True
    for stream in streams:
        stamps = [round(m['wall']*SECOND) for m in stream if start[1] <= m['wall']*SECOND <= end[1]]
        if not stamps or max(np.diff([start[1], *stamps, end[1]])) >= 250*MS:
            checks['output_coverage'] = False

    def rest(a, b):
        mask = (times[1:] >= a) & (times[1:] <= b)
        assert mask.any()
        linear, angular = float(v[mask].max()), float(w[mask].max())
        return dict(samples=int(mask.sum()), peak_mps=linear, peak_radps=angular,
                    passed=linear<=.01 and angular<=.03)

    def zero(a, b):
        for stream in streams:
            prior = [m for m in stream if m['stamp_ns']<=a]
            during = [m for m in stream if a < m['stamp_ns'] <= b]
            if not prior or not during or any(m['v'] or m['w'] for m in prior[-1:]+during):
                return False
        return True

    intervals = result['rest_intervals'] = []
    first = requests[0]['ros_ns'] if requests else end[0]
    intervals.append(rest(start[0], first))
    checks['disarmed'] = (zero(start[0], first) and stationary(
        [p for p in poses if start[0] <= p['ros_ns'] <= first]))
    if not plan:
        checks['observation'] = end[1]-start[1]>=6*SECOND and not any(s['armed'] for s in statuses)
        checks['physical_rest'] = intervals[0]['passed']
    else:
        results = load('actions')
        checks['actions'] = (r['phase']=='COMPLETE' and r['stopped'] and not results['cancellations']
            and [(a['token'],a['status'],a['error_code']) for a in results['results']]==[
                (i+1,4,0) for i in range(len(plan))])
        checks['bindings'] = all(any(s['armed'] and s['pending_action']==[i+1,str(i+1)] and
            s['source']==('track' if kind=='follow_path' else 'spin') for s in statuses)
            for i,(kind, _) in enumerate(plan))
        obs = r['observation']
        checks['observation'] = (end[1]-obs[1] >= 6*SECOND and
            stationary([p for p in poses if obs[0]+SECOND<=p['ros_ns']<=end[0]]) and
            not any(s['phase'] in ('FAULT','CANCELLING','CANCELLED') for s in load('states')))
        ref = int(np.searchsorted(times, r['reference']))
        assert times[ref] == r['reference']
        c, s = math.cos(yaw[ref]), math.sin(yaw[ref])
        actual = (xy-xy[ref]) @ np.array([[c,-s],[s,c]])
        heading = yaw-yaw[ref]
        measured = result['segments'] = []
        checks['stops'] = checks['movement'] = checks['zero'] = True
        for i, ((kind, index), stop, target) in enumerate(zip(plan, dwell, r['targets'], strict=True)):
            req, halt = requests[2*i:2*i+2]
            ack, begin, finish = [stop[k] for k in ('ack','start','end')]
            nxt = requests[2*i+2]['ros_ns'] if i+1<len(plan) else end[0]
            values = [p for p in poses if begin[0]<=p['ros_ns']<=finish[0]]
            limit = .015 if stage.startswith('lane') else .01
            if not (ack[0]>=halt['ros_ns'] and ack[1]>=round(halt['wall']*SECOND)
                    and all(begin[j]>ack[j] and finish[j]-begin[j]>=200*MS for j in (0,1))
                    and finish[1]-results['results'][i]['receipt_monotonic_ns']<=3*SECOND
                    and finish[0] <= nxt and len(values)>=2 and all(
                        math.hypot(*p['linear'])<=limit and math.hypot(*p['angular'])<=.03 for p in values)):
                checks['stops'] = False
            intervals.append(rest(begin[0], nxt))
            if not zero(begin[0], nxt):
                checks['zero'] = False
            a, b = np.searchsorted(times, [req['ros_ns'],finish[0]])
            motion = (times[1:]>=req['ros_ns']) & (times[1:]<=begin[0])
            moving = np.flatnonzero(motion & ((v>.01) | (w>.03)))
            displacement = float(np.linalg.norm(actual[b]-actual[a]))
            angle = float(heading[b]-heading[a])
            nonzero = [[m for m in stream if req['ros_ns']<=m['stamp_ns']<begin[0]
                        and (m['v'] or m['w'])] for stream in streams]
            if (not len(moving) or not all(nonzero) or
                    (kind=='spin' and (angle*req['angle_rad']<=0 or any(m['v'] for m in nonzero[0]))) or
                    (kind=='follow_path' and (displacement<.01 or not any(m['v']>0 for m in nonzero[0])))):
                checks['movement'] = False
            last = int(times[moving[-1]+1]) if len(moving) else None
            endpoint = float(np.linalg.norm(actual[b]-target[:2]))
            error = abs(math.remainder(heading[b]-target[2], math.tau))
            cross = None
            if kind=='follow_path':
                normal = [-math.sin(target[2]),math.cos(target[2])]
                cross = float(np.percentile(abs((actual[a:b+1]-target[:2])@normal),95))
            measured.append(dict(kind=kind, index=index, target=target, actual=[*actual[b],heading[b]],
                endpoint_m=endpoint, heading_error_deg=math.degrees(error), cross_track_p95_m=cross,
                displacement_m=displacement, turn_deg=math.degrees(angle), dwell_samples=len(values),
                dwell_s=(finish[0]-begin[0])/SECOND, stop_to_dwell_s=(begin[0]-halt['ros_ns'])/SECOND,
                last_motion_relative_to_stop_s=None if last is None else (last-halt['ros_ns'])/SECOND,
                drift_m=float(np.linalg.norm(actual[np.searchsorted(times,nxt)]-actual[b])),
                accuracy=bool(endpoint<=.1 and math.degrees(error)<=10 and (cross is None or cross<=.1))))
        checks['physical_rest'] = all(s['passed'] for s in intervals)
        result['accuracy'] = 'PASS' if all(m['accuracy'] for m in measured) else 'MISS'
        result['observation_s'] = (end[1]-obs[1])/SECOND
    if all(checks.values()):
        result['status'] = 'PASS'
    return result
