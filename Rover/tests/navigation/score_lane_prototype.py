#!/usr/bin/env python3
"""Additional offline checks for a full first-lane prototype recording."""
import argparse
import json
import math
from pathlib import Path

from analyze_rest_evidence import MS, read, physical_rates
from feedback_window import observation


def timing(folder):
    events = read(folder/'selector-timing.json')
    commands = read(folder/'commands.json')
    selected = read(folder/'selected.json')
    early = []
    for r in events:
        if r['event'] != 'receipt' or r['stamp_ns'] <= r['ros_ns']:
            continue
        receipt = r['receipt']
        history = [e for e in events if e.get('receipt') == receipt]
        releases = [e for e in history if e['event']=='release']
        held = [e for e in history if e['event']=='pending']
        item = dict(receipt=receipt, stamp_ns=r['stamp_ns'], source=r['source'],
                    lead_ns=r['stamp_ns']-r['ros_ns'], held=bool(held), released=bool(releases))
        if releases:
            release, = releases
            source, = [c for c in commands if c['source']=='track' and c['stamp_ns']==r['stamp_ns']]
            copies = [m for m in selected if all(m[k]==source[k] for k in ('frame','v','w','stamp_ns'))]
            item.update(delay_ns=release['decision_ns']-receipt,
                        confirmed=release['ros_ns'] >= release['stamp_ns'] == r['stamp_ns'],
                        unchanged=len(copies)==1 and bool(source['v'] or source['w']))
        item['valid'] = (len(held)==1 and held[0]['deadline']==receipt+2*MS
                         and item['source']=='track' and item['lead_ns'] in (MS,2*MS)
                         and item['released'] and item['confirmed'] and item['unchanged']
                         and 0 <= item['delay_ns'] < 2*MS)
        early.append(item)
    return early


def dwell_checks(folder, dwell):
    start, end = dwell['start'], dwell['end']
    samples = [r for r in read(folder/'stop_checks.json') if start[0]<=r['ros_ns']<=end[0]]
    poses = read(folder/'poses.json')
    inside = [p for p in poses if start[0]<=p['ros_ns']<=end[0]]
    evidence = [(r['ros_ns'],r['receipt_ns']) for r in samples]
    checks = {}
    details = dict(dwell=dwell, samples=samples, checks=checks)
    checks['dwell_clocks'] = all(start[k]>dwell['ack'][k] and end[k]-start[k]>=200*MS
                                 for k in (0,1))
    checks['complete_feedback'] = (len(samples)>=2 and evidence[0]==tuple(start)
        and evidence[-1]==tuple(end) and samples[-1]['phase']=='COMPLETE'
        and all(r['phase']=='STOPPING' for r in samples[:-1])
        and all(r['stationary_since']==start for r in samples)
        and all(0 < b[k]-a[k] <= 300*MS for a,b in zip(evidence,evidence[1:]) for k in (0,1))
        and evidence==[(p['ros_ns'],p['receipt_ns']) for p in inside]
        and all(math.hypot(*p['linear'])==r['linear_norm_mps']
                and math.hypot(*p['angular'])==r['angular_norm_radps'] for p,r in zip(inside,samples)))
    checks['estimated_dwell'] = bool(samples) and all(
        r['linear_norm_mps'] <= .015 and r['angular_norm_radps'] <= .03 for r in samples)
    details['same_dwell_meets_10mm_s'] = bool(samples) and all(
        r['linear_norm_mps'] <= .010 for r in samples)
    # Include every 1 ms step touching the dwell, including the leading endpoint.
    lo = start[0]//MS*MS
    hi = (end[0]+MS-1)//MS*MS
    rates = physical_rates(folder, lo-MS, hi)
    details['physical'] = dict(window=[lo,hi], samples=len(rates),
        peak_mps=max(v[0] for v in rates.values()), peak_radps=max(v[1] for v in rates.values()))
    checks['physical_rest'] = all(v<=.01 and w<=.03 for v,w in rates.values())
    for stream in ('selected','downstream'):
        messages = read(folder/(stream+'.json'))
        relevant = []
        covered = True
        for key, a, b in [('stamp_ns',start[0],end[0]), ('ros_ns',start[0],end[0]),
                          ('wall',start[1]*1e-9,end[1]*1e-9)]:
            prior = [m for m in messages if m[key] <= a]
            current = [m for m in messages if a < m[key] <= b]
            covered &= bool(prior and current and any(m[key]>=b for m in messages))
            relevant.extend(prior[-1:]+current)
        details[stream+'_commands'] = len(set(m['wall'] for m in relevant))
        checks[stream+'_zero'] = covered and all(m['v']==m['w']==0 for m in relevant)
    return details


def score(out):
    folder = out/'first-lane'
    summary = read(folder/'summary.json')
    scores = {k: read(out/(k+'-score.json')) for k in ('original','qualified')}
    checks = {}
    result = dict(status='FAIL', original_scores={k:v['status'] for k,v in scores.items()},
                  tracking=summary.get('tracking'), checks=checks)
    checks['both_full_scores'] = all(r['status']=='PASS' for r in scores.values())
    checks['original_inputs'] = all(r.get('input_fidelity',{}).get('status')=='PASS'
                                    for r in scores.values())
    checks['transport'] = (read(out/'first-lane-transport-validation.json')['status']=='PASS'
                           and scores['qualified'].get('bridge_audit')=='PASS')
    checks['collection'] = (summary['status']=='COLLECTED' and summary['candidate']
                            and summary['stage']=='lane' and summary['physical_target_in_initial_body']==[2.4,0,0])
    checks['cleanup'] = all(r.get('returncode')==0 for r in read(folder/'cleanup.json'))
    if not checks['collection']:
        # A failed lifecycle precondition can stop the run before an action
        # client exists. Keep the original failure even if actions.json is absent.
        result['reason'] = summary.get('reason', 'incomplete lane collection')
        return result
    requests = read(folder/'requests.json')
    actions = read(folder/'actions.json')
    tracking = summary.get('tracking',{})
    result['observation'] = observation(summary['phases'], read(folder/'poses.json'), read(folder/'states.json'))
    checks['successful_track'] = (result['observation']['valid']
        and tracking.get('phase')=='COMPLETE' and tracking.get('stopped')
        and [r['kind'] for r in requests]==['follow_path','stop']
        and requests[0]['timeout_s']==37 and len(actions['results'])==1 and not actions['cancellations']
        and actions['results'][0]['status']==4 and actions['results'][0]['error_code']==0
        and actions['results']==tracking['actions'])
    statuses = read(folder/'statuses.json')
    controls = read(folder/'controls.json')
    terminal = [s for s in statuses if s['reason']=='action terminal acknowledged'
                and not s['armed'] and s['pending_action'] is None]
    checks['authority'] = (bool(terminal) and any(s['armed'] and s['pending_action']==[1,'1']
        and s['source']=='track' for s in statuses)
        and all(c['success'] for c in controls) and not any(s.get('rejected_timing') for s in statuses))
    early = timing(folder)
    result['early_commands'] = early
    checks['waits'] = all(r['valid'] for r in early)
    dwell = summary.get('prototype_dwell')
    checks['dwell_present'] = bool(dwell)
    if dwell and checks['successful_track']:
        stop = requests[1]
        ack = dwell['ack']
        checks['stop_order'] = (ack[0]>=stop['ros_ns'] and ack[1]>=round(stop['wall']*1e9)
            and any(c['operation']=='revoke' and c['success']
                    and stop['wall']<=c['wall']<=ack[1]*1e-9 for c in controls)
            and dwell['end'][1]-actions['results'][0]['receipt_monotonic_ns'] <= 3_000_000_000)
        result['settling'] = dwell_checks(folder, dwell)
        checks['dwell'] = all(result['settling']['checks'].values())
    if all(checks.values()):
        result['status'] = 'PASS'
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    result = score(args.out)
    with (args.out/'prototype-score.json').open('x') as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(result['status'], result['checks'])
    if result['status'] != 'PASS':
        raise SystemExit(1)
