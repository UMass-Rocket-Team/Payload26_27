#!/usr/bin/env python3
"""Offline first-latch input-stage audit; never a stationary or motion scorer."""
import argparse
import csv
import json
from pathlib import Path

from analyze_clock_delivery import records, stats


def analyze(folder):
    summary = json.loads((folder/'summary.json').read_text())
    scheduling = list(csv.DictReader((folder/'scheduling.csv').open()))
    failures = [r for r in scheduling if r['event']=='failure']
    phases = {p['name']:p for p in summary['phases']}
    cutoff = (int(failures[0]['end_ns']) if failures else
              phases.get('diagnostic_end',{}).get('receipt_ns',summary.get('failure_receipt_ns')))
    assert cutoff is not None
    fidelity = list(csv.DictReader((folder/'imu-fidelity.csv').open()))
    rows = [r for r in fidelity if int(r['processing_ns'])<=cutoff]
    def event(name):
        return [r for r in rows if r['event']==name]
    streams = {n:json.loads((folder/(n+'.json')).read_text()) for n in
               ('native_clouds','cloud_manifest','native_imu','imu','native_clocks','ros_clocks')}
    streams.update(estimator_scan_receive=event('scan_receive'),
                   estimator_imu_receive=event('receive'))
    def neighboring(start,end):
        result = {}
        for name,values in streams.items():
            selected = [r for r in values if start<=int(r['receipt_ns'])<=end]
            result[name] = dict(count=len(selected),first=selected[:1],last=selected[-1:])
        return result
    publications = {}
    traces = {}
    for stem in ('clock','imu-publish','lidar-publish'):
        trace = records(folder/(stem+'-trace.bin'))
        traces[stem] = trace
        pairs = {}
        for r in trace:
            key = r['stamp_ns'],r['stage']
            assert key not in pairs, 'duplicate acquisition/stage'
            pairs[key] = r
        spans,unmatched = [],[]
        for r in trace:
            if r['stage']!=2 or r['steady_ns']>cutoff:
                continue
            end = pairs.get((r['stamp_ns'],3))
            if not end:
                unmatched.append(r)
                continue
            spans.append(dict(before=r,after=end,wall_ns=end['steady_ns']-r['steady_ns'],
                              cpu_ns=end['cpu_ns']-r['cpu_ns'],returns_after_latch_or_cutoff=end['steady_ns']>cutoff))
        spans.sort(key=lambda r:r['wall_ns'],reverse=True)
        sample_path = folder/(stem+'-thread-samples.jsonl')
        samples = [json.loads(l) for l in sample_path.read_text().splitlines()] if sample_path.exists() else []
        for span in spans[:5]:
            start,end=span['before']['steady_ns'],span['after']['steady_ns']
            span['observers_full_span'] = neighboring(start,end)
            span['observers_before_cutoff'] = neighboring(start,min(end,cutoff))
            during = [s for s in samples if start<=s['sample_start_ns']<=end]
            span['thread_samples'] = dict(count=len(during),states=sorted({s.get('state','') for s in during}),
                                         wait_channels=sorted({s.get('wchan','') for s in during}),
                                         first=during[:1],last=during[-1:])
        publications[stem] = dict(wall=stats([r['wall_ns'] for r in spans]),
            cpu=stats([r['cpu_ns'] for r in spans]),longest=spans[:5],unmatched_before_cutoff=unmatched,
            returns_after_cutoff_count=sum(r['returns_after_latch_or_cutoff'] for r in spans),
            complete_record_count=len(trace))
    stages = {}
    for name,values in streams.items():
        before=[r for r in values if int(r['receipt_ns'])<=cutoff]
        gap_pairs=sorted(zip(before,before[1:]),key=lambda pair:int(pair[1]['receipt_ns'])-int(pair[0]['receipt_ns']),reverse=True)
        stages[name]=dict(count_before_cutoff=len(before),first=before[:1],last=before[-3:],
            longest_receipt_gaps=[dict(before=a,after=b,gap_ns=int(b['receipt_ns'])-int(a['receipt_ns'])) for a,b in gap_pairs[:3]])
    scans = event('scan_receive')
    callbacks = event('scan_callback')
    last_stamp = int(scans[-1]['stamp_ns']) if scans else 0
    candidate_stamps = sorted({r['stamp_ns'] for r in streams['native_clouds'] if r['receipt_ns']<=cutoff and r['stamp_ns']>=last_stamp}
        | {r['stamp_ns'] for r in traces['lidar-publish'] if r['steady_ns']<=cutoff and r['stamp_ns']>=last_stamp})
    alignment=[]
    for stamp in candidate_stamps:
        item=dict(stamp_ns=stamp)
        for name in ('native_clouds','cloud_manifest','estimator_scan_receive'):
            item[name]=[r for r in streams[name] if int(r['stamp_ns'])==stamp]
            item[name+'_before_cutoff']=[r for r in item[name] if int(r['receipt_ns'])<=cutoff]
        item['lidar_publication']=[r for r in traces['lidar-publish'] if r['stamp_ns']==stamp]
        alignment.append(item)
    receipts,imu_callbacks=event('receive'),event('callback')
    received=[int(r['stamp_ns']) for r in receipts]
    forwarded=[int(r['stamp_ns']) for r in imu_callbacks]
    return dict(scope='diagnostic; whole recordings retained; not qualification',summary=summary,
        first_failure=failures[:1],analysis_cutoff_ns=cutoff,
        cutoff_reason='first estimator latch' if failures else 'collection end or collector error',
        publications=publications,observer_stages=stages,last_scan_receipt=scans[-1:] if scans else [],
        last_scan_callback=callbacks[-1:] if callbacks else [],last_integrated=event('integrated')[-3:],
        subsequent_scan_alignment=alignment,
        filter_progress=dict(intake_max_recorded=max((int(r['queue']) for r in receipts+imu_callbacks),default=0),
            filter_max_recorded=max((int(r['queue']) for r in event('filter_buffer')),default=0),
            filter_high_water_events=event('filter_buffer')[-15:],
            admitted_imu_receipts=len(received),forwarded_imu_callbacks=len(forwarded),
            callback_is_receipt_prefix=received[:len(forwarded)]==forwarded,
            receipt_non_1ms_steps=[dict(before=a,after=b) for a,b in zip(received,received[1:]) if b-a!=1000000],
            callback_wall_age=stats([int(r['processing_ns'])-int(r['receipt_ns']) for r in imu_callbacks])),
        scheduling_near_latch=[r for r in scheduling if cutoff-500000000<=int(r['end_ns'])<=cutoff],
        final_400ms_observers=neighboring(cutoff-400000000,cutoff))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    result=analyze(args.folder)
    with args.output.open('x') as f:
        json.dump(result,f,indent=2)
        f.write('\n')
    print(json.dumps(dict(status=result['summary']['status'],failure=result['first_failure'],
                         cutoff=result['analysis_cutoff_ns'],
                         maximum_publish_ms={k:v['wall'].get('maximum_ns',0)/1e6 for k,v in result['publications'].items()},
                         filter_progress=result['filter_progress']),indent=2))
