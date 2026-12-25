#!/usr/bin/env python3
"""Offline, failure-aligned stage audit. Does not score navigation acceptance."""
import argparse
import csv
import json
from pathlib import Path
import struct

RECORD = struct.Struct('<5Q')


def records(path):
    result = []
    for seq, stage, stamp, steady, cpu in RECORD.iter_unpack(path.read_bytes()):
        if not seq:
            break
        assert seq == len(result)+1 and stage in (1, 2, 3), 'invalid or truncated journal'
        result.append(dict(sequence=seq, stage=stage, stamp_ns=stamp, steady_ns=steady, cpu_ns=cpu))
    assert len(result) < 1000000, 'journal capacity exhausted'
    return result


def stats(values):
    values = sorted(values)
    return dict(count=len(values), maximum_ns=values[-1],
                p99_ns=values[min(len(values)-1, int(len(values)*.99))]) if values else dict(count=0)


def analyze(folder):
    trace = records(folder/'clock-trace.bin')
    collection = json.loads((folder/'summary.json').read_text())
    with (folder/'scheduling.csv').open() as source:
        failures = [row for row in csv.DictReader(source) if row['event'] == 'failure']
    failure_ns = int(failures[0]['end_ns']) if failures else None
    phases = {p['name']:p for p in collection['phases']}
    cutoff = failure_ns or collection.get('failure_receipt_ns') or phases.get('diagnostic_end',{}).get('receipt_ns')
    selected = [r for r in trace if cutoff is None or r['steady_ns'] <= cutoff]
    stages = {stage:[r for r in selected if r['stage'] == stage] for stage in (1, 2, 3)}
    pairs = {}
    for r in trace:
        # Native clock is monotonic within a trial. Reject duplicate stages.
        key = r['stamp_ns'], r['stage']
        assert key not in pairs, f'duplicate trace acquisition/stage {key}'
        pairs[key] = r
    timings = {}
    for label, begin, end in [('entry_to_pre',1,2),('publish',2,3)]:
        durations, cpu = [], []
        for r in selected:
            finish = pairs.get((r['stamp_ns'],end))
            if r['stage'] == begin and finish:
                durations.append(finish['steady_ns']-r['steady_ns'])
                cpu.append(finish['cpu_ns']-r['cpu_ns'])
        timings[label] = dict(wall=stats(durations), cpu=stats(cpu))
    streams = {}
    raw_streams = {}
    for name in ('native_clocks','ros_clocks','native_imu','imu'):
        values = json.loads((folder/(name+'.json')).read_text())
        raw_streams[name] = values
        before = [v for v in values if cutoff is None or v['receipt_ns'] <= cutoff]
        streams[name] = dict(count_before_failure=len(before), last_before=before[-4:],
            maximum_receipt_gap_ns=max((b['receipt_ns']-a['receipt_ns'] for a,b in zip(before,before[1:])),default=0))
    stage_summary = {str(k):dict(count=len(v), last_before=v[-4:],
        maximum_receipt_gap_ns=max((b['steady_ns']-a['steady_ns'] for a,b in zip(v,v[1:])),default=0))
        for k,v in stages.items()}
    in_flight = []
    if failure_ns:
        for r in stages[2]:
            finish = pairs.get((r['stamp_ns'],3))
            if not finish or finish['steady_ns'] > failure_ns:
                in_flight.append(dict(before=r, after=finish, minimum_blocked_at_failure_ns=failure_ns-r['steady_ns']))
    longest = sorted((r for r in selected if r['stage']==2 and (r['stamp_ns'],3) in pairs),
                     key=lambda r:pairs[(r['stamp_ns'],3)]['steady_ns']-r['steady_ns'],reverse=True)[:5]
    publication_spans = []
    for begin in longest:
        end = pairs[(begin['stamp_ns'],3)]
        observers = {}
        for name, values in raw_streams.items():
            during = [v for v in values if begin['steady_ns']<=v['receipt_ns']<=end['steady_ns']]
            observers[name] = dict(count=len(during),first=during[:1],last=during[-1:])
        publication_spans.append(dict(before=begin,after=end,
            wall_ns=end['steady_ns']-begin['steady_ns'],cpu_ns=end['cpu_ns']-begin['cpu_ns'],
            return_after_analysis_cutoff=cutoff is not None and end['steady_ns']>cutoff,observers=observers))
    return dict(scope='diagnostic only; complete trial and failures retained',
        collection=collection, failure=failures[:1], analysis_end_ns=cutoff,
        timing_scope='spans begun before first latch, collection error or diagnostic end; later returns identified explicitly; no cutoff available for early collector-error records',
        failure_ns=failure_ns, total_trace_records=len(trace), stages=stage_summary,
        timings=timings, publications_in_flight_at_failure=in_flight, longest_publications=publication_spans,streams=streams)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.folder)
    with args.output.open('x') as dest:
        dest.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('streams','stages','longest_publications')},indent=2))
