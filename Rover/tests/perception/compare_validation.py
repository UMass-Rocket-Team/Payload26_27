#!/usr/bin/env python3
"""Review a matched baseline/integrated F pilot without claiming causality."""
import argparse
import hashlib
import json
from pathlib import Path


def compare(baseline,integrated):
    read=lambda folder,name:json.loads((folder/name).read_text())
    a,b=[read(f,'measurements.json') for f in (baseline,integrated)]
    assert a['mode']=='baseline' and b['mode']=='integrated'
    assert all(x['result']=='RECORDED_FOR_OFFLINE_SCORING' for x in (a,b))
    equal={name:(baseline/name).read_bytes()==(integrated/name).read_bytes()
           for name in ['scene.sdf','scene.json','motion.yaml','lidar.yaml']}
    assert all(equal.values()),'World/acquisition/trajectory mismatch'
    assert a['scenario']==b['scenario'] and a['environment']==b['environment']
    assert not a['bag_recording'] and not b['bag_recording'],'Recording load must stay off for the pilot'
    durations=[(x['window']['end_sim_ns']-x['window']['start_sim_ns'])/1e9 for x in (a,b)]
    assert abs(durations[0]-durations[1])<.1,'Script window durations differ by >=100 ms'
    summaries=[read(f,'validation-summary.json') for f in (baseline,integrated)]
    report=dict(baseline=str(baseline),integrated=str(integrated),equal_inputs=equal,
                world_sha256=hashlib.sha256((baseline/'scene.sdf').read_bytes()).hexdigest(),
                environment=a['environment'],runs=[])
    for m,s in zip((a,b),summaries):
        report['runs'].append(dict(mode=m['mode'],window=m['window'],real_time_factor=m['real_time_factor'],
            resources=m['resources'],rates=m['rates'],timing_ms=m['timing_ms'],
            scan_reasons=m['scan_reasons'],callback_counter_deltas=m.get('callback_counter_deltas'),
            observer_raw_to_result_ms=m['observer_raw_to_result_ms'],
            localization=s['localization'],map_update_ms=s['map_update_ms'],
            map_completed_update_rate=s.get('map_completed_update_rate'),
            map_publication=s.get('map_publication'),health_states=s['health_states']))
    report['limitations']='One serial pair is a pilot, not causal isolation or a hardware/Pi bound. Integrated debug clouds/stats/plane enabled; recording observer overhead reported separately. RSS sums include shared pages. No minimum-production-overhead or extended-operation claim.'
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('baseline',type=Path);p.add_argument('integrated',type=Path)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    report=compare(a.baseline.resolve(),a.integrated.resolve())
    a.output.write_text(json.dumps(report,indent=2)+'\n')
    print('Matched scene, acquisition, trajectory and environment; paired report:',a.output)
