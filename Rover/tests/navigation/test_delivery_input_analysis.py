"""Causal cutoffs must retain in-flight returns without counting later receipts."""
import csv
import json
import struct

from analyze_delivery_inputs import analyze


def test_first_latch_precedes_collector_error_and_publication_return(tmp_path):
    (tmp_path/'summary.json').write_text(json.dumps(dict(status='FAILED',phases=[],
        failure_receipt_ns=100,reason='collector notices later')))
    with (tmp_path/'scheduling.csv').open('w') as f:
        f.write('event,phase,start_ns,end_ns,cpu_ns,ros_ns\nfailure,3,19,20,1,1000\n')
    with (tmp_path/'imu-fidelity.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(['event','stamp_ns','receipt_ns','processing_ns','ros_ns','queue','state_time','dt'])
        writer.writerow(['receive',1000,12,12,1000,4,0,0])
        writer.writerow(['callback',1000,12,13,1000,3,0,0])
        writer.writerow(['filter_buffer',1000,0,19,1000,257,0,0])
        writer.writerow(['scan_receive',900,8,8,900,0,0,0])
        writer.writerow(['scan_callback',900,8,9,900,0,0,0])
        writer.writerow(['integrated',900,0,9,900,0,0,0])
    for name in ('native_imu','imu','native_clocks','ros_clocks'):
        (tmp_path/(name+'.json')).write_text(json.dumps([dict(stamp_ns=1000,receipt_ns=15)]))
    (tmp_path/'native_clouds.json').write_text(json.dumps([dict(stamp_ns=1000,receipt_ns=10)]))
    (tmp_path/'cloud_manifest.json').write_text(json.dumps([dict(stamp_ns=1000,receipt_ns=35)]))
    for stem in ('clock','imu-publish','lidar-publish'):
        (tmp_path/(stem+'-trace.bin')).write_bytes(b''.join(struct.pack('<5Q',*r) for r in
            [(1,1,1000,10,1),(2,2,1000,11,2),(3,3,1000,30,3)]))
    result=analyze(tmp_path)
    assert result['analysis_cutoff_ns']==20
    lidar=result['publications']['lidar-publish']
    assert lidar['returns_after_cutoff_count']==1
    assert lidar['longest'][0]['wall_ns']==19
    assert lidar['longest'][0]['observers_full_span']['cloud_manifest']['count']==0
    assert result['observer_stages']['cloud_manifest']['count_before_cutoff']==0
    assert result['subsequent_scan_alignment'][0]['cloud_manifest'][0]['receipt_ns']==35
    assert result['subsequent_scan_alignment'][0]['cloud_manifest_before_cutoff']==[]
    assert result['filter_progress']['intake_max_recorded']==4
    assert result['filter_progress']['filter_max_recorded']==257
