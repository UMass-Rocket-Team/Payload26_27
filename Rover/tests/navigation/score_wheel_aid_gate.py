#!/usr/bin/env python3
"""Offline only: receipt/integration fidelity and bounded gate outcomes."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def geometry_qualification(events, geometry, begin, end):
    """Predeclared static gate: every paired interval must qualify and apply.

    Availability in this scene is distinct from detector/hardware accuracy.
    Boundary-inclusive coverage prevents selecting a few passing registrations.
    """
    registrations=[e for e in events if e['event']=='registration' and begin<=int(e['stamp_ns'])<=end]
    updates=[e for e in events if e['event']=='update' and begin<=int(e['stamp_ns'])<=end]
    fits=[e for e in geometry if begin<=int(e['end_ns'])<=end]
    stamps=[int(e['stamp_ns']) for e in registrations]
    applied=[int(e['stamp_ns']) for e in updates if e['reason']=='qualified rest' and int(e['kind'])==2]
    gaps=np.diff([begin,*stamps,end])
    valid_fits=all(
        int(e['valid'])==1 and int(e['points'])>=80 and int(e['matches'])>=max(80,.35*int(e['points']))
        and np.isfinite(float(e['condition'])) and float(e['condition'])>=1e-5
        and np.isfinite(float(e['rms'])) and 0<=float(e['rms'])<.01
        and 270000000<=int(e['end_ns'])-int(e['begin_ns'])<=450000000
        and np.isfinite(float(e['sigma_m'])) and 0<float(e['sigma_m'])/((int(e['end_ns'])-int(e['begin_ns']))*1e-9)<=.002
        and int(e['receipt_end_ns'])-int(e['receipt_begin_ns'])>=200000000
        for e in fits)
    passed=(len(stamps)>=2 and len(stamps)==len(set(stamps)) and all(e['reason']=='valid' for e in registrations)
        and stamps==[int(e['end_ns']) for e in fits] and valid_fits
        and stamps==applied and len(updates)==len(applied)
        and bool(len(gaps)) and min(gaps)>=0 and max(gaps)<=450000000)
    return dict(status='PASS' if passed else 'FAIL',window_ns=[begin,end],
        registrations=len(registrations),valid_registrations=sum(e['reason']=='valid' for e in registrations),
        applied_rest_updates=len(applied),max_coverage_gap_ns=int(max(gaps)) if len(gaps) else None,
        interpretation='static-scene evidence availability only; not a general rest detector or motion acceptance')


def stationary_qualification(samples, begin, end):
    samples=[s for s in samples if begin<=s['stamp_ns']<=end]
    stamps=[s['stamp_ns'] for s in samples]
    gaps=np.diff([begin,*stamps,end])
    linear=[float(np.linalg.norm(s['linear'])) for s in samples]
    angular=[float(np.linalg.norm(s['angular'])) for s in samples]
    passed=(len(samples)>=3 and all(np.isfinite(linear)) and all(np.isfinite(angular))
        and max(linear)<=.01 and max(angular)<=.03 and min(gaps)>=0 and max(gaps)<=300000000)
    return dict(status='PASS' if passed else 'FAIL',samples=len(samples),
        linear_max_mps=max(linear,default=None),angular_max_radps=max(angular,default=None),
        max_coverage_gap_ns=int(max(gaps)) if len(gaps) else None)


def score(folder):
    summary = json.loads((folder/'summary.json').read_text())
    manifest = json.loads((folder/'gate-manifest.json').read_text())
    phases = {p['name']:p for p in summary['phases']}
    report = dict(status='FAIL', estimator_sha256=manifest['estimator_binary'],
                  collection=summary, input_fidelity={'status':'FAIL'})
    clock_manifest = folder/'clock-bridge-manifest.json'
    if clock_manifest.is_file():
        from clock_bridge_trial import configuration_identity
        report['clock_bridge'] = configuration_identity(json.loads(clock_manifest.read_text()))
        if report['clock_bridge'].get('sensor_setup'):
            from clock_bridge_trial import verify_stationary_processes
            report['bridge_audit'] = 'FAIL'
            try:
                verify_stationary_processes(folder, report['clock_bridge'], manifest)
                report['partition'] = json.loads((folder/'environment.json').read_text())['GZ_PARTITION']
            except (AssertionError, KeyError, TypeError, ValueError, OSError) as exc:
                report['reason'] = f'bridge identity or isolation check failed: {exc!r}'
                return report
            report['bridge_audit'] = 'PASS'
    if not {'validation_start','validation_end'} <= phases.keys():
        report['reason'] = 'predefined validation window did not complete'
        return report
    begin, end = [phases[n]['ros_ns'] for n in ('validation_start','validation_end')]
    events = list(csv.DictReader((folder/'imu-fidelity.csv').open()))
    native = json.loads((folder/'native_imu.json').read_text())
    acquisition = np.array(sorted({p['stamp_ns'] for p in native if begin<=p['stamp_ns']<=end}),dtype=np.int64)
    receive = [e for e in events if e['event']=='receive' and begin<=int(e['stamp_ns'])<=end]
    callbacks = [e for e in events if e['event']=='callback' and begin<=int(e['stamp_ns'])<=end]
    integrated = [e for e in events if e['event']=='integrated']
    def matching(rows):
        stamps = np.array([int(e['stamp_ns']) for e in rows],dtype=np.int64)
        if not len(acquisition) or not len(stamps):
            return dict(samples=len(stamps),missing=len(acquisition),duplicates=0,max_error_ns=None)
        ids = np.searchsorted(stamps,acquisition).clip(0,len(stamps)-1)
        previous = (ids-1).clip(0,len(stamps)-1)
        error = np.minimum(abs(stamps[ids]-acquisition),abs(stamps[previous]-acquisition))
        return dict(samples=len(stamps),missing=int(np.count_nonzero(error>1)),
                    duplicates=int(len(stamps)-len(set(stamps))),max_error_ns=int(error.max()))
    fidelity = report['input_fidelity']
    fidelity.update(window_ns=[begin,end], native_samples=len(acquisition),
                    received=matching(receive),callbacks=matching(callbacks))
    fidelity['native_max_gap_ns'] = int(np.diff(acquisition).max()) if len(acquisition)>1 else None
    fidelity['callback_ros_age_max_ns'] = max((int(e['ros_ns'])-int(e['stamp_ns']) for e in callbacks),default=None)
    fidelity['callback_receipt_age_max_ns'] = max((int(e['processing_ns'])-int(e['receipt_ns']) for e in callbacks),default=None)
    fidelity['future_callbacks'] = sum(int(e['ros_ns'])<int(e['stamp_ns']) for e in callbacks)
    fidelity['max_intake_queue'] = max((int(e['queue']) for e in events if e['event']=='receive'),default=0)
    # Evaluate all integration intervals intersecting the predefined window,
    # including boundary fractions. Repeated held input is not counted twice
    # as independent sample receipt.
    spans=[]
    for e in integrated:
        finish=float(e['state_time']);dt=float(e['dt']);start=finish-dt
        if finish>=begin*1e-9 and start<=end*1e-9:
            spans.append((start,finish,dt,int(e['stamp_ns'])))
    positive=[s for s in spans if s[2]>0]
    gaps=[positive[i+1][0]-positive[i][1] for i in range(len(positive)-1)]
    overlap=[-g for g in gaps if g < -2e-9]
    covered=sum(max(0.,min(s[1],end*1e-9)-max(s[0],begin*1e-9)) for s in positive)
    fidelity.update(integration_intervals=len(spans),negative_intervals=sum(s[2]<0 for s in spans),
        integration_gap_max_s=max(gaps,default=0.),integration_overlap_max_s=max(overlap,default=0.),
        integrated_duration_s=covered,expected_duration_s=(end-begin)*1e-9,
        integration_source_max_hold_s=max((s[1]-s[3]*1e-9 for s in spans),default=None))
    runtime_log=(folder/'simulation.log').read_text(errors='replace')
    fidelity['latched_input_failure']='Wheel validation profile unavailable:' in runtime_log
    admissions=[e for e in events if e['event']=='admission']
    report['startup_admission']=dict(admissions=len(admissions),
        first_stamp_ns=int(admissions[0]['stamp_ns']) if admissions else None,
        pre_admission_received=sum(e['event']=='pre_admission' for e in events),
        native_before_admission=sum(n['stamp_ns']<int(admissions[0]['stamp_ns']) for n in native) if admissions else len(native),
        interpretation='pre-admission data are unqualified, not claimed as filter receipts or integration')
    admission_valid=(len(admissions)==1 and any(e['event']=='receive' for e in events)
        and int(admissions[0]['stamp_ns'])==next(int(e['stamp_ns']) for e in events if e['event']=='receive')
        and int(admissions[0]['stamp_ns'])<=begin
        and not any(e['event'] in ('receive','callback') and int(e['stamp_ns'])<int(admissions[0]['stamp_ns']) for e in events))
    fidelity['status']='PASS' if (
        summary['status']=='COLLECTED' and end-begin>=5000000000 and len(acquisition)>=5000
        and fidelity['native_max_gap_ns']<=1000002
        and fidelity['received']['missing']==fidelity['callbacks']['missing']==0
        and fidelity['received']['duplicates']==fidelity['callbacks']['duplicates']==0
        and fidelity['future_callbacks']==0 and fidelity['max_intake_queue']<256
        and fidelity['callback_ros_age_max_ns'] is not None and fidelity['callback_ros_age_max_ns']<=150000000
        and fidelity['callback_receipt_age_max_ns']<=150000000
        and not fidelity['latched_input_failure'] and fidelity['negative_intervals']==0
        and fidelity['integration_gap_max_s']<=2e-9 and not overlap
        and abs(covered-(end-begin)*1e-9)<=2e-9
        and fidelity['integration_source_max_hold_s']<=.001000002 and admission_valid
    ) else 'FAIL'
    wheel=list(csv.DictReader((folder/'wheel-aid.csv').open()))
    counts={}
    for event in wheel:
        key=event['event']+':'+event['reason']
        counts[key]=counts.get(key,0)+1
    report['wheel_events']=counts
    if 'zero_request' in phases:
        stop_begin=phases['zero_request']['ros_ns']+1000000000
        odom=json.loads((folder/'full_odometry.json').read_text())
        stopped=[p for p in odom if stop_begin<=p['stamp_ns']<=end]
        report['full_predefined_late_stop']={
            'window_ns':[stop_begin,end],'samples':len(stopped),
            'linear_min_mps':min((float(np.linalg.norm(p['linear'])) for p in stopped),default=None),
            'linear_max_mps':max((float(np.linalg.norm(p['linear'])) for p in stopped),default=None),
            'angular_max_radps':max((float(np.linalg.norm(p['angular'])) for p in stopped),default=None),
            'linear_above_001':sum(np.linalg.norm(p['linear'])>.01 for p in stopped)}
        physics=np.genfromtxt(folder/'physics.csv',delimiter=',',names=True)
        time_ns=np.rint(physics['stamp']*1e9).astype(np.int64)
        xyz=np.column_stack([physics[k] for k in ('x','y','z')])
        quaternions=np.column_stack([physics[k] for k in ('qx','qy','qz','qw')])
        rotations=Rotation.from_quat(quaternions)
        dt=np.diff(time_ns)*1e-9
        linear=np.linalg.norm(np.diff(xyz,axis=0),axis=1)/dt
        angular=(rotations[:-1].inv()*rotations[1:]).magnitude()/dt
        mask=(time_ns[1:]>=stop_begin)&(time_ns[1:]<=end)
        report['offline_physical_late_stop']={
            'samples':int(mask.sum()),'linear_max_mps':float(linear[mask].max()) if mask.any() else None,
            'angular_max_radps':float(angular[mask].max()) if mask.any() else None}
        reference=summary.get('reference_stamp_ns')
        if reference is not None and time_ns[0]<=reference<end<=time_ns[-1]:
            yaw=np.unwrap(rotations.as_euler('xyz')[:,2])
            at=lambda t:np.array([np.interp(t,time_ns,xyz[:,0]),np.interp(t,time_ns,xyz[:,1])])
            origin_yaw=float(np.interp(reference,time_ns,yaw))
            c,s=np.cos(origin_yaw),np.sin(origin_yaw)
            initial_from_world=np.array([[c,s],[-s,c]])
            actual=initial_from_world@(at(end)-at(reference))
            target=np.array(summary['physical_target_in_initial_body'])
            heading=float(np.interp(end,time_ns,yaw)-origin_yaw-target[2])
            heading=(heading+np.pi)%(2*np.pi)-np.pi
            route_mask=(time_ns>=reference)&(time_ns<=end)
            relative=(xyz[route_mask,:2]-at(reference))@initial_from_world.T
            endpoint=float(np.linalg.norm(actual-target[:2]))
            cross_track=float(np.percentile(abs(relative[:,1]),95)) if summary['stage']=='lane' else None
            physical=report['offline_physical_objectives']=dict(endpoint_m=endpoint,heading_error_rad=abs(heading),
                straight_cross_track_p95_m=cross_track,actual_final_xy=actual.tolist(),
                status='PASS' if endpoint<=.10 and abs(heading)<=np.deg2rad(10) and
                    (cross_track is None or cross_track<=.10) else 'FAIL')
    if summary['stage']=='fidelity':
        canonical_path=folder/'canonical_odometry.json'
        report['canonical_stationary']=stationary_qualification(
            json.loads(canonical_path.read_text()) if canonical_path.exists() else [],begin,end)
        if summary['candidate']:
            path=folder/'geometry.csv'
            report['geometry_qualification']=geometry_qualification(wheel,
                list(csv.DictReader(path.open())) if path.exists() else [],begin,end)
        else:
            report['geometry_qualification']={'status':'NOT_APPLICABLE','reason':'aiding disabled control'}
        report['status']='PASS' if (fidelity['status']=='PASS' and report['canonical_stationary']['status']=='PASS'
            and (not summary['candidate'] or report['geometry_qualification']['status']=='PASS')) else 'FAIL'
    else:
        tracking=summary.get('tracking',{})
        physical=report.get('offline_physical_objectives',{})
        actual_stop=report.get('offline_physical_late_stop',{})
        estimated_stop=report.get('full_predefined_late_stop',{})
        report['status']='PASS' if (fidelity['status']=='PASS' and tracking.get('phase')=='COMPLETE' and tracking.get('stopped')
            and physical.get('status')=='PASS' and actual_stop.get('samples',0)>200
            and actual_stop['linear_max_mps']<=.01 and actual_stop['angular_max_radps']<=.03
            and estimated_stop.get('samples',0)>2 and estimated_stop['linear_max_mps']<=.01
            and estimated_stop['angular_max_radps']<=.03) else 'FAIL'
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    assert not args.output.exists(), 'preserve prior scores'
    result=score(args.folder)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    if result['status']!='PASS':raise SystemExit(1)
