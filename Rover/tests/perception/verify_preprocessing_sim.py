#!/usr/bin/env python3
"""Bounded perception integration experiments using existing headless fixtures.

Keeps full raw and filtered CDR messages for comparative analysis. Does not
add runtime ground truth. Optional known-block audits use offline native poses.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import re
import shutil
import shlex
import signal
import subprocess
import sys
import time
import uuid

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, PointCloud2
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
import yaml

ROVER=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROVER/'tests/localization'))
from localization_scenarios import motion_steps


def stamp(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--domain',type=int,default=214)
    parser.add_argument('--scenario',choices=['smoke','maneuvers','stationary','approach'],default='smoke')
    parser.add_argument('--check-classification',action='store_true')
    parser.add_argument('--with-costmap',action='store_true',help='D: opt-in rolling map and offline map audit')
    parser.add_argument('--check-health',action='store_true',help='E: record the complete diagnostics stream and require healthy observations')
    parser.add_argument('--nearfield-phase-deg',type=float,help='C-only known-block placement phase; use stationary scenario')
    parser.add_argument('--changed-mount',action='store_true')
    parser.add_argument('--check-ground',action='store_true',help='B: offline native scene-pose audit, no ROS truth input')
    parser.add_argument('--trace-timing',action='store_true',help='Test-only joint/TF/scan receipt trace')
    parser.add_argument('--rsp-publish-hz',type=float,help='Test-only runtime wheel-TF rate override')
    parser.add_argument('--world',type=Path,help='F controlled world; bypass legacy landmark injection')
    parser.add_argument('--sim-clock-script',action='store_true',help='Time experiment commands with simulation time')
    args=parser.parse_args()
    if args.nearfield_phase_deg is not None:
        assert args.scenario=='stationary'
        args.check_classification=True; args.check_ground=True
    if args.scenario=='approach':
        args.check_classification=True; args.check_ground=True
    if args.with_costmap:args.check_classification=True
    if args.check_health:assert args.with_costmap,'Health contract requires the integrated costmap'
    assert 0<=args.domain<=232
    folder=args.output.resolve(); folder.mkdir(parents=True,exist_ok=False)
    for name in ['tmp','raw','filtered']: (folder/name).mkdir()
    categories={name:{} for name in ['obstacle','clearing','ground','traversable','unconfirmed','unknown']}
    if args.check_classification:
        for name in categories: (folder/name).mkdir()
    lidar=yaml.safe_load((ROVER/'config/sensors/lidar.yaml').read_text())
    if args.changed_mount:
        lidar['mount'].update(x_m=.060,y_m=-.010,z_m=.0525,roll_rad=.1,pitch_rad=-.15,yaw_rad=.5)
    lidar_path=folder/'lidar.yaml'; lidar_path.write_text(yaml.safe_dump(lidar))
    steps=([dict(linear_mps=v,angular_radps=0,duration_sec=d)
            for v,d in [(0,3),(.1,10),(0,3)]] if args.scenario=='approach' else motion_steps(args.scenario))
    script=folder/'motion.yaml'; script.write_text(yaml.safe_dump(dict(steps=steps)))
    env={**os.environ,'ROS_DOMAIN_ID':str(args.domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST',
         'GZ_PARTITION':'perception-a-'+uuid.uuid4().hex,'TMPDIR':str(folder/'tmp'),
         'ROS_LOG_DIR':str(folder/'ros-logs'),'LIBGL_ALWAYS_SOFTWARE':'1',
         'G2_REAL_GZ':shutil.which('gz'),'G2_SCENE':'rich','G2_SEED':'42','G2_RUN_ROOT':str(folder)}
    env['PATH']=str(ROVER/'tests/localization/fixtures/headless-bin')+os.pathsep+env['PATH']
    if args.nearfield_phase_deg is not None:
        env['PERCEPTION_NEARFIELD_PHASE_DEG']=str(args.nearfield_phase_deg)
    if args.scenario=='approach': env['PERCEPTION_APPROACH_ROCK']='1'
    if args.world:
        assert args.scenario!='approach' and args.nearfield_phase_deg is None
        env['PERCEPTION_CONTROLLED_WORLD']='1'
    for key in ['DISPLAY','WAYLAND_DISPLAY']: env.pop(key,None)
    os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION']})
    prefix=(['--launch-prefix','python3 '+shlex.quote(str(ROVER/'tests/perception/sim_clock_command_source.py')),
             '--launch-prefix-filter','command_source'] if args.scenario=='approach' or args.sim_clock_script else [])
    sim_launch='terrain_sim.launch.py' if args.with_costmap else 'preprocessing_sim.launch.py'
    command=['ros2','launch',*prefix,str(ROVER/'launch/perception'/sim_launch),
             'input_mode:=scripted','script_path:='+str(script),'lidar_config:='+str(lidar_path),
             'publish_filtered:=true','publish_stats:=true']
    if args.check_classification: command+=['publish_categories:=true']
    if args.world:command+=['world:='+str(args.world.resolve())]
    result=dict(result='INCOMPLETE',command=command,scenario=args.scenario,changed_mount=args.changed_mount,
                domain=args.domain,partition=env['GZ_PARTITION'])
    rclpy.init(); node=rclpy.create_node('preprocessing_sim_verifier')
    raw,filtered,scans,odom,transforms,commands={},{},{},{},{},[]
    trace=[]
    health=[]
    if args.check_health:
        def health_cb(message):
            for s in message.status:
                if s.name.startswith('perception/'):
                    health.append(dict(receipt_monotonic_ns=time.monotonic_ns(),stamp_ns=stamp(message),
                        name=s.name,level=int.from_bytes(s.level),reason=s.message,
                        values={v.key:v.value for v in s.values}))
        node.create_subscription(DiagnosticArray,'/diagnostics',health_cb,10)
    rsp_client=AsyncParameterClient(node,'robot_state_publisher')
    rsp_read=None; rsp_set=None; rsp_after=None
    ground_audit=None
    if args.check_ground:
        from ground_sim_audit import GroundAudit
        ground_audit=GroundAudit(folder,lidar_path)
    map_audit=None
    if args.with_costmap:
        from costmap_sim_audit import CostmapAudit
        map_audit=CostmapAudit(node,folder)

    def cloud_cb(message,store,subdir):
        ns=stamp(message)
        if args.trace_timing and subdir=='raw': trace.append(['raw',ns,time.monotonic_ns()])
        assert ns not in store, f'duplicate {subdir} stamp'
        store[ns]=message
        (folder/subdir/f'{ns}.cdr').write_bytes(serialize_message(message))

    def stats_cb(message):
        ns=stamp(message)
        status=message.status[0]
        scans[ns]=dict(reason=status.message,values={v.key:float(v.value) for v in status.values})
        if args.trace_timing: trace.append(['result',ns,time.monotonic_ns()])

    def tf_cb(message):
        for tf in message.transforms:
            if args.trace_timing and tf.child_frame_id=='left_wheel': trace.append(['wheel_tf',stamp(tf),time.monotonic_ns()])
            if tf.child_frame_id=='base_link':
                ns=stamp(tf)
                assert ns not in transforms,'duplicate base_link TF stamp'
                transforms[ns]=tf

    node.create_subscription(PointCloud2,'/lidar/points',lambda m:cloud_cb(m,raw,'raw'),qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/perception/filtered_points',lambda m:cloud_cb(m,filtered,'filtered'),qos_profile_sensor_data)
    if args.check_classification:
        for name,store in categories.items():
            node.create_subscription(PointCloud2,'/perception/'+name+'_points',
                lambda m,store=store,name=name:cloud_cb(m,store,name),qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray,'/perception/preprocessing_stats',stats_cb,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',lambda m:odom.setdefault(stamp(m),m),qos_profile_sensor_data)
    node.create_subscription(TFMessage,'/tf',tf_cb,qos_profile_sensor_data)
    node.create_subscription(TwistStamped,'/diff_drive_controller/cmd_vel',commands.append,qos_profile_sensor_data)
    if args.trace_timing:
        node.create_subscription(JointState,'/joint_states',
            lambda m:trace.append(['joint',stamp(m),time.monotonic_ns()]),qos_profile_sensor_data)
        node.create_subscription(Clock,'/clock',lambda m:trace.append([
            'clock',m.clock.sec*10**9+m.clock.nanosec,time.monotonic_ns()]),qos_profile_sensor_data)
    log=(folder/'launch.log').open('w')
    process=None
    try:
        process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+120
        active=None
        approach_finished=None
        while True:
            assert process.poll() is None,'launch exited before completion'
            assert time.monotonic()<deadline,'integration wall deadline exceeded'
            rclpy.spin_once(node,timeout_sec=.01)
            if rsp_read is None and rsp_client.services_are_ready():
                rsp_read=rsp_client.get_parameters(['publish_frequency'])
            if rsp_read is not None and rsp_read.done() and 'rsp_original_publish_hz' not in result:
                result['rsp_original_publish_hz']=rsp_read.result().values[0].double_value
                if args.rsp_publish_hz is not None:
                    assert 0<args.rsp_publish_hz<=1000
                    rsp_set=rsp_client.set_parameters([Parameter('publish_frequency',value=args.rsp_publish_hz)])
            if rsp_set is not None and rsp_set.done() and rsp_after is None:
                assert rsp_set.result().results[0].successful,'test-only RSP rate override rejected'
                rsp_after=rsp_client.get_parameters(['publish_frequency'])
            if rsp_after is not None and rsp_after.done():
                result['rsp_test_publish_hz']=rsp_after.result().values[0].double_value
            text=(folder/'launch.log').read_text()
            if active is None and 'Active source: scripted' in text: active=time.monotonic()
            if args.scenario=='approach' or args.sim_clock_script:
                if approach_finished is None and 'Approach simulation-time script complete' in text:
                    approach_finished=time.monotonic()
                if approach_finished is not None and time.monotonic()-approach_finished>2: break
            elif active is not None and time.monotonic()-active>sum(s['duration_sec'] for s in steps)+2: break
        assert len(filtered)>20 and len(scans)>20 and len(odom)>20
        assert 'rsp_original_publish_hz' in result
        if args.rsp_publish_hz is not None: assert result.get('rsp_test_publish_hz')==args.rsp_publish_hz
        result['endpoints']={}
        for topic in ['/lidar/points','/odom','/diff_drive_controller/cmd_vel']:
            result['endpoints'][topic]=[dict(node=e.node_name,reliability=str(e.qos_profile.reliability),
                                            durability=str(e.qos_profile.durability),depth=e.qos_profile.depth)
                                        for e in node.get_publishers_info_by_topic(topic)]
        assert [e['node'] for e in result['endpoints']['/odom']]==['rover_body_odometry']
        assert [e['node'] for e in result['endpoints']['/diff_drive_controller/cmd_vel']]==['command_gateway']
        subscribers=node.get_subscriptions_info_by_topic('/lidar/points')
        result['perception_input_endpoints']=[dict(node=e.node_name,reliability=str(e.qos_profile.reliability),
                                                  durability=str(e.qos_profile.durability),depth=e.qos_profile.depth)
                                              for e in subscribers if e.node_name=='rover_perception']
        assert len(result['perception_input_endpoints'])==1
        # Direct compatibility assertion uses actual endpoint reliability; depth
        # may be reported UNKNOWN/0 by discovery even when configured keep-last(1).
        from rclpy.qos import ReliabilityPolicy
        assert all(e.qos_profile.reliability==ReliabilityPolicy.BEST_EFFORT
                   for e in node.get_publishers_info_by_topic('/lidar/points'))
        assert [e for e in subscribers if e.node_name=='rover_perception'][0].qos_profile.reliability==ReliabilityPolicy.BEST_EFFORT
        assert commands and all(m.twist.linear.x==0 and m.twist.angular.z==0 for m in commands[-5:])
        result['raw_observed']=len(raw); result['filtered_observed']=len(filtered)
        result['scan_results_observed']=len(scans)
        result['reasons']=dict(Counter(s['reason'] for s in scans.values()))
        totals=Counter(); checked=0
        result['unpaired_filtered_observer_stamps']=[]
        for ns,output in filtered.items():
            if args.scenario=='approach' and (ns not in raw or ns not in scans):
                result['unpaired_filtered_observer_stamps'].append(ns)
                continue
            assert ns in raw and ns in scans,'missing raw/result observation for output'
            source=raw[ns]; values=scans[ns]['values']
            assert output.header==source.header and output.fields==source.fields
            assert output.point_step==source.point_step and output.is_bigendian==source.is_bigendian
            assert values['valid']==1 and output.width*output.height==values['retained']
            assert sum(values[k] for k in ['nonfinite','below_min','above_max','self','retained'])==values['input']
            original=[bytes(source.data[r*source.row_step+c*source.point_step:r*source.row_step+(c+1)*source.point_step])
                      for r in range(source.height) for c in range(source.width)]
            position=0
            for i in range(output.width):
                point=bytes(output.data[i*output.point_step:(i+1)*output.point_step])
                while position<len(original) and original[position]!=point: position+=1
                assert position<len(original),'output not an original ordered raw point record'
                position+=1
            checked+=1
        for scan in scans.values():
            if scan['reason'] not in ['ok','valid_self_only']: continue
            for key in ['input','nonfinite','below_min','above_max','self','retained']:
                totals[key]+=int(scan['values'][key])
        result['point_counts_valid_scans']=dict(totals)
        result['byte_and_stamp_verified_outputs']=checked
        result['timing_ms']={}
        for key in ['tf_ms','filter_ms','processing_ms']:
            numbers=[s['values'][key] for s in scans.values()]
            result['timing_ms'][key]=dict(median=float(np.median(numbers)),p95=float(np.percentile(numbers,95)),max=max(numbers))
        result['exact_body_tf_matches']=0
        for ns,tf in transforms.items():
            if ns not in odom: continue
            pose=odom[ns].pose.pose
            assert tf.header.frame_id=='odom'
            assert tf.transform.translation.x==pose.position.x and tf.transform.translation.y==pose.position.y and tf.transform.translation.z==pose.position.z
            assert tf.transform.rotation==pose.orientation
            result['exact_body_tf_matches']+=1
        assert result['exact_body_tf_matches']>20
        result['odom_observed']=len(odom)
        if ground_audit:
            required=(('stationary',) if args.scenario=='stationary' else
                      ('stationary','straight') if args.scenario=='approach' else ('stationary','straight','turn'))
            result['ground_reference']=ground_audit.score(scans,commands,required)
        if args.check_classification:
            from classification_sim_audit import score
            if args.nearfield_phase_deg is not None:
                poses=np.array(ground_audit.rows)
                assert np.abs(poses[:,1:3]).max()<.001,'target scoring requires stationary body at world origin'
                assert np.abs(poses[:,4:7]).max()<.001,'target scoring requires level body'
            if args.scenario=='approach':
                # Best-effort observer loss is reported, never silently called
                # a sensor miss or a byte-integrity pass. Audit complete sets;
                # the continuity audit below still consumes ALL raw/obstacles.
                complete=set(raw)&set(filtered)&set(scans)
                for stream in categories.values(): complete.intersection_update(stream)
                union=set(raw)|set(filtered)|set(scans)
                for stream in categories.values(): union.update(stream)
                result['category_integrity_incomplete_observer_stamps']=sorted(union-complete)
                result['classification']=score(folder,lidar_path,raw,
                    {ns:filtered[ns] for ns in complete},scans,
                    {name:{ns:stream[ns] for ns in complete} for name,stream in categories.items()},None)
            else:
                result['classification']=score(folder,lidar_path,raw,filtered,scans,categories,args.nearfield_phase_deg)
            if args.scenario=='approach':
                from approach_sim_audit import score_approach
                result['approach']=score_approach(folder,lidar_path,raw,scans,categories,ground_audit.rows,commands)
        if map_audit:
            result['costmap']=map_audit.score(lidar_path,categories['obstacle'],transforms)
        if args.check_health:
            result['health']={}
            for name in ['perception/pipeline','perception/costmap']:
                messages=[s for s in health if s['name']==name]
                counts=Counter(s['values']['state'] for s in messages)
                result['health'][name]=dict(messages=len(messages),state_counts=dict(counts),
                    reason_counts=dict(Counter(s['reason'] for s in messages)))
                assert counts['HEALTHY']>=2,'Fewer than two live HEALTHY reports for '+name
        result['result']='PASS_APPROACH_RECORDING' if args.scenario=='approach' else 'PASS_A_FUNCTIONAL_INTEGRATION'
    except BaseException as error:
        result['result']=f'FAIL: {type(error).__name__}: {error}'
        raise
    finally:
        if process is not None:
            if process.poll() is None: process.send_signal(signal.SIGINT)
            try: process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                process.send_signal(signal.SIGTERM)
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired: process.kill(); process.wait(timeout=3)
            result['launch_exit']=process.returncode
        log.close()
        text=(folder/'launch.log').read_text()
        started=re.findall(r'\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]',text)
        finished=re.findall(r'\[INFO\] \[([^\]]+)\]: process has finished cleanly',text)
        result['all_children_exited_cleanly']=bool(started) and {name for name,_ in started}==set(finished)
        result['surviving_child_pids']=[int(pid) for _,pid in started if Path('/proc',pid).exists()]
        if result['result'].startswith('PASS_') and (
            result.get('launch_exit')!=0 or not result['all_children_exited_cleanly'] or result['surviving_child_pids']):
            result['result']='FAIL_A_SHUTDOWN'
        result['limitations']='Debug enabled; optional known-block results characterize coverage only. No estimator-accuracy, continuous health, stopping-policy, real-hardware or Pi acceptance.'
        (folder/'scan-results.json').write_text(json.dumps(scans,indent=2)+'\n')
        (folder/'body-transforms.json').write_text(json.dumps([
            [ns,t.transform.translation.x,t.transform.translation.y,t.transform.translation.z,
             t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]
            for ns,t in sorted(transforms.items())])+'\n')
        (folder/'motion-commands.json').write_text(json.dumps([
            dict(stamp_ns=stamp(m),linear_mps=m.twist.linear.x,angular_radps=m.twist.angular.z)
            for m in commands],indent=2)+'\n')
        if args.trace_timing: (folder/'receipt-trace.json').write_text(json.dumps(trace)+'\n')
        if ground_audit: ground_audit.save()
        if map_audit:map_audit.save()
        if args.check_health:(folder/'health-diagnostics.json').write_text(json.dumps(health,indent=2)+'\n')
        (folder/'measurements.json').write_text(json.dumps(result,indent=2)+'\n')
        node.destroy_node(); rclpy.shutdown()
        print(json.dumps(result,indent=2))
    assert result['launch_exit']==0 and result['all_children_exited_cleanly'] and not result['surviving_child_pids']


if __name__=='__main__': main()
