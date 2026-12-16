#!/usr/bin/env python3
"""Bounded A-only integration check using existing rich-scene/headless fixtures.

Keeps full raw and filtered CDR messages for comparative analysis. Does not
publish commands, add runtime ground truth, or score obstacle detection/accuracy.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import uuid

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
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
    parser.add_argument('--scenario',choices=['smoke','maneuvers'],default='smoke')
    parser.add_argument('--changed-mount',action='store_true')
    parser.add_argument('--check-ground',action='store_true',help='B: offline native scene-pose audit, no ROS truth input')
    args=parser.parse_args()
    assert 0<=args.domain<=232
    folder=args.output.resolve(); folder.mkdir(parents=True,exist_ok=False)
    for name in ['tmp','raw','filtered']: (folder/name).mkdir()
    lidar=yaml.safe_load((ROVER/'config/sensors/lidar.yaml').read_text())
    if args.changed_mount:
        lidar['mount'].update(x_m=.060,y_m=-.010,z_m=.0525,roll_rad=.1,pitch_rad=-.15,yaw_rad=.5)
    lidar_path=folder/'lidar.yaml'; lidar_path.write_text(yaml.safe_dump(lidar))
    steps=motion_steps(args.scenario)
    script=folder/'motion.yaml'; script.write_text(yaml.safe_dump(dict(steps=steps)))
    env={**os.environ,'ROS_DOMAIN_ID':str(args.domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST',
         'GZ_PARTITION':'perception-a-'+uuid.uuid4().hex,'TMPDIR':str(folder/'tmp'),
         'ROS_LOG_DIR':str(folder/'ros-logs'),'LIBGL_ALWAYS_SOFTWARE':'1',
         'G2_REAL_GZ':shutil.which('gz'),'G2_SCENE':'rich','G2_SEED':'42','G2_RUN_ROOT':str(folder)}
    env['PATH']=str(ROVER/'tests/localization/fixtures/headless-bin')+os.pathsep+env['PATH']
    for key in ['DISPLAY','WAYLAND_DISPLAY']: env.pop(key,None)
    os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION']})
    command=['ros2','launch',str(ROVER/'launch/perception/preprocessing_sim.launch.py'),
             'input_mode:=scripted','script_path:='+str(script),'lidar_config:='+str(lidar_path),
             'publish_filtered:=true','publish_stats:=true']
    result=dict(result='INCOMPLETE',command=command,scenario=args.scenario,changed_mount=args.changed_mount,
                domain=args.domain,partition=env['GZ_PARTITION'])
    rclpy.init(); node=rclpy.create_node('preprocessing_sim_verifier')
    raw,filtered,scans,odom,transforms,commands={},{},{},{},{},[]
    ground_audit=None
    if args.check_ground:
        from ground_sim_audit import GroundAudit
        ground_audit=GroundAudit(folder,lidar_path)

    def cloud_cb(message,store,subdir):
        ns=stamp(message)
        assert ns not in store, f'duplicate {subdir} stamp'
        store[ns]=message
        (folder/subdir/f'{ns}.cdr').write_bytes(serialize_message(message))

    def stats_cb(message):
        ns=stamp(message)
        status=message.status[0]
        scans[ns]=dict(reason=status.message,values={v.key:float(v.value) for v in status.values})

    def tf_cb(message):
        for tf in message.transforms:
            if tf.child_frame_id=='base_link':
                ns=stamp(tf)
                assert ns not in transforms,'duplicate base_link TF stamp'
                transforms[ns]=tf

    node.create_subscription(PointCloud2,'/lidar/points',lambda m:cloud_cb(m,raw,'raw'),qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/perception/filtered_points',lambda m:cloud_cb(m,filtered,'filtered'),qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray,'/perception/preprocessing_stats',stats_cb,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',lambda m:odom.setdefault(stamp(m),m),qos_profile_sensor_data)
    node.create_subscription(TFMessage,'/tf',tf_cb,qos_profile_sensor_data)
    node.create_subscription(TwistStamped,'/diff_drive_controller/cmd_vel',commands.append,qos_profile_sensor_data)
    log=(folder/'launch.log').open('w')
    process=None
    try:
        process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+120
        active=None
        while True:
            assert process.poll() is None,'launch exited before completion'
            assert time.monotonic()<deadline,'integration wall deadline exceeded'
            rclpy.spin_once(node,timeout_sec=.01)
            text=(folder/'launch.log').read_text()
            if active is None and 'Active source: scripted' in text: active=time.monotonic()
            if active is not None and time.monotonic()-active>sum(s['duration_sec'] for s in steps)+2: break
        assert len(filtered)>20 and len(scans)>20 and len(odom)>20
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
        for ns,output in filtered.items():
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
            result['ground_reference']=ground_audit.score(scans,commands)
        result['result']='PASS_A_FUNCTIONAL_INTEGRATION'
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
        if result['result']=='PASS_A_FUNCTIONAL_INTEGRATION' and (
            result.get('launch_exit')!=0 or not result['all_children_exited_cleanly'] or result['surviving_child_pids']):
            result['result']='FAIL_A_SHUTDOWN'
        result['limitations']='Debug enabled; observer receipt/point identity and callback timing only. No detection, estimator-accuracy, continuous health or Pi acceptance.'
        (folder/'scan-results.json').write_text(json.dumps(scans,indent=2)+'\n')
        if ground_audit: ground_audit.save()
        (folder/'measurements.json').write_text(json.dumps(result,indent=2)+'\n')
        node.destroy_node(); rclpy.shutdown()
        print(json.dumps(result,indent=2))
    assert result['launch_exit']==0 and result['all_children_exited_cleanly'] and not result['surviving_child_pids']


if __name__=='__main__': main()
