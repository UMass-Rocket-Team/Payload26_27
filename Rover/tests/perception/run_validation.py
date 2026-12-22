#!/usr/bin/env python3
"""Serial F experiment: same controlled scene/commands/observer in either mode.

This records complete failed runs. Detection coverage is characterization, never
an implicit pass criterion or a reason to relax the production 5/15 mm settings.
"""
import argparse
from collections import Counter
import json
import hashlib
import os
from pathlib import Path
import platform
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
import uuid

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu,PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.serialization import serialize_message
from rclpy.parameter_client import AsyncParameterClient
from rclpy.parameter import parameter_value_to_python
import yaml

from costmap_sim_audit import CostmapAudit,stamp
from ground_sim_audit import GroundAudit
from test_model_geometry import ROVER
from validation_world import write
from validation_metrics import Resources,distribution,matches
sys.path.insert(0,str(ROVER/'tests/localization'))
from localization_scenarios import motion_steps


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--mode',choices=['baseline','integrated'],default='integrated')
    p.add_argument('--stage',choices=['baseline','borderline','mixed','lawnmower','sampling'],default='baseline')
    p.add_argument('--phase-deg',type=float,default=0.)
    p.add_argument('--scenario',choices=['smoke','stationary','maneuvers','lawnmower'],default='stationary')
    p.add_argument('--domain',type=int,default=229)
    p.add_argument('--bag',action='store_true',help='Archive sensor/TF/odom/diagnostic/map streams; adds recording load')
    p.add_argument('--lidar-config',type=Path,default=ROVER/'config/sensors/lidar.yaml',
                   help='Test input copied into the recording; sensor defaults are never edited')
    p.add_argument('--imu-config',type=Path,
                   help='Optional test-only IMU input copied into the recording')
    p.add_argument('--motor-response-tau',type=float,
                   help='Opt-in uncalibrated actuator response in seconds; default remains stock')
    p.add_argument('--motor-response-order',type=int,choices=[1,2],default=1,
                   help='Test response poles; tau is seconds per pole')
    p.add_argument('--localization-sim-params',type=Path,
                   help='Optional test-only Point-LIO simulation parameter file')
    p.add_argument('--no-debug-clouds',action='store_true',
                   help='Keep stats but disable filtered/category/plane streams for a production-like load check')
    p.add_argument('--lawnmower-feedback',action='store_true',help='Test-only canonical-odom waypoint tracking through existing C&C')
    p.add_argument('--lawnmower-heading-script',action='store_true',help='Timed legs with canonical-odom heading hold; no position feedback')
    args=p.parse_args();assert 0<=args.domain<=232
    if args.motor_response_tau is not None:
        assert np.isfinite(args.motor_response_tau) and args.motor_response_tau>=0
    assert not (args.lawnmower_feedback and args.lawnmower_heading_script)
    if args.lawnmower_feedback or args.lawnmower_heading_script:
        assert args.scenario=='lawnmower' and args.stage=='lawnmower'
    folder=args.output.resolve();folder.mkdir(parents=True,exist_ok=False)
    source_files=[*ROVER.joinpath('launch').rglob('*.py'),
                  *ROVER.joinpath('models').rglob('*.xacro'),
                  ROVER/'models/test_diff_drive_xacro.urdf',
                  *ROVER.joinpath('config').rglob('*.yaml'),
                  *ROVER.joinpath('src/rover_sim_response').glob('*'),
                  *Path(__file__).parent.glob('*.py'),
                  ROVER/'install/rover_sim_response/lib/librover_sim_response.so']
    source_hashes={}
    for source in source_files:
        if not source.is_file():continue
        relative=source.relative_to(ROVER);target=folder/'inputs'/relative
        target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source,target)
        source_hashes[str(relative)]=hashlib.sha256(target.read_bytes()).hexdigest()
    (folder/'source-manifest.json').write_text(json.dumps(source_hashes,indent=2)+'\n')
    (folder/'source.diff').write_bytes(subprocess.run(['git','diff','--binary'],cwd=ROVER,
        capture_output=True,check=True).stdout)
    for name in ['tmp','raw','filtered','obstacle','unconfirmed','ground','traversable','unknown','clearing','tf_static']:
        (folder/name).mkdir()
    world=folder/'scene.sdf';write(world,args.stage,args.phase_deg)
    lidar=folder/'lidar.yaml';shutil.copyfile(args.lidar_config.resolve(),lidar)
    if args.scenario=='lawnmower':
        assert args.stage=='lawnmower','Use the matching lawnmower scene'
        from lawnmower_scenario import route
        steps=route()['steps']
    else:steps=motion_steps(args.scenario)
    script=folder/'motion.yaml';duration=sum(s['duration_sec'] for s in steps)
    script.write_text(yaml.safe_dump(dict(steps=steps)))
    env={**os.environ,'ROS_DOMAIN_ID':str(args.domain),'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST',
         'GZ_PARTITION':'perception-f-'+uuid.uuid4().hex,'TMPDIR':str(folder/'tmp'),
         'ROS_LOG_DIR':str(folder/'ros-logs'),'LIBGL_ALWAYS_SOFTWARE':'1',
         'G2_REAL_GZ':shutil.which('gz'),'G2_SEED':'42','G2_RUN_ROOT':str(folder),
         'PERCEPTION_CONTROLLED_WORLD':'1'}
    env['PATH']=str(ROVER/'tests/localization/fixtures/headless-bin')+os.pathsep+env['PATH']
    if args.motor_response_tau is not None:
        env['MOTOR_RESPONSE_WRITE_LOG']=str(folder/'actuator.csv')
    if args.lawnmower_feedback or args.lawnmower_heading_script:
        env['PERCEPTION_LAWNMOWER_DRIVER']='heading-script' if args.lawnmower_heading_script else 'position-feedback'
    for key in ['DISPLAY','WAYLAND_DISPLAY']:env.pop(key,None)
    os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION']})
    integrated=args.mode=='integrated'
    launch=ROVER/('launch/perception/validation_sim.launch.py' if integrated else 'launch/localization_sim_launch.py')
    command=['ros2','launch','--launch-prefix','python3 '+shlex.quote(str(ROVER/'tests/perception/sim_clock_command_source.py')),
             '--launch-prefix-filter','command_source',str(launch),'world:='+str(world),
             'input_mode:=scripted','script_path:='+str(script),'lidar_config:='+str(lidar)]
    if args.lawnmower_feedback or args.lawnmower_heading_script:
        command[3]='python3 '+shlex.quote(str(ROVER/'tests/perception/lawnmower_command_source.py'))
    if integrated:
        debug='false' if args.no_debug_clouds else 'true'
        command += ['publish_filtered:='+debug,'publish_categories:='+debug,
                    'publish_stats:=true','publish_ground_reference:='+debug]
    if args.localization_sim_params:
        params=folder/'point_lio_sim.yaml'
        shutil.copyfile(args.localization_sim_params.resolve(),params)
        command+=['sim_params_file:='+str(params)]
    if args.imu_config:
        imu=folder/'imu.yaml'
        shutil.copyfile(args.imu_config.resolve(),imu)
        command+=['imu_config:='+str(imu)]
    if args.motor_response_tau is not None:
        command+=['experimental_motor_response_tau_s:='+str(args.motor_response_tau)]
        command+=['experimental_motor_response_order:='+str(args.motor_response_order)]
    report=dict(result='INCOMPLETE',mode=args.mode,stage=args.stage,phase_deg=args.phase_deg,
                scenario=args.scenario,command=command,motor_response_tau_s=args.motor_response_tau,
                motor_response_order=args.motor_response_order,
                debug_clouds=integrated and not args.no_debug_clouds,bag_recording=args.bag,
                motion_driver=('test-only heading-held timed legs' if args.lawnmower_heading_script else
                               'test-only odom feedback' if args.lawnmower_feedback else 'simulation-clock timed script'),
                environment=dict(platform=platform.platform(),python=sys.version,cpu_count=os.cpu_count(),
                                 renderer='Ogre2 headless, LIBGL_ALWAYS_SOFTWARE=1',seed=42),
                limitations='Short development-host characterization; no hardware/Pi/safety acceptance. Truth is offline only.')
    rclpy.init();node=rclpy.create_node('perception_f_experiment')
    # Test recorder only: retain bursts while source/config/log/resource IO runs.
    # Publisher and estimator QoS are unchanged. Old shallow-queue losses remain
    # explicit failures, never filled by interpolation or restamped messages.
    recorder_qos=QoSProfile(depth=1000,reliability=ReliabilityPolicy.BEST_EFFORT)
    parameter_client=AsyncParameterClient(node,'/rover_point_lio')
    parameter_names=['mapping.imu_time_inte','filter_size_surf','filter_size_map','preprocess.scan_line']
    parameter_future=None
    parameter_request_wall=0.
    # Record unmodified acquisition values for the motor/localization gate.
    # Native orientation is used only by offline scoring.
    imu_rows=[];localization_health=[]
    def imu_sample(m):
        imu_rows.append([stamp(m),*[getattr(m.linear_acceleration,k) for k in 'xyz'],
                         *[getattr(m.orientation,k) for k in 'xyzw'],
                         *[getattr(m.angular_velocity,k) for k in 'xyz'],time.monotonic_ns()])
    node.create_subscription(Imu,'/imu/data',imu_sample,recorder_qos)
    node.create_subscription(String,'/robot_description',lambda m:(folder/'actual-model.urdf').write_text(m.data),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    clouds={name:{} for name in ['raw','filtered','obstacle','unconfirmed','ground','traversable','unknown','clearing']}
    receipts={name:[] for name in [*clouds,'odom','body_tf','clock','result']}
    scans={};health=[];transforms={};odometry={};commands=[];state=dict(clock=0,active=None,start=None,finish=None)
    truth=GroundAudit(folder,lidar)
    maps=CostmapAudit(node,folder) if integrated else None
    def cloud(m,name):
        ns=stamp(m);clouds[name][ns]=m;receipts[name].append([ns,time.monotonic_ns()])
        (folder/name/f'{ns}.cdr').write_bytes(serialize_message(m))
    for name in clouds:
        topic='/lidar/points' if name=='raw' else '/perception/'+name+'_points'
        node.create_subscription(PointCloud2,topic,lambda m,n=name:cloud(m,n),qos_profile_sensor_data)
    def stats(m):
        ns=stamp(m);s=m.status[0];scans[ns]=dict(reason=s.message,values={v.key:float(v.value) for v in s.values})
        receipts['result'].append([ns,time.monotonic_ns()])
    node.create_subscription(DiagnosticArray,'/perception/preprocessing_stats',stats,qos_profile_sensor_data)
    def diagnostic(m):
        health.extend([dict(stamp_ns=stamp(m),receipt_monotonic_ns=time.monotonic_ns(),name=s.name,reason=s.message,
                            values={v.key:v.value for v in s.values}) for s in m.status if s.name.startswith('perception/')])
        localization_health.extend([dict(stamp_ns=stamp(m),receipt_monotonic_ns=time.monotonic_ns(),
            name=s.name,level=int.from_bytes(s.level,'little') if isinstance(s.level,bytes) else int(s.level),
            reason=s.message,values={v.key:v.value for v in s.values})
            for s in m.status if not s.name.startswith('perception/')])
    node.create_subscription(DiagnosticArray,'/diagnostics',diagnostic,10)
    node.create_subscription(DiagnosticArray,'/perception/costmap_status',diagnostic,10)
    def tf(m):
        for t in m.transforms:
            if t.child_frame_id=='base_link':
                ns=stamp(t);transforms[ns]=t;receipts['body_tf'].append([ns,time.monotonic_ns()])
    node.create_subscription(TFMessage,'/tf',tf,recorder_qos)
    def static(m):
        (folder/'tf_static'/f'{time.monotonic_ns()}.cdr').write_bytes(serialize_message(m))
    node.create_subscription(TFMessage,'/tf_static',static,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def odom(m):
        ns=stamp(m);odometry[ns]=m;receipts['odom'].append([ns,time.monotonic_ns()])
    node.create_subscription(Odometry,'/odom',odom,recorder_qos)
    def clock(m):
        state['clock']=m.clock.sec*10**9+m.clock.nanosec;receipts['clock'].append([state['clock'],time.monotonic_ns()])
    node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data)
    node.create_subscription(TwistStamped,'/diff_drive_controller/cmd_vel',commands.append,qos_profile_sensor_data)
    log=(folder/'launch.log').open('w');process=None;resources=None;bag=None;bag_log=None
    try:
        if args.bag:
            bag_log=(folder/'bag.log').open('w')
            bag=subprocess.Popen(['ros2','bag','record','--storage','sqlite3','-o',str(folder/'bag'),
                '/clock','/imu/data','/lidar/points','/tf','/tf_static','/odom','/robot_description',
                '/localization/imu_odometry','/aft_mapped_to_init',
                '/diagnostics','/perception/costmap_status','/perception/filtered_points',
                '/perception/obstacle_points','/perception/clearing_points',
                '/perception/ground_points','/perception/traversable_points',
                '/perception/unconfirmed_points','/perception/unknown_points',
                '/perception/nominal_ground_reference',
                '/local_costmap/costmap','/local_costmap/published_footprint'],
                env=env,stdout=bag_log,stderr=subprocess.STDOUT,start_new_session=True)
        process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        resources=Resources(process.pid);deadline=time.monotonic()+max(180,duration*3+90)
        while True:
            assert process.poll() is None,'launch exited early'
            if bag is not None:assert bag.poll() is None,'bag recorder exited early'
            assert time.monotonic()<deadline,'wall deadline exceeded'
            rclpy.spin_once(node,timeout_sec=.01);resources.sample(state['clock'])
            text=(folder/'launch.log').read_text()
            if (parameter_future is None or (not parameter_future.done() and
                    time.monotonic()-parameter_request_wall>5.)) and parameter_client.services_are_ready():
                if parameter_future is not None:parameter_future.cancel()
                parameter_future=parameter_client.get_parameters(parameter_names)
                parameter_request_wall=time.monotonic()
            if state['start'] is None:
                match=re.search(r'Experiment simulation-time window start_ns=(\d+)',text)
                if match:state['start']=int(match.group(1))
                if state['start'] is not None and args.motor_response_tau is not None:
                    assert (folder/'actuator.csv').exists(),'response plugin did not load'
            if state['finish'] is None:
                match=re.search(r'Experiment simulation-time window end_ns=(\d+)',text)
                if match:state['finish']=int(match.group(1))
            if state['finish'] is not None and state['clock']-state['finish']>2e9:break
        start,end=state['start'],state['finish'];assert start is not None and end-start>=(duration-.2)*1e9
        report['window']=dict(start_sim_ns=start,end_sim_ns=end,requested_duration_sim_s=duration,
                             definition='Exact first script evaluation to completion in the simulation clock; excludes process startup.')
        report['parameter_query_complete']=parameter_future is not None and parameter_future.done()
        if report['parameter_query_complete']:
            report['effective_estimator_parameters']=dict(zip(parameter_names,
                [parameter_value_to_python(v) for v in parameter_future.result().values]))
        report['resources']=resources.summary(start,end)
        def selected(rows):return np.array([r for r in rows if start<=r[0]<=end],dtype=np.int64).reshape(-1,2)
        report['rates']={}
        for name,rows in receipts.items():
            a=selected(rows)
            report['rates'][name]=dict(count=len(a),hz_sim=(len(a)-1)/((a[-1,0]-a[0,0])/1e9) if len(a)>1 else None,
                                      hz_wall=(len(a)-1)/((a[-1,1]-a[0,1])/1e9) if len(a)>1 else None)
        clocks=selected(receipts['clock']);report['real_time_factor']=(clocks[-1,0]-clocks[0,0])/(clocks[-1,1]-clocks[0,1])
        report['scan_reasons']=dict(Counter(s['reason'] for ns,s in scans.items() if start<=ns<=end))
        valid=[ns for ns,s in scans.items() if start<=ns<=end and s['values']['valid']]
        report['unpaired_raw_observer_stamps']=sorted(ns for ns in clouds['raw'] if start<=ns<=end and ns not in scans) if integrated else None
        report['timing_ms']={key:distribution([s['values'][key] for ns,s in scans.items()
                             if key in s['values'] and start<=(s['values'].get('previous_result_stamp_ns',ns)
                                 if key.startswith('previous_') else ns)<=end])
                             for key in ['tf_ms','filter_ms','classification_ms','processing_ms','previous_complete_callback_ms','previous_stats_publish_ms']}
        valid_window=[s['values'] for ns,s in sorted(scans.items()) if start<=ns<=end]
        report['callback_counter_deltas']={key:valid_window[-1][key]-valid_window[0][key]
                                           for key in ['received_total','processed_total','invalid_clouds_total','tf_rejected_total','stamp_rejected_total']} if valid_window else {}
        raw_wall=dict(receipts['raw']);report['observer_raw_to_result_ms']=distribution([
            (wall-raw_wall[ns])/1e6 for ns,wall in receipts['result'] if start<=ns<=end and ns in raw_wall])
        report['endpoints']={topic:[e.node_name for e in node.get_publishers_info_by_topic(topic)]
                             for topic in ['/odom','/diff_drive_controller/cmd_vel']}
        assert report['endpoints']['/odom']==['rover_body_odometry']
        assert report['endpoints']['/diff_drive_controller/cmd_vel']==['command_gateway']
        report['motion']=dict(commands=len(commands),final_requests=[[m.twist.linear.x,m.twist.angular.z] for m in commands[-5:]])
        assert commands and all(m.twist.linear.x==0 and m.twist.angular.z==0 for m in commands[-5:])
        assert len(clouds['raw'])>30 and len(odometry)>30 and len(truth.rows)>30
        if integrated:assert len(valid)>20,'insufficient valid processing'
        # A metadata failure must not discard complete motion/resource metrics.
        assert report['parameter_query_complete'],'estimator parameters not captured'
        report['result']='RECORDED_FOR_OFFLINE_SCORING'
    except BaseException as error:
        report['result']=f'FAIL: {type(error).__name__}: {error}'
        raise
    finally:
        if process is not None:
            if process.poll() is None:process.send_signal(signal.SIGINT)
            try:process.wait(timeout=25)
            except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
            report['launch_exit']=process.returncode
        if bag is not None:
            if bag.poll() is None:bag.send_signal(signal.SIGINT)
            try:bag.wait(timeout=15)
            except subprocess.TimeoutExpired:bag.kill();bag.wait(timeout=5)
            report['bag_exit']=bag.returncode;bag_log.close()
            if bag.returncode!=0:report['result']='FAIL_BAG_SHUTDOWN'
        log.close();text=(folder/'launch.log').read_text()
        started=re.findall(r'\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]',text)
        finished=re.findall(r'\[INFO\] \[([^\]]+)\]: process has finished cleanly',text)
        report['all_children_exited_cleanly']=bool(started) and {n for n,_ in started}==set(finished)
        report['surviving_child_pids']=[int(pid) for _,pid in started if Path('/proc',pid).exists()]
        if process is not None and (process.returncode!=0 or not report['all_children_exited_cleanly'] or report['surviving_child_pids']):
            report['result']='FAIL_SHUTDOWN'
        truth.save()
        if maps:maps.save()
        outputs={'measurements.json':report,'scan-results.json':scans,'receipts.json':receipts,
                 'imu-samples.json':imu_rows,'localization-health.json':localization_health,
                 'health-diagnostics.json':health,'resource-samples.json':resources.rows if resources else [],
                 'body-transforms.json':[[ns,t.transform.translation.x,t.transform.translation.y,t.transform.translation.z,
                     t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w] for ns,t in sorted(transforms.items())],
                 'odometry.json':[[ns,m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z,
                     m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w] for ns,m in sorted(odometry.items())],
                 'motion-commands.json':[[stamp(m),m.twist.linear.x,m.twist.angular.z] for m in commands]}
        for name,data in outputs.items():(folder/name).write_text(json.dumps(data,indent=2)+'\n')
        node.destroy_node();rclpy.try_shutdown()
    print(json.dumps(report,indent=2))
    assert report['result']=='RECORDED_FOR_OFFLINE_SCORING'


if __name__=='__main__':main()
