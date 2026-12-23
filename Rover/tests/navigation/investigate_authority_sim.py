#!/usr/bin/env python3
"""D diagnostic runner: original strict guards, full upstream twist and clocks.

Optional CLI lifecycle calls isolate a failed in-process service reply; they
use the same ROS services, and do not alter Nav2 or authority configuration.
Truth remains recorder-only. No diagnostic is promoted to a default here.
"""

import argparse
import json
from pathlib import Path
import shlex
import subprocess
import time

from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data

from run_authority_sim import SimRig, ROOT
from nav2_fixture_config import NAMESPACE


class DiagnosticRig(SimRig):
    def __init__(self, folder, cli_lifecycle):
        super().__init__(folder)
        self.cli_lifecycle = cli_lifecycle
        self.lifecycle_trace, self.upstream, self.imu, self.source_publications = [], [], [], []
        self.env['D_SELECTOR_TRACE'] = str(self.folder)
        self.node.create_subscription(Odometry,'/localization/imu_odometry',self.enriched,100)
        self.node.create_subscription(Imu,'/imu/data',self.imu_received,qos_profile_sensor_data)

    def spawn(self, command, name):
        if name == 'simulation':
            command = [*command[:2], '--launch-prefix',
                       'python3 '+shlex.quote(str(ROOT/'tests/navigation/trace_authority_selector.py')),
                       '--launch-prefix-filter','command_selector',*command[2:]]
        return super().spawn(command,name)

    def enriched(self, message):
        v,w = message.twist.twist.linear,message.twist.twist.angular
        self.upstream.append(dict(stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
            frame=message.header.frame_id,child=message.child_frame_id,
            linear=[v.x,v.y,v.z],angular=[w.x,w.y,w.z]))

    def imu_received(self, message):
        a,w = message.linear_acceleration,message.angular_velocity
        self.imu.append(dict(stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
            linear_acceleration=[a.x,a.y,a.z],angular_velocity=[w.x,w.y,w.z]))

    def send(self, source, v, w=0., **kwargs):
        self.source_publications.append(dict(monotonic_ns=time.monotonic_ns(),ros_ns=self.now_ns,
                                            actual_clock=self.node.get_clock().now().nanoseconds,source=source,v=v,w=w))
        super().send(source,v,w,**kwargs)

    def cli(self, arguments):
        number=len(self.lifecycle_trace)
        path=self.folder/f'lifecycle-cli-{number}.log'
        command=['ros2','lifecycle',*arguments,NAMESPACE+'/controller_server']
        # ros2 lifecycle set requires NODE TRANSITION, get only NODE.
        if arguments[0]=='set':
            command=['ros2','lifecycle','set',NAMESPACE+'/'+arguments[1],arguments[2]]
        elif len(arguments)>1:
            command=['ros2','lifecycle','get',NAMESPACE+'/'+arguments[1]]
        with path.open('w') as log:
            process=subprocess.Popen(command,env=self.env,stdout=log,stderr=subprocess.STDOUT)
            end=time.monotonic()+15
            while process.poll() is None and time.monotonic()<end:
                self.pump(.02)
            if process.poll() is None:
                process.kill()
                process.wait(timeout=3)
        row=dict(command=command,returncode=process.returncode,output=path.read_text(),ros_ns=self.now_ns)
        self.lifecycle_trace.append(row)
        return row

    def transition(self, server, transition, check=True):
        if self.cli_lifecycle:
            label={1:'configure',3:'activate',4:'deactivate',2:'cleanup'}[transition]
            response=self.cli(['set',server,label])
            assert response['returncode']==0 and 'Transitioning successful' in response['output'],response
            state=self.cli(['get',server])
            expected={1:'inactive',3:'active',4:'inactive',2:'unconfigured'}[transition]
            assert state['returncode']==0 and expected+' [' in state['output'],state
            return
        try:
            super().transition(server,transition,check)
            self.lifecycle_trace.append(dict(server=server,transition=transition,result='ACKNOWLEDGED'))
        except Exception as exc:
            self.lifecycle_trace.append(dict(server=server,transition=transition,result='FAILED',reason=str(exc)))
            # Query only: never resend a state mutation after an ambiguous reply.
            self.cli(['get',server])
            raise

    def save(self):
        super().save()
        for name in ('lifecycle_trace','upstream','imu','source_publications'):
            if hasattr(self,name):
                (self.folder/(name+'.json')).write_text(json.dumps(getattr(self,name)))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--route',action='store_true')
    parser.add_argument('--lifecycle-cli',action='store_true')
    parser.add_argument('--startup-only',action='store_true',help='exercise lifecycle transport without arming motion')
    args=parser.parse_args()
    rig=DiagnosticRig(args.output,args.lifecycle_cli)
    report=dict(status='INCOMPLETE',lifecycle='CLI' if args.lifecycle_cli else 'original rclpy client')
    try:
        rig.start(start_actions=args.route or args.startup_only)
        if args.startup_only:
            report.update(status='STARTUP_OBSERVED',authority=rig.call('status'))
        elif args.route:
            route=rig.prepare()
            (rig.folder/'route-origin.json').write_text(json.dumps(dict(
                x=route.reference.origin.x,y=route.reference.origin.y,yaw=route.reference.origin.yaw,stamp_ns=route.reference.stamp_ns)))
            rig.begin()
            rig.until(lambda:rig.tracker.phase in ('COMPLETE','FAULT'),150)
            report.update(status=rig.tracker.phase,reason=rig.tracker.reason,stop_verified=rig.tracker.stop_verified)
            rig.pump(.4)
        else:
            rig.arm_source('scripted')
            rig.stream('scripted',.15,0.,2.)
            report.update(status='COLLECTED',authority=rig.call('status'))
            rig.call('revoke')
            rig.pump(1.)
    except Exception as exc:
        report.update(status='DIAGNOSTIC_FAILURE',reason=str(exc))
        raise
    finally:
        rig.close()
        (rig.folder/'diagnostic-summary.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
