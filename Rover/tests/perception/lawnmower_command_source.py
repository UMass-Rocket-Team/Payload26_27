#!/usr/bin/env python3
"""Test launch prefix: follow fixed lawnmower checkpoints via canonical odom.

No perception/ground truth/avoidance input. Never installed as a production
executable. Reuses source timer, requests and the unchanged gateway limits.
"""
import json
import math
import os
from pathlib import Path
import sys

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
import rover_control.command_source as source
from rover_control.inputs import MotionCommand
from lawnmower_scenario import route,lane_request


def angle(value):return math.atan2(math.sin(value),math.cos(value))


class LawnScript:
    def __init__(self,node):
        self.node=node;self.phases=route()['phases'];self.index=0;self.entered=None
        self.started=None;self.origin=None;self.pose=None;self.events=[];self.finished=False
        self.folder=Path(os.environ['G2_RUN_ROOT']);self.outages=0;self.stale=False
        self.mode=os.environ.get('PERCEPTION_LAWNMOWER_DRIVER','position-feedback')
        self.subscription=node.create_subscription(Odometry,'/odom',self.receive,qos_profile_sensor_data)

    def receive(self,m):
        if m.header.frame_id!='odom' or m.child_frame_id!='base_link':return
        p=m.pose.pose.position;q=m.pose.pose.orientation
        values=[p.x,p.y,q.x,q.y,q.z,q.w]
        if not all(math.isfinite(v) for v in values):return
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.pose=(m.header.stamp.sec+m.header.stamp.nanosec/1e9,p.x,p.y,yaw)

    def save(self):
        (self.folder/'route-execution.json').write_text(json.dumps(dict(
            driver=self.mode+'; no obstacle avoidance or ground truth',
            origin_odom_xy_yaw=self.origin,events=self.events,finished=self.finished,
            stale_pose_outages=self.outages),indent=2)+'\n')

    def target(self,wall_now):
        now=self.node.get_clock().now().nanoseconds/1e9
        if self.finished:return MotionCommand()
        if self.pose is None or not -.05<=now-self.pose[0]<=.3:
            if not self.stale:self.outages+=1;self.stale=True;self.save()
            return MotionCommand()
        self.stale=False
        if self.started is None:
            self.started=now;self.origin=list(self.pose[1:]);self.entered=now
            self.node.get_logger().info(f'Experiment simulation-time window start_ns={round(now*1e9)}')
        phase=self.phases[self.index]
        goal=phase['goal_xy_yaw']
        # Express canonical odometry relative to its fixed initial SE(2), so
        # arbitrary odom origin does not change the prescribed relative path.
        _,x,y,yaw=self.pose;ox,oy,oyaw=self.origin;c,s=math.cos(oyaw),math.sin(oyaw)
        px=c*(x-ox)+s*(y-oy);py=-s*(x-ox)+c*(y-oy);heading=angle(yaw-oyaw)
        v=w=0.;done=False
        if phase['linear_mps']:
            if self.mode=='heading-script':
                done=now-self.entered>=phase['end_s']-phase['start_s']
                if not done:
                    v=phase['linear_mps'];w=max(-.35,min(.35,1.5*angle(goal[2]-heading)))
            else:v,w,done=lane_request(px,py,heading,goal)
        elif phase['angular_radps']:
            error=angle(goal[2]-heading);done=abs(error)<.02
            if not done:w=max(-.4,min(.4,1.5*error))
        else:done=now-self.entered>=phase['end_s']-phase['start_s']
        if done:
            self.events.append(dict(name=phase['name'],start_ns=round(self.entered*1e9),
                end_ns=round(now*1e9),goal_xy_yaw=goal,odom_relative_xy_yaw=[px,py,heading]))
            self.index+=1;self.entered=now
            if self.index==len(self.phases):
                self.finished=True
                self.node.get_logger().info('Approach simulation-time script complete')
                self.node.get_logger().info(f'Experiment simulation-time window end_ns={round(now*1e9)}')
            self.save()
            return MotionCommand()
        return MotionCommand(linear_mps=v,angular_radps=w)


class LawnCommandSource(source.CommandSource):
    def __init__(self):
        super().__init__()
        if not self.get_parameter('use_sim_time').value:raise ValueError('Simulation-only lawnmower fixture')
        self.script=LawnScript(self)
        self.get_logger().info('Test-only lawnmower waypoint tracking uses canonical /odom, no perception or ground truth')


if __name__=='__main__':
    assert len(sys.argv)>1 and sys.argv[1].endswith('/command_source')
    source.CommandSource=LawnCommandSource;source.main(args=sys.argv[1:])
