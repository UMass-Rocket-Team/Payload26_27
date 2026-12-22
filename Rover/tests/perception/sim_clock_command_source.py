#!/usr/bin/env python3
"""Test launch prefix: time only the scripted sequence with the ROS sim clock.

Original source timer, stamped requests, gateway limits and timeout remain.
No pose/ground-truth input. Never installed as a production executable.
"""
import sys

import rover_control.command_source as source


class SimClockScript:
    def __init__(self,node,script):
        self.node,self.script=node,script
        self.started=None; self.finished=False

    def target(self,wall_now):
        now=self.node.get_clock().now().nanoseconds/1e9
        if self.started is None:
            self.started=now
            self.node.get_logger().info(f'Experiment simulation-time window start_ns={round(now*1e9)}')
        result=self.script.target(now)
        if not self.finished and now-self.started>=sum(s.duration_sec for s in self.script.steps):
            self.finished=True
            self.node.get_logger().info('Approach simulation-time script complete')
            self.node.get_logger().info(f'Experiment simulation-time window end_ns={round(now*1e9)}')
        return result


class SimClockCommandSource(source.CommandSource):
    def __init__(self):
        super().__init__()
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Approach fixture requires use_sim_time')
        self.script=SimClockScript(self,self.script)
        self.get_logger().info('Approach test-only script uses simulation time')


if __name__=='__main__':
    # ros2 launch --launch-prefix appends the original executable and ROS args.
    assert len(sys.argv)>1 and sys.argv[1].endswith('/command_source')
    source.CommandSource=SimClockCommandSource
    source.main(args=sys.argv[1:])
