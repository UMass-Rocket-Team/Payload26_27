#!/usr/bin/env python3
"""Passive D delivery trace with active Nav2 servers and authority disarmed.

No action, arm, sensor pacing or runtime guard changes. Acquisition and receipt
times are recorded independently at native and ROS observers. This is a
diagnostic, not a motion prerequisite or replacement for the strict gate.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import time
import os
import sys

from gz.msgs10.clock_pb2 import Clock as GzClock
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked as GzCloud
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy

from run_wheel_aid_gate import WheelRig


class DeliveryRig(WheelRig):
    def __init__(self, *args, clock_bridge_prefix=None, clock_publisher_reliability=None,
                 sample_clock_thread=False, clock_publication_mode=None, capture_blocked_stack=False,
                 clock_builtin_transports=None, clock_participant_profile=None,
                 imu_publication_probe=None, imu_participant_profile=None, lidar_publication_probe=None,
                 lidar_participant_profile=None, intake_probe=None, estimator_participant_profile=None):
        assert not estimator_participant_profile or (intake_probe and imu_participant_profile and
            lidar_participant_profile and clock_participant_profile)
        assert not (lidar_participant_profile or intake_probe) or clock_bridge_prefix
        self.native_clocks, self.ros_clocks = [], []
        self.native_clouds = []
        self.clock_bridge_prefix = clock_bridge_prefix.resolve() if clock_bridge_prefix else None
        assert clock_publisher_reliability is None or self.clock_bridge_prefix
        self.clock_publisher_reliability = clock_publisher_reliability
        assert not sample_clock_thread or self.clock_bridge_prefix
        self.sample_clock_thread = sample_clock_thread
        assert not capture_blocked_stack or sample_clock_thread
        self.capture_blocked_stack = capture_blocked_stack
        assert not imu_publication_probe or sample_clock_thread
        self.imu_publication_probe = imu_publication_probe
        self.imu_participant_profile = imu_participant_profile
        assert not lidar_publication_probe or sample_clock_thread
        self.lidar_publication_probe = lidar_publication_probe
        assert not imu_participant_profile or (self.clock_bridge_prefix and imu_participant_profile.is_file())
        assert clock_publication_mode is None or self.clock_bridge_prefix
        assert clock_builtin_transports is None or self.clock_bridge_prefix
        assert clock_participant_profile is None or self.clock_bridge_prefix
        if clock_participant_profile:
            assert clock_participant_profile.is_file(), clock_participant_profile
        self._clock_endpoints_saved = False
        super().__init__(*args)
        assert self.native.subscribe(GzClock, '/clock', self.native_clock)
        assert self.native.subscribe(GzCloud, '/lidar/scan/points', self.native_cloud)
        self.node.create_subscription(Clock, '/clock', self.ros_clock,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        shutil.copy2(__file__, self.folder/'delivery-diagnostic.py')
        if self.clock_bridge_prefix:
            from clock_bridge_trial import configure_clock_bridge
            configure_clock_bridge(self, clock_participant_profile=clock_participant_profile,
                clock_publisher_reliability=clock_publisher_reliability,
                clock_publication_mode=clock_publication_mode,
                clock_builtin_transports=clock_builtin_transports,
                sample_clock_thread=sample_clock_thread,
                capture_blocked_stack=capture_blocked_stack,
                imu_publication_probe=imu_publication_probe,
                imu_participant_profile=imu_participant_profile,
                lidar_publication_probe=lidar_publication_probe,
                lidar_participant_profile=lidar_participant_profile, intake_probe=intake_probe,
                estimator_participant_profile=estimator_participant_profile)

    def spawn(self, command, name):
        if name == 'simulation' and self.clock_bridge_prefix:
            command = [*command[:2], str(self.clock_authority), *command[3:]]
        process = super().spawn(command, name)
        if name == 'simulation' and self.sample_clock_thread:
            super().spawn([sys.executable,str(self.folder/'clock-thread-sampler.py'),str(self.folder),
                           *(['--capture-blocked-stack'] if self.capture_blocked_stack else [])],
                          'clock_thread_sampler')
            if self.imu_publication_probe:
                super().spawn([sys.executable,str(self.folder/'clock-thread-sampler.py'),str(self.folder),
                               '--trace-stem','imu-publish'],'imu_thread_sampler')
            if self.lidar_publication_probe:
                super().spawn([sys.executable,str(self.folder/'clock-thread-sampler.py'),str(self.folder),
                               '--trace-stem','lidar-publish'],'lidar_thread_sampler')
        return process

    def pump(self, duration, check=True):
        try:
            super().pump(duration, check=check)
        finally:
            if not self._clock_endpoints_saved:
                self._clock_endpoints_saved = self.clock_endpoints('clock-endpoints-initial')

    def record_native_imu(self, message):
        receipt = time.monotonic_ns()
        super().record_native_imu(message)
        self.native_imu[-1]['receipt_ns'] = receipt

    def imu_received(self, message):
        receipt = time.monotonic_ns()
        super().imu_received(message)
        self.imu[-1].update(receipt_ns=receipt, ros_ns=self.node.get_clock().now().nanoseconds)

    def native_clock(self, message):
        self.native_clocks.append(dict(stamp_ns=message.sim.sec*10**9+message.sim.nsec,
                                       receipt_ns=time.monotonic_ns()))

    def ros_clock(self, message):
        self.ros_clocks.append(dict(stamp_ns=message.clock.sec*10**9+message.clock.nanosec,
                                    receipt_ns=time.monotonic_ns()))

    def native_cloud(self, message):
        self.native_clouds.append(dict(stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nsec,
                                       receipt_ns=time.monotonic_ns()))

    def cloud(self, message):
        receipt = time.monotonic_ns()
        super().cloud(message)
        self.cloud_manifest[-1].update(receipt_ns=receipt,ros_ns=self.node.get_clock().now().nanoseconds)

    def save(self):
        super().save()
        for name in ('native_clocks', 'ros_clocks', 'native_clouds'):
            (self.folder/(name+'.json')).write_text(json.dumps(getattr(self, name)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--estimator-prefix', type=Path, required=True)
    parser.add_argument('--estimator-source', type=Path, required=True)
    parser.add_argument('--observer', type=Path, required=True)
    parser.add_argument('--clock-bridge-prefix', type=Path,
                        help='isolated instrumented bridge; changes only the clock process in this trial')
    parser.add_argument('--clock-publisher-reliability', choices=['reliable','best_effort'],
                        help='opt-in diagnostic override; requires isolated clock bridge')
    parser.add_argument('--sample-clock-thread', action='store_true',
                        help='requires bridge with callback TID instrumentation; passive Linux thread sampler')
    parser.add_argument('--clock-publication-mode', choices=['SYNCHRONOUS','ASYNCHRONOUS'],
                        help='opt-in clock-process-only Fast DDS mode; requires isolated bridge')
    parser.add_argument('--capture-blocked-stack', action='store_true',
                        help='diagnostic only: one debugger attachment after a measured sleeping publish span')
    parser.add_argument('--clock-builtin-transports',choices=['DEFAULT','UDPv4'],
                        help='diagnostic counterfactual only, scoped to the isolated clock process')
    parser.add_argument('--clock-participant-profile',type=Path,
                        help='review candidate only: clock process SYSTEM_DEFAULT discovery and explicit XML profile')
    parser.add_argument('--imu-publication-probe',type=Path,
                        help='read-only rcl_publish interposer; requires --sample-clock-thread')
    parser.add_argument('--imu-participant-profile',type=Path,
                        help='separate review candidate: IMU-process-only XML transport/discovery profile')
    parser.add_argument('--lidar-participant-profile',type=Path)
    parser.add_argument('--estimator-participant-profile', type=Path,
                        help='trial-local Point-LIO participant only, requires intake timing and all bridge profiles')
    parser.add_argument('--intake-probe',type=Path)
    parser.add_argument('--aiding-off',action='store_true',help='disarmed aiding-off diagnostic control')
    parser.add_argument('--lidar-publication-probe',type=Path,
                        help='read-only cloud rcl_publish interposer; preserves installed LiDAR policy and QoS')
    parser.add_argument('--collection-wall-s',type=int,choices=(15,60),default=15,
                        help='diagnostic observation duration only; never changes estimator freshness/deadline limits')
    args = parser.parse_args()
    rig = DeliveryRig(args.output, args.estimator_prefix, not args.aiding_off, args.observer, args.estimator_source,
                      clock_bridge_prefix=args.clock_bridge_prefix,
                      clock_publisher_reliability=args.clock_publisher_reliability,
                      sample_clock_thread=args.sample_clock_thread,
                      clock_publication_mode=args.clock_publication_mode,
                      capture_blocked_stack=args.capture_blocked_stack,
                      clock_builtin_transports=args.clock_builtin_transports,
                      clock_participant_profile=args.clock_participant_profile,
                      imu_publication_probe=args.imu_publication_probe,
                      imu_participant_profile=args.imu_participant_profile,
                      lidar_publication_probe=args.lidar_publication_probe,
                      lidar_participant_profile=args.lidar_participant_profile, intake_probe=args.intake_probe,
                      estimator_participant_profile=args.estimator_participant_profile)
    report = dict(status='INCOMPLETE', stage='disarmed_delivery_diagnostic',
                  collection_wall_s=args.collection_wall_s, phases=[], candidate=not args.aiding_off,
                  source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    try:
        rig.start(start_actions=True)
        rig.inspect()
        assert not rig.call('status')['armed']
        report['clock_publishers'] = [dict(node=i.node_name, namespace=i.node_namespace,
            gid=list(i.endpoint_gid)) for i in rig.node.get_publishers_info_by_topic('/clock')]
        report['phases'].append(dict(name='diagnostic_start', ros_ns=rig.now_ns,
                                     receipt_ns=time.monotonic_ns()))
        rig.pump(report['collection_wall_s'])
        assert not rig.call('status')['armed'] and not rig.requests
        report['phases'].append(dict(name='diagnostic_end', ros_ns=rig.now_ns,
                                     receipt_ns=time.monotonic_ns()))
        report['status'] = 'COLLECTED'
    except Exception as exc:
        report.update(status='FAILED', reason=str(exc), error_type=type(exc).__name__,
                      failure_receipt_ns=time.monotonic_ns())
    finally:
        rig.audit_clock_process()
        if args.imu_publication_probe or args.imu_participant_profile:
            rig.audit_clock_process('rover_imu_bridge','imu-publish')
        if args.intake_probe:
            rig.audit_clock_process('rover_point_lio','intake')
        if args.lidar_publication_probe or args.lidar_participant_profile:
            rig.audit_clock_process('rover_lidar_bridge','lidar-publish')
        rig.clock_endpoints('clock-endpoints-final')
        rig.clock_endpoints('lidar-endpoints-final','/lidar/points')
        rig.native.unsubscribe('/clock')
        rig.native.unsubscribe('/imu/data')
        rig.native.unsubscribe('/lidar/scan/points')
        try:
            rig.close()
        except Exception as exc:
            report.update(status='FAILED', cleanup_error=str(exc), cleanup_error_type=type(exc).__name__)
        finally:
            (rig.folder/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
            print(json.dumps(report, indent=2))
    if report['status'] != 'COLLECTED':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
