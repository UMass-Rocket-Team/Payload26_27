#!/usr/bin/env python3
"""Isolated actual Spin with D authority and unchanged C endpoint/stopped guards.

No FollowPath is sent. An existing bound route retains epoch validation only;
the fixture target is the captured body position and +/-90-degree heading.
Native truth and wheel states are recorder-only and scored after shutdown.
"""

import argparse
import json
import math
import hashlib
from pathlib import Path
import shutil
import subprocess
import time
from xml.etree import ElementTree as ET

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

from investigate_authority_sim import DiagnosticRig
from run_authority_sim import SimRig
from authority_fixture import AuthorizedActions, ROOT
from nav2_fixture_config import NAMESPACE
from rover_navigation.reference import Pose2, planar_pose, wrap
from rover_navigation.route import validate_bound_route
from rover_navigation.tracking import SegmentTracker


class PivotTracker(SegmentTracker):
    """Test-only entry into Spin; reuse original validity, stop and pose checks."""
    def __init__(self, session, route, config, direction):
        super().__init__(session, route, config)
        origin = route.reference.origin
        self.target = Pose2(origin.x, origin.y, wrap(origin.yaw + direction*math.pi/2))

    def begin(self, *, ros_ns, monotonic_ns):
        if self.phase != 'IDLE':
            raise ValueError('new tracker and explicit begin required')
        validate_bound_route(self.session, self.route, ros_ns=ros_ns, monotonic_ns=monotonic_ns)
        if self._feedback is None or not self._settled(self._feedback):
            raise ValueError('fresh initial stopped dwell required')
        super()._verify_pose(self.route.segments[0].path.odom_points[0])
        current = planar_pose(self._feedback.pose, self.session.config)
        self._action('spin', monotonic_ns, wrap(self.target.yaw-current.yaw))

    def _verify_pose(self, unused_route_endpoint):
        super()._verify_pose(self.target)

    def action_terminal(self, token, succeeded, *, monotonic_ns):
        expected = token == self.active_token
        super().action_terminal(token, succeeded, monotonic_ns=monotonic_ns)
        if expected and succeeded and self.phase == 'STOPPING':
            self._after_stop = 'complete'  # Isolated fixture has no next translation.


class PivotRig(DiagnosticRig):
    def __init__(self, folder, symmetric, cli_lifecycle, observer=None, distributed=False):
        super().__init__(folder, cli_lifecycle)
        self.symmetric = symmetric
        self.distributed = distributed
        snapshot = self.folder/'sources'
        snapshot.mkdir()
        files = [Path(__file__), ROOT/'launch/drivetrain_geometry.py', ROOT/'launch/robot_model.py',
                 ROOT/'launch/simulation/view_rover_launch.py', ROOT/'models/test_diff_drive_xacro.urdf',
                 ROOT/'launch/perception/ground_geometry.py', ROOT/'tests/navigation/authority_sim.launch.py',
                 ROOT/'tests/navigation/pivot_observer/observer.cpp', ROOT/'tests/navigation/pivot_observer/CMakeLists.txt',
                 ROOT/'src/rover_navigation/python/authority.py', ROOT/'src/rover_navigation/python/authority_ros.py',
                 ROOT/'src/rover_navigation/python/authority_tracking_ros.py', ROOT/'src/rover_navigation/python/reference.py',
                 ROOT/'src/rover_navigation/python/tracking.py', ROOT/'src/rover_control/cpp/command_gateway.cpp',
                 ROOT/'config/drivetrain/tracked_rover_controllers.yaml',
                 ROOT/'config/navigation/reference.yaml', ROOT/'config/navigation/tracking.yaml',
                 ROOT/'config/rover_control/cnc.yaml', ROOT/'config/sensors/imu.yaml', ROOT/'config/sensors/lidar.yaml']
        hashes = {}
        for path in files:
            dest = snapshot/path.relative_to(ROOT)
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, dest)
            hashes[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
        (snapshot/'manifest.json').write_text(json.dumps(hashes, indent=2)+'\n')
        self.observer_world = None
        if observer is not None:
            assert observer.is_file(), observer
            saved = self.folder/'libpivot_observer.so'
            shutil.copy2(observer, saved)
            world = ET.parse(ROOT/'worlds/rover_flat.sdf')
            ET.SubElement(world.getroot().find('world'), 'plugin', filename=str(saved.resolve()),
                          name='pivot_test::Observer')
            self.observer_world = self.folder/'observer-input/rover_flat.sdf'
            self.observer_world.parent.mkdir()
            world.write(self.observer_world, encoding='unicode')
            self.env['PIVOT_CONTACT_LOG'] = str(self.folder/'physics-contacts.csv')
        self.joint_states, self.wheel_odom = [], []
        self.node.create_subscription(JointState, '/joint_states', lambda m: self.joint_states.append(dict(
            stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
            names=list(m.name), position=list(m.position), velocity=list(m.velocity))), 100)
        self.node.create_subscription(Odometry, '/diff_drive_controller/odom', lambda m: self.wheel_odom.append(dict(
            stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
            frame=m.header.frame_id, child=m.child_frame_id,
            linear=[m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z],
            angular=[m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z])), 100)

    def spawn(self, command, name):
        if name == 'simulation':
            command = [*command, 'experimental_symmetric_drive:='+str(self.symmetric).lower()]
            command.append('experimental_distributed_drive:='+str(self.distributed).lower())
            if self.observer_world:
                command.append('world:='+str(self.observer_world))
        # No callback instrumentation for this physical comparison.
        return SimRig.spawn(self, command, name)

    def inspect(self):
        for stem, command in [('hardware-interfaces', ['ros2', 'control', 'list_hardware_interfaces']),
                              ('controller-parameters', ['ros2', 'param', 'dump', '/diff_drive_controller'])]:
            with (self.folder/(stem+'.log')).open('w') as log:
                process = subprocess.Popen(command, env=self.env, stdout=log, stderr=subprocess.STDOUT)
                try:
                    self.until(lambda: process.poll() is not None, 15)
                finally:
                    if process.poll() is None:
                        process.kill()
                    process.wait(timeout=3)
                assert process.returncode == 0, stem
        robot = ET.fromstring(self.description[-1])
        params = robot.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']/parameters")
        (self.folder/'effective-controllers.yaml').write_text(Path(params.text).read_text())
        commands = [j.get('name') for j in robot.findall('ros2_control/joint') if j.find('command_interface') is not None]
        count = robot.find("ros2_control/hardware/param[@name='rover_contact_count_per_side']")
        expected = 2*int(count.text) if self.distributed else (4 if self.symmetric else 2)
        assert len(commands) == expected
        interfaces = (self.folder/'hardware-interfaces.log').read_text()
        assert all(name+'/velocity [available] [claimed]' in interfaces for name in commands), interfaces

    def initial_ready(self):
        # Arrival of odometry is not evidence that its stopped dwell has passed.
        # Wait while disarmed; retain all original acquisition/receipt checks.
        try:
            self.session.check(ros_ns=self.now_ns, monotonic_ns=time.monotonic_ns())
        except ValueError:
            return False
        sample, since = self.session._sample, self.session._stationary_since
        dwell = round(self.session.config.stationary_dwell_s*1e9)
        return (since is not None and sample.stamp_ns-since[0] >= dwell
                and sample.receipt_ns-since[1] >= dwell)

    def save(self):
        super().save()
        for name in ('joint_states', 'wheel_odom'):
            if hasattr(self, name):
                (self.folder/(name+'.json')).write_text(json.dumps(getattr(self, name)))


def offline(folder, report):
    """Only called after rig.close(); no truth-derived quantity enters runtime."""
    from scipy.spatial.transform import Rotation
    raw = np.array(json.loads((folder/'native_poses.json').read_text()))
    if raw.size == 0 or 'origin' not in report:
        return dict(status='NO_PIVOT_MEASUREMENT')
    raw = raw[np.r_[True, np.diff(raw[:, 0]) > 0]]
    yaw = np.unwrap(Rotation.from_quat(raw[:, 4:]).as_euler('xyz')[:, 2])
    start, end = report['origin']['stamp_ns'], report['final_ros_ns']
    position = lambda stamp: np.array([np.interp(stamp, raw[:, 0], raw[:, i]) for i in (1, 2)])
    p0, p1 = position(start), position(end)
    dyaw = float(np.interp(end, raw[:, 0], yaw)-np.interp(start, raw[:, 0], yaw))
    use = (raw[:, 0] >= start) & (raw[:, 0] <= end)
    values, angles = raw[use], yaw[use]
    import importlib.util
    spec = importlib.util.spec_from_file_location('pivot_calibration', ROOT/'launch/localization/calibration.py')
    calibration = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(calibration)
    robot = ET.parse(folder/'model.urdf').getroot()
    for joint in robot.findall('joint'):
        if joint.get('type') == 'continuous':
            joint.set('type', 'fixed')
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    axles = {}
    for label, suffix in [('front', ''), ('rear', '_rear')]:
        offset = np.mean([calibration._base_to_sensor(joints, side+suffix+'_wheel')[:3, 3]
                          for side in ('left', 'right')], axis=0)
        trajectory = values[:, 1:4] + Rotation.from_quat(values[:, 4:]).apply(offset)
        axles[label] = dict(offset_m=offset.tolist(), max_displacement_m=float(
            np.linalg.norm(trajectory[:, :2]-trajectory[0, :2], axis=1).max()))
    return dict(status='MEASURED', body_displacement_m=float(np.linalg.norm(p1-p0)),
                body_max_displacement_m=float(np.linalg.norm(values[:, 1:3]-p0, axis=1).max()),
                yaw_change_rad=dyaw, heading_error_rad=abs(wrap(dyaw-report['direction']*math.pi/2)),
                axles=axles, native_samples=len(raw))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    drive = parser.add_mutually_exclusive_group()
    drive.add_argument('--symmetric-drive', action='store_true')
    drive.add_argument('--distributed-drive', action='store_true')
    parser.add_argument('--direction', type=int, choices=[-1, 1], default=1)
    parser.add_argument('--lifecycle-cli', action='store_true')
    parser.add_argument('--observer', type=Path, help='optional passive contact/physical link observer library')
    args = parser.parse_args()
    rig = PivotRig(args.output, args.symmetric_drive, args.lifecycle_cli, args.observer, args.distributed_drive)
    report = dict(status='INCOMPLETE', symmetric_drive=args.symmetric_drive, direction=args.direction,
                  distributed_drive=args.distributed_drive,
                  lifecycle='CLI diagnostic' if args.lifecycle_cli else 'original rclpy client')
    try:
        rig.start(start_actions=True)
        assert not rig.call('status')['armed']
        rig.inspect()
        rig.until(rig.initial_ready, rig.config.settle_timeout_s)
        route = rig.prepare()
        rig.port.destroy()
        rig.tracker = PivotTracker(rig.session, route, rig.config, args.direction)
        rig.port = AuthorizedActions(rig, NAMESPACE)
        rig.until(lambda: rig.tracker._feedback is not None and rig.tracker._settled(rig.tracker._feedback),
                  rig.config.settle_timeout_s)
        report['origin'] = dict(x=route.reference.origin.x, y=route.reference.origin.y,
                                yaw=route.reference.origin.yaw, stamp_ns=route.reference.stamp_ns)
        rig.begin()
        rig.until(lambda: rig.tracker.phase in ('COMPLETE', 'FAULT'), 25)
        report.update(status='PASS' if rig.tracker.phase == 'COMPLETE' else 'FAIL',
                      phase=rig.tracker.phase, reason=rig.tracker.reason,
                      final_ros_ns=rig.now_ns, stop_verified=rig.tracker.stop_verified,
                      estimated_position_error_m=math.hypot(rig.x-rig.tracker.target.x, rig.y-rig.tracker.target.y),
                      estimated_heading_error_rad=abs(wrap(rig.yaw-rig.tracker.target.yaw)),
                      target=vars(rig.tracker.target))
        rig.pump(.5)
        report['stop_verified_after_observation'] = rig.tracker.stop_verified
        report['action_results'] = rig.port.results
        report['authority_after'] = rig.call('status')
    except Exception as exc:
        report.update(status='FAIL', reason=str(exc), error_type=type(exc).__name__)
    finally:
        rig.close()
        report['offline'] = offline(rig.folder, report)
        (rig.folder/'pivot-summary.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    if report['status'] != 'PASS':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
