#!/usr/bin/env python3
"""Test-only straight-line capture; native data is recorded, never used for control."""
import argparse
import hashlib
import json
import os
import platform
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid
from xml.etree import ElementTree as ET

import psutil
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import String
from ament_index_python.packages import get_package_prefix
from gz.transport13 import Node as GzNode
from gz.msgs10.imu_pb2 import IMU

ROVER = Path(__file__).resolve().parents[2]


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--tau', default='off')
    p.add_argument('--order', type=int, choices=[1, 2], default=1)
    p.add_argument('--phase-ms', type=int, default=0, choices=range(10))
    p.add_argument('--domain', type=int, default=216)
    args = p.parse_args()
    folder = args.output.resolve(); folder.mkdir(parents=True, exist_ok=False)
    (folder/'tmp').mkdir()
    # Freeze reproducible inputs before starting any process; never overwrite
    # another recording's binaries, source, manifests or data.
    files = [*Path(__file__).parent.glob('*.py'), Path(__file__).parent/'README.md',
             *Path(__file__).parent.glob('observer/*'),
             *ROVER.joinpath('src/rover_sim_response').glob('*'),
             *ROVER.joinpath('models').rglob('*.xacro'), ROVER/'models/test_diff_drive_xacro.urdf',
             *ROVER.joinpath('config/sensors').glob('*.yaml'),
             ROVER/'config/drivetrain/tracked_rover_controllers.yaml',
             ROVER/'config/rover_control/cnc.yaml', ROVER/'launch/robot_model.py',
             ROVER/'launch/simulation/view_rover_launch.py', ROVER/'launch/simulation/lidar_world.py',
             ROVER/'src/rover_control/cpp/command_gateway.cpp', ROVER/'src/rover_control/cpp/motion.hpp',
             ROVER/'install/rover_sim_response/lib/librover_sim_response.so',
             ROVER/'artifacts/motor-response/observer-build/libmotor_response_observer.so']
    manifest = {}
    for path in files:
        if not path.is_file(): continue
        relative = path.relative_to(ROVER)
        target = folder/'inputs'/relative; target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
        manifest[str(relative)] = hashlib.sha256(target.read_bytes()).hexdigest()
    (folder/'source-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    (folder/'source.diff').write_bytes(subprocess.run(['git','diff','--binary'], cwd=ROVER, capture_output=True, check=True).stdout)
    (folder/'versions.txt').write_text(platform.platform()+'\n'+subprocess.run(
        ['dpkg-query','-W','ros-jazzy-gz-ros2-control','ros-jazzy-controller-manager',
         'ros-jazzy-gz-sim-vendor','ros-jazzy-ros-gz-bridge'], capture_output=True, text=True, check=True).stdout)
    tree = ET.parse(ROVER/'worlds/rover_flat.sdf')
    world = tree.getroot().find('world')
    observer = ROVER/'artifacts/motor-response/observer-build/libmotor_response_observer.so'
    assert observer.is_file()
    ET.SubElement(world, 'plugin', filename=str(observer), name='motor_response::Observer')
    scene = folder/'scene.sdf'; tree.write(scene)
    env = {**os.environ, 'ROS_DOMAIN_ID': str(args.domain),
           'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
           'GZ_PARTITION': 'motor-response-'+uuid.uuid4().hex,
           'TMPDIR': str(folder/'tmp'), 'ROS_LOG_DIR': str(folder/'ros-logs'),
           'G2_REAL_GZ': shutil.which('gz'), 'G2_SEED': '42', 'G2_RUN_ROOT': str(folder),
           'PERCEPTION_CONTROLLED_WORLD': '1', 'LIBGL_ALWAYS_SOFTWARE': '1',
           'MOTOR_RESPONSE_PHYSICS_LOG': str(folder/'physics.csv'),
           'MOTOR_RESPONSE_WRITE_LOG': str(folder/'actuator.csv')}
    env['PATH'] = str(ROVER/'tests/localization/fixtures/headless-bin')+os.pathsep+env['PATH']
    for key in ['DISPLAY', 'WAYLAND_DISPLAY']: env.pop(key, None)
    for key in ['ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION']:
        os.environ[key] = env[key]
    rclpy.init()
    node = rclpy.create_node('motor_response_capture', parameter_overrides=[Parameter('use_sim_time', value=True)])
    state = dict(clock=0)
    data = {k: [] for k in ['imu', 'native_imu', 'joint_states', 'wheel_odom',
                            'requests', 'downstream', 'clock', 'lidar', 'events', 'resources']}
    def clock(m):
        state['clock'] = ns(m.clock); data['clock'].append([state['clock'], time.monotonic_ns()])
    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    def imu(m):
        data['imu'].append([ns(m.header.stamp), *[getattr(m.linear_acceleration, k) for k in 'xyz'],
                            *[getattr(m.orientation, k) for k in 'xyzw'],
                            *[getattr(m.angular_velocity, k) for k in 'xyz'], time.monotonic_ns()])
    node.create_subscription(Imu, '/imu/data', imu, qos_profile_sensor_data)
    native = GzNode()
    def native_imu(m):
        data['native_imu'].append([m.header.stamp.sec*10**9+m.header.stamp.nsec,
            *[getattr(m.linear_acceleration, k) for k in 'xyz'],
            *[getattr(m.orientation, k) for k in 'xyzw'],
            *[getattr(m.angular_velocity, k) for k in 'xyz'], time.monotonic_ns()])
    assert native.subscribe(IMU, '/imu/data', native_imu)
    def joints(m):
        data['joint_states'].append([ns(m.header.stamp), list(m.name), list(m.position), list(m.velocity)])
    node.create_subscription(JointState, '/joint_states', joints, qos_profile_sensor_data)
    def odom(m):
        data['wheel_odom'].append([ns(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                                   m.twist.twist.linear.x, m.twist.twist.angular.z])
    node.create_subscription(Odometry, '/diff_drive_controller/odom', odom, qos_profile_sensor_data)
    node.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
        lambda m: data['downstream'].append([ns(m.header.stamp), m.twist.linear.x, m.twist.angular.z,
                                             state['clock'], time.monotonic_ns()]), 100)
    node.create_subscription(PointCloud2, '/lidar/points',
        lambda m: data['lidar'].append([ns(m.header.stamp), m.width*m.height]), qos_profile_sensor_data)
    node.create_subscription(String, '/robot_description',
        lambda m: (folder/'model.urdf').write_text(m.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher = node.create_publisher(TwistStamped, '/rover/cmd_vel', 10)
    processes = {}; handles = []; known = {}
    report = dict(result='INCOMPLETE', tau=args.tau, order=args.order, phase_ms=args.phase_ms,
                  note='100 Hz raw IMU, 1 ms physics, stock LiDAR. No estimator/perception running. Native data offline only.',
                  commands={}, process_exits={})
    def start(name, command):
        report['commands'][name] = command
        handle = (folder/(name+'.log')).open('w'); handles.append(handle)
        proc = subprocess.Popen(command, env=env, stdin=subprocess.DEVNULL, stdout=handle,
                                stderr=subprocess.STDOUT, start_new_session=True)
        processes[name] = proc
        return proc
    last_resource = 0
    def spin(seconds=.005):
        nonlocal last_resource
        rclpy.spin_once(node, timeout_sec=seconds)
        assert processes['simulation'].poll() is None, 'simulation exited early'
        if time.monotonic()-last_resource >= .5:
            last_resource = time.monotonic(); rows = []
            for proc in psutil.Process().children(recursive=True):
                try:
                    key = (proc.pid, proc.create_time())
                    if key not in known: known[key] = proc; proc.cpu_percent()
                    rows.append([proc.pid, proc.name(), known[key].cpu_percent(), proc.memory_info().rss])
                except psutil.Error: pass
            data['resources'].append([state['clock'], time.monotonic_ns(), rows])
    def until(predicate, timeout=45):
        deadline = time.monotonic()+timeout
        while not predicate():
            if time.monotonic() > deadline: raise TimeoutError('capture deadline')
            spin()
    def event(name):
        data['events'].append(dict(name=name, stamp_ns=state['clock'], receipt_ns=time.monotonic_ns()))
    wall_start = time.monotonic()
    try:
        start('simulation', ['ros2', 'launch', str(ROVER/'launch/simulation/view_rover_launch.py'),
            'world:='+str(scene), 'imu_enabled:=true', 'lidar_enabled:=true',
            'experimental_motor_response_tau_s:='+args.tau,
            'experimental_motor_response_order:='+str(args.order)])
        until(lambda: len(data['imu']) > 40 and len(data['lidar']) >= 5)
        if args.tau != 'off':
            assert (folder/'actuator.csv').exists(), 'response plugin did not load; no experiment permitted'
        spawner = start('spawner', [str(Path(get_package_prefix('controller_manager'))/'lib/controller_manager/spawner'),
            'joint_state_broadcaster', 'diff_drive_controller', '--controller-manager-timeout', '25'])
        until(lambda: spawner.poll() is not None)
        assert spawner.returncode == 0, 'spawner failed'
        gateway = start('gateway', [str(Path(get_package_prefix('rover_control'))/'lib/rover_control/command_gateway'),
            '--ros-args', '--params-file', str(ROVER/'config/rover_control/cnc.yaml'),
            '-p', 'use_sim_time:=true'])
        until(lambda: len(data['downstream']) > 5 and data['joint_states'])
        assert gateway.poll() is None
        report['downstream_publishers'] = [e.node_name for e in node.get_publishers_info_by_topic('/diff_drive_controller/cmd_vel')]
        assert report['downstream_publishers'] == ['command_gateway']
        # Timings depend only on simulation clock, never pose or measured speed.
        begin = ((state['clock']//10**9)+2)*10**9+args.phase_ms*10**6
        report['begin_ns'] = begin
        schedule = [('settle', 0., 1.), ('forward_start', .3, 3.), ('forward_stop', 0., 2.),
                    ('reverse_start', -.3, 3.), ('reverse_stop', 0., 2.),
                    ('source_timeout_start', .2, 2.), ('source_silence', None, 1.5),
                    ('controller_timeout_start', .2, 2.), ('controller_silence', None, 1.5)]
        report['schedule'] = schedule
        next_publish = begin; elapsed = 0; previous = None
        duration_ns = round(sum(s[2] for s in schedule)*1e9)
        until(lambda: state['clock'] >= begin)
        event('recording_begin'); active_wall = time.monotonic()
        while state['clock'] < begin+duration_ns:
            spin()
            t = (state['clock']-begin)/1e9
            elapsed = 0
            for label, value, duration in schedule:
                if t < elapsed+duration: break
                elapsed += duration
            if label != previous:
                event(label); previous = label
                if label == 'controller_silence':
                    os.killpg(gateway.pid, signal.SIGINT)
            if state['clock'] >= next_publish:
                next_publish = begin+((state['clock']-begin)//50_000_000+1)*50_000_000
                if value is not None:
                    msg = TwistStamped(); msg.header.stamp = node.get_clock().now().to_msg()
                    msg.header.frame_id = 'base_link'; msg.twist.linear.x = value
                    publisher.publish(msg)
                    data['requests'].append([ns(msg.header.stamp), value, 0., time.monotonic_ns()])
        event('recording_end')
        report.update(end_ns=state['clock'], active_wall_seconds=time.monotonic()-active_wall,
                      result='DRAINING')
        # Drain acquisition beyond the exact end boundary; a clock callback can
        # precede the IMU callback with the same timestamp. Keep this tail too.
        until(lambda: data['imu'][-1][0] >= begin+duration_ns+100_000_000, timeout=5)
        report['result'] = 'CAPTURE_COMPLETE'
    except BaseException as exc:
        report['result'] = 'CAPTURE_FAILED'
        report['error'] = repr(exc)
        raise
    finally:
        # Snapshot exact run descendants before launch tears down isolated groups.
        owned = psutil.Process().children(recursive=True)
        for name, proc in reversed(list(processes.items())):
            if proc.poll() is None:
                try: os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError: pass
        for name, proc in processes.items():
            try: proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL); proc.wait()
            report['process_exits'][name] = proc.returncode
        remaining = []
        for proc in owned:
            try:
                if proc.is_running() and proc.status() != psutil.STATUS_ZOMBIE:
                    remaining.append(proc.pid); proc.kill()
            except psutil.Error: pass
        report['forced_cleanup_pids'] = remaining
        report['wall_seconds_including_startup_cleanup'] = time.monotonic()-wall_start
        for handle in handles: handle.close()
        for key, rows in data.items(): (folder/(key+'.json')).write_text(json.dumps(rows)+'\n')
        (folder/'capture.json').write_text(json.dumps(report, indent=2)+'\n')
        node.destroy_node(); rclpy.shutdown()
    print(json.dumps(report, indent=2))


if __name__ == '__main__': main()
