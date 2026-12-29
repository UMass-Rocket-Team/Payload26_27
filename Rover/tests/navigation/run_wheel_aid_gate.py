#!/usr/bin/env python3
"""Bounded D wheel-aid gate. No whole-route mode; truth is recorder/offline only."""
import argparse
from dataclasses import replace
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import time
from xml.etree import ElementTree as ET

from gz.msgs10.imu_pb2 import IMU
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2
from controller_manager_msgs.srv import ListHardwareInterfaces
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
from rosidl_runtime_py.convert import message_to_ordereddict
import yaml

from run_authority_pivot import PivotRig, PivotTracker, ROOT
from rover_navigation.route_config import load_route_config
from rover_navigation.tracking import SegmentTracker


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def thread_snapshot(proc):
    """Require a complete task listing despite short-lived worker exits."""
    missing = []
    for _ in range(3):
        try:
            tasks = list((proc/'task').iterdir())
            names = {t.name: (t/'comm').read_text().strip() for t in tasks}
            waits = {t.name: (t/'wchan').read_text() for t in tasks}
            if proc.name in names:
                return dict(thread_names=names, threads=waits, transient_task_errors=missing)
            missing.append('process leader missing')
        except (FileNotFoundError, ProcessLookupError) as exc:
            missing.append(str(exc))
    raise RuntimeError(f'incomplete task audit for {proc}: {missing}')


class WheelRig(PivotRig):
    def __init__(self, folder, prefix, candidate, observer, estimator_source, *,
                 clock_bridge_prefix=None, clock_participant_profile=None,
                 imu_participant_profile=None, lidar_participant_profile=None, estimator_participant_profile=None,
                 track_clock_wait=False, lane_prototype=False):
        self.lane_prototype = lane_prototype
        self.track_clock_wait = track_clock_wait
        if track_clock_wait:
            assert all((clock_bridge_prefix, clock_participant_profile, imu_participant_profile,
                        lidar_participant_profile, estimator_participant_profile))
        self._wheel_clock_trial = False
        assert clock_participant_profile is None or clock_bridge_prefix
        self.full_odometry, self.canonical_odometry, self.native_imu, self.cloud_manifest = [], [], [], []
        self._simulation_log_offset, self._closing = 0, False
        super().__init__(folder, False, False, distributed=True)
        self.filter_prefix = prefix.resolve()
        self.candidate = candidate
        self.estimator_source = estimator_source.resolve()
        binary = self.filter_prefix/'lib/point_lio/pointlio_mapping'
        assert binary.is_file(), binary
        assert (self.estimator_source/'src/rover_wheel_runtime.cpp').is_file()
        shutil.copy2(binary, self.folder/'pointlio_mapping')
        for relative in ('CMakeLists.txt', 'src/laserMapping.cpp', 'src/Estimator.cpp', 'src/Estimator.h',
                         'src/rover_wheel_runtime.cpp', 'include/rover_wheel_runtime.hpp',
                         'include/rover_wheel_measurement.hpp', 'include/rover_scan_motion.hpp',
                         'include/rover_input_admission.hpp'):
            dest = self.folder/'estimator-sources'/relative
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(self.estimator_source/relative, dest)
        self.env['AMENT_PREFIX_PATH'] = str(self.filter_prefix)+os.pathsep+self.env['AMENT_PREFIX_PATH']
        self.imu_config = self.folder/'imu.yaml'
        cfg = yaml.safe_load((ROOT/'config/sensors/imu.yaml').read_text())
        cfg['sensor']['update_rate_hz'] = 1000.
        self.imu_config.write_text(yaml.safe_dump(cfg))
        model = module('wheel_gate_model', ROOT/'launch/robot_model.py')
        calibration = module('wheel_gate_calibration', ROOT/'launch/localization/calibration.py')
        baseline = model.robot_description(self.imu_config, ROOT/'config/sensors/lidar.yaml')
        source = yaml.safe_load((ROOT/'config/drivetrain/tracked_rover_controllers.yaml').read_text())
        description = model.distributed_description(baseline, source)
        effective = model.controller_parameters(description, source, symmetric_drive=False,
                                               localization_odometry=True, distributed_drive=True)
        params = effective['/**/diff_drive_controller']['ros__parameters']
        cfg = yaml.safe_load((ROOT/'config/localization/point_lio_sim.yaml').read_text())
        cfg['/**']['ros__parameters'].update({
            'mapping.imu_time_inte': .001,
            'rover_wheel_aid.enabled': candidate,
            'rover_wheel_aid.qualified_imu_profile': True,
            'rover_wheel_aid.instantaneous_lidar': True,
            'rover_wheel_aid.log_directory': str(self.folder),
            'rover_wheel_aid.left_joints': params['left_wheel_names'],
            'rover_wheel_aid.right_joints': params['right_wheel_names'],
            'rover_wheel_aid.wheel_radius': params['wheel_radius'],
            'rover_wheel_aid.wheel_separation': params['wheel_separation'],
            **{'rover_wheel_aid.'+k:v for k,v in calibration.body_odometry_parameters(description).items()},
        })
        self.sim_config = self.folder/'point_lio_sim.yaml'
        self.sim_config.write_text(yaml.safe_dump(cfg))
        (self.folder/'expected-model.urdf').write_text(description)
        (self.folder/'expected-controllers.yaml').write_text(yaml.safe_dump(effective))
        (self.folder/'raw-clouds').mkdir()
        self.node.create_subscription(PointCloud2, '/lidar/points', self.cloud, qos_profile_sensor_data)
        assert self.native.subscribe(IMU, '/imu/data', self.record_native_imu)
        # Passive physics observer records IMU acceleration and native body pose.
        saved = self.folder/'libphysics_observer.so'
        shutil.copy2(observer, saved)
        world = ET.parse(ROOT/'worlds/rover_flat.sdf')
        if self.lane_prototype:
            # Leave each physics step and all sensor periods intact. Give
            # the simulator and its ROS participants more wall time per step.
            world.find('world/physics/real_time_factor').text = '0.65'
        ET.SubElement(world.getroot().find('world'), 'plugin', filename=str(saved), name='motor_response::Observer')
        self.observer_world = self.folder/'observer-input/rover_flat.sdf'
        self.observer_world.parent.mkdir()
        world.write(self.observer_world)
        self.env['MOTOR_RESPONSE_PHYSICS_LOG'] = str(self.folder/'physics.csv')
        inputs = [Path(__file__), ROOT/'tests/navigation/run_authority_sim.py',
                  ROOT/'tests/navigation/run_authority_pivot.py', ROOT/'tests/navigation/authority_sim.launch.py',
                  ROOT/'config/navigation/reference.yaml', ROOT/'config/navigation/tracking.yaml',
                  ROOT/'config/navigation/lawnmower_fixture.yaml', ROOT/'config/rover_control/cnc.yaml']
        manifest = {}
        for path in inputs:
            relative = path.relative_to(ROOT)
            dest = self.folder/'gate-sources'/relative
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, dest)
            manifest[str(relative)] = hashlib.sha256(path.read_bytes()).hexdigest()
        manifest['estimator_binary'] = hashlib.sha256(binary.read_bytes()).hexdigest()
        manifest['physics_observer'] = hashlib.sha256(saved.read_bytes()).hexdigest()
        (self.folder/'gate-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        if clock_bridge_prefix:
            from clock_bridge_trial import configure_clock_bridge
            self.clock_bridge_prefix = clock_bridge_prefix.resolve()
            configure_clock_bridge(self, clock_participant_profile=clock_participant_profile,
                                   clock_publication_mode='SYNCHRONOUS',
                                   imu_participant_profile=imu_participant_profile,
                                   lidar_participant_profile=lidar_participant_profile,
                                   estimator_participant_profile=estimator_participant_profile)
            self._wheel_clock_trial = True

    def spawn(self, command, name):
        if name == 'controller_server' and self.lane_prototype:
            self.capture_server_world()
        if self.lane_prototype and name in ('controller_server', 'behavior_server'):
            command = ['/usr/bin/taskset', '-c', '2', *command]
        if name == 'simulation':
            if self.track_clock_wait:
                self.env['D_SELECTOR_TIMING_ROOT'] = str(self.folder)
                command = [*command, 'experimental_track_clock_wait:=true']
                if self.lane_prototype:
                    self.env['D_SELECTOR_WITH_CLOCK'] = '1'
                    command.append('experimental_two_tick_wait:=true')
            if self._wheel_clock_trial:
                command = [*command[:2], str(self.clock_authority), *command[3:]]
            command = [*command, 'imu_config:='+str(self.imu_config), 'sim_params_file:='+str(self.sim_config)]
        return super().spawn(command, name)

    def capture_server_world(self):
        # The sensor launcher generates another SDF and removes it at exit.
        server = json.loads((self.folder/'server-command.json').read_text())
        world, = [Path(arg) for arg in server if arg.endswith('.sdf')]
        saved = self.folder/'server-world.sdf'
        shutil.copyfile(world, saved)
        physics = ET.parse(saved).find('world/physics')
        assert float(physics.findtext('real_time_factor')) == .65
        assert float(physics.findtext('max_step_size')) == .001

    def enriched(self, m):
        super().enriched(m)
        p, q, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        self.full_odometry.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
            receipt_ns=time.monotonic_ns(), position=[p.x,p.y,p.z], quaternion=[q.x,q.y,q.z,q.w],
            linear=[v.x,v.y,v.z], angular=[w.x,w.y,w.z], covariance=list(m.twist.covariance)))

    def odom(self, m):
        v,w=m.twist.twist.linear,m.twist.twist.angular
        self.canonical_odometry.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
            receipt_ns=time.monotonic_ns(),linear=[v.x,v.y,v.z],angular=[w.x,w.y,w.z]))
        super().odom(m)

    def pump(self, duration, check=True):
        super().pump(duration,check=check)
        path=self.folder/'simulation.log'
        if check and not self._closing and path.is_file():
            with path.open() as log:
                log.seek(self._simulation_log_offset)
                lines=log.read();self._simulation_log_offset=log.tell()
            for line in lines.splitlines():
                if 'Wheel validation profile unavailable:' in line:
                    raise RuntimeError(line.strip())

    def record_native_imu(self, m):
        a = m.linear_acceleration
        self.native_imu.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nsec,
                                    acceleration=[a.x,a.y,a.z]))

    def cloud(self, message):
        stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
        name = f'{len(self.cloud_manifest):06d}-{stamp}.cdr'
        data = serialize_message(message)
        (self.folder/'raw-clouds'/name).write_bytes(data)
        self.cloud_manifest.append(dict(file=name, stamp_ns=stamp, sha256=hashlib.sha256(data).hexdigest()))

    def inspect(self):
        if self.lane_prototype:
            masks = {'harness': sorted(os.sched_getaffinity(0))}
            selector = json.loads((self.folder/'selector-identity.json').read_text())
            masks['command_selector'] = sorted(os.sched_getaffinity(selector['pid']))
            for process in self.processes:
                if process.args[:3] == ['/usr/bin/taskset', '-c', '2']:
                    masks[Path(process.args[3]).name] = sorted(os.sched_getaffinity(process.pid))
            for proc in Path('/proc').glob('[0-9]*'):
                try:
                    args = (proc/'cmdline').read_bytes().split(b'\0')
                    if b'G2_RUN_ROOT='+os.fsencode(self.folder) not in (proc/'environ').read_bytes().split(b'\0'):
                        continue
                    for name in ('rover_clock_bridge','rover_imu_bridge','rover_lidar_bridge','rover_point_lio'):
                        if ('__node:='+name).encode() in args:
                            assert name not in masks
                            masks[name] = sorted(os.sched_getaffinity(int(proc.name)))
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    continue
            (self.folder/'cpu-affinity.json').write_text(json.dumps(masks, indent=2))
        if self.track_clock_wait:
            from clock_bridge_trial import verify_selector
            manifest = json.loads((self.folder/'clock-bridge-manifest.json').read_text())
            verify_selector(self.folder, manifest['selector'])
        # Reuse this participant for the same live ROS service checks. Starting
        # CLI participants during acquisition perturbs middleware discovery.
        def call(kind, name, request):
            client=self.node.create_client(kind,name)
            try:
                self.until(client.service_is_ready,5)
                future=client.call_async(request)
                self.until(future.done,5)
                response=future.result()
                assert response is not None,name
                return response
            finally:
                self.node.destroy_client(client)

        def parameters(node, stem):
            listed=call(ListParameters,node+'/list_parameters',ListParameters.Request())
            names=sorted(listed.result.names)
            response=call(GetParameters,node+'/get_parameters',GetParameters.Request(names=names))
            assert len(names)==len(response.values) and names, node
            (self.folder/(stem+'.json')).write_text(json.dumps(dict(names=names,
                response=message_to_ordereddict(response)),indent=2))
            return {name:parameter_value_to_python(value) for name,value in zip(names,response.values)}

        hardware=call(ListHardwareInterfaces,'/controller_manager/list_hardware_interfaces',ListHardwareInterfaces.Request())
        (self.folder/'hardware-interfaces.json').write_text(json.dumps(message_to_ordereddict(hardware),indent=2))
        controller=parameters('/diff_drive_controller','controller-parameters')
        estimator=parameters('/rover_point_lio','estimator-parameters')
        if self.lane_prototype and getattr(self, 'servers_started', False) and 'D_GOAL_ENTRY_PREFIX' in os.environ:
            from goal_entry_trial import verify_live
            server, = [p for p in self.processes if p.args[:3] == ['/usr/bin/taskset', '-c', '2']
                       and Path(p.args[3]).name == 'controller_server']
            verify_live(server, manifest['selector']['prototype']['goal_entry'], parameters)
        robot = ET.fromstring(self.description[-1])
        expected = ET.parse(self.folder/'expected-model.urdf').getroot()
        assert {j.get('name') for j in robot.findall('ros2_control/joint')} == {
            j.get('name') for j in expected.findall('ros2_control/joint')}
        commands = [j.get('name') for j in robot.findall('ros2_control/joint') if j.find('command_interface') is not None]
        claimed={i.name for i in hardware.command_interfaces if i.is_available and i.is_claimed}
        assert len(commands)==12 and claimed=={n+'/velocity' for n in commands}
        expected=yaml.safe_load((self.folder/'expected-controllers.yaml').read_text())['/**/diff_drive_controller']['ros__parameters']
        for key in ('left_wheel_names','right_wheel_names','wheel_radius','wheel_separation'):
            assert controller[key]==expected[key],key
        assert estimator['rover_wheel_aid.enabled']==self.candidate
        assert estimator['rover_wheel_aid.qualified_imu_profile'] is True
        assert estimator['mapping.imu_time_inte']==.001

    def clock_endpoints(self, name, topic='/clock'):
        def endpoint(info):
            qos = info.qos_profile
            return dict(node=info.node_name, namespace=info.node_namespace, gid=list(info.endpoint_gid),
                qos={key:getattr(getattr(qos,key),'name',getattr(qos,key))
                     for key in ('history','depth','reliability','durability')})
        data = dict(receipt_ns=time.monotonic_ns(), topic=topic,
            publishers=[endpoint(i) for i in self.node.get_publishers_info_by_topic(topic)],
            subscribers=[endpoint(i) for i in self.node.get_subscriptions_info_by_topic(topic)])
        (self.folder/(name+'.json')).write_text(json.dumps(data,indent=2)+'\n')
        return bool(data['publishers'])

    def audit_clock_process(self, node_name='rover_clock_bridge', stem='clock'):
        result = []
        for proc in Path('/proc').glob('[0-9]*'):
            matched = False
            try:
                command = (proc/'cmdline').read_bytes().replace(b'\0',b' ').decode()
                binary = 'pointlio_mapping' if stem == 'intake' else 'parameter_bridge'
                if binary not in command or '__node:='+node_name not in command:
                    continue
                matched = True
                executable = (proc/'exe').resolve()
                maps = (proc/'maps').read_text()
                libraries = {line.split()[-1] for line in maps.splitlines()
                             if any(s in line for s in ('libros_gz_bridge.so','librmw_',
                                 'libimu-publish-probe.so','liblidar-publish-probe.so','libfastrtps.so','libintake_probe.so'))}
                env = dict(item.split('=',1) for item in (proc/'environ').read_bytes().decode().split('\0') if '=' in item)
                result.append(dict(pid=int(proc.name), command=command, executable=str(executable),
                    executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
                    libraries={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in libraries},
                    publication_environment={k:env[k] for k in ('RMW_FASTRTPS_PUBLICATION_MODE',
                        'RMW_FASTRTPS_USE_QOS_FROM_XML','FASTRTPS_DEFAULT_PROFILES_FILE',
                        'FASTDDS_DEFAULT_PROFILES_FILE','RMW_IMPLEMENTATION','FASTDDS_BUILTIN_TRANSPORTS',
                        'ROS_AUTOMATIC_DISCOVERY_RANGE','ROS_DOMAIN_ID','LD_PRELOAD','ROVER_CLOCK_TRACE','ROVER_CLOCK_THREAD') if k in env},
                    **thread_snapshot(proc)))
            except (OSError, UnicodeError, RuntimeError) as exc:
                if matched:
                    with (self.folder/(stem+'-audit-errors.jsonl')).open('a') as log:
                        print(json.dumps(dict(pid=int(proc.name), error=repr(exc))), file=log)
                    raise
                continue
        (self.folder/(stem+'-process-audit.json')).write_text(json.dumps(result,indent=2)+'\n')

    def save(self):
        super().save()
        for name in ('full_odometry','canonical_odometry','native_imu','cloud_manifest'):
            if hasattr(self, name):
                (self.folder/(name+'.json')).write_text(json.dumps(getattr(self,name)))

    def close(self):
        self._closing=True
        try:
            super().close()
        finally:
            if hasattr(self, 'estimator_source'):
                dest = self.folder/'estimator-generated-logs'
                dest.mkdir(exist_ok=True)
                for name in ('mat_out.txt','pos_log.txt','imu_pbp.txt'):
                    source = self.estimator_source/'Log'/name
                    if source.is_file():
                        shutil.copy2(source, dest/name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--estimator-prefix', type=Path, required=True)
    parser.add_argument('--estimator-source', type=Path, required=True)
    parser.add_argument('--observer', type=Path, required=True)
    parser.add_argument('--candidate', action='store_true')
    parser.add_argument('--stage', choices=['fidelity','lane','left','right'], default='fidelity')
    parser.add_argument('--fidelity-report', type=Path)
    parser.add_argument('--lane-report', type=Path)
    parser.add_argument('--clock-bridge-prefix', type=Path)
    parser.add_argument('--clock-participant-profile', type=Path)
    parser.add_argument('--imu-participant-profile', type=Path)
    parser.add_argument('--lidar-participant-profile', type=Path)
    parser.add_argument('--estimator-participant-profile', type=Path,
                        help='opt-in tested Point-LIO participant profile, requires all bridge profiles')
    parser.add_argument('--experimental-track-clock-wait', action='store_true')
    parser.add_argument('--experimental-lane-prototype', action='store_true',
                        help='0.65x Gazebo pacing, two-tick track wait and 15 mm/s final settling')
    parser.add_argument('--companion-fidelity-reports', type=Path, nargs=2)
    args = parser.parse_args()
    if 'D_GOAL_ENTRY_PREFIX' in os.environ and not (
            args.experimental_lane_prototype and args.stage in ('fidelity', 'lane')):
        parser.error('goal entry is restricted to prototype qualification and a single lane')
    if args.experimental_lane_prototype and not (
            args.experimental_track_clock_wait and args.clock_bridge_prefix
            and args.clock_participant_profile and args.estimator_participant_profile
            and (args.stage == 'fidelity' or args.candidate)):
        parser.error('prototype requires clock wait, four profiles and aiding for motion')
    if args.experimental_lane_prototype:
        if os.sched_getaffinity(0) != {0,1,2,3} or not os.access('/usr/bin/taskset', os.X_OK):
            parser.error('prototype requires the four-CPU Gazebo fixture and taskset')
        # Only this test process and its children inherit the restricted set.
        # Reserve CPU 2 for the clock, selector and Nav2 and CPU 3 for Point-LIO.
        os.sched_setaffinity(0, {0,1})
    sensors = (args.imu_participant_profile, args.lidar_participant_profile)
    if args.experimental_track_clock_wait:
        assert args.estimator_participant_profile, 'selector experiment requires all four profiles'
    if args.estimator_participant_profile:
        assert all(sensors), 'estimator comparison requires both sensor profiles'
        fixture = Path(__file__).parent/'fixtures/estimator_loopback_udp.xml'
        assert args.estimator_participant_profile.read_bytes() == fixture.read_bytes()
    if any(sensors):
        assert args.clock_bridge_prefix and args.clock_participant_profile and all(sensors)
        for sensor, path in zip(('clock', 'imu', 'lidar'), (args.clock_participant_profile, *sensors)):
            fixture = Path(__file__).parent/'fixtures'/f'{sensor}_loopback_udp.xml'
            assert path.read_bytes() == fixture.read_bytes(), 'use the tested bridge profiles'
    assert args.clock_participant_profile is None or args.clock_bridge_prefix
    if args.stage != 'fidelity':
        assert args.fidelity_report, 'qualify stationary input before motion'
        fidelity = json.loads(args.fidelity_report.read_text())
        assert fidelity['input_fidelity']['status'] == 'PASS'
        assert fidelity['status'] == 'PASS', 'input-only PASS does not qualify geometry/evidence'
        if args.candidate:
            assert fidelity['geometry_qualification']['status'] == 'PASS'
        assert fidelity['collection']['candidate'] == args.candidate
        binary = args.estimator_prefix/'lib/point_lio/pointlio_mapping'
        assert fidelity['estimator_sha256'] == hashlib.sha256(binary.read_bytes()).hexdigest()
        from clock_bridge_trial import require_qualified_configuration
        require_qualified_configuration(fidelity.get('clock_bridge'),args.clock_bridge_prefix,
                                        args.clock_participant_profile,*sensors,args.estimator_participant_profile,
                                        track_clock_wait=args.experimental_track_clock_wait,
                                        lane_prototype=args.experimental_lane_prototype)
        if any(sensors):
            from clock_bridge_trial import require_stationary_set
            assert args.companion_fidelity_reports, 'require one control and two aided reports'
            require_stationary_set([fidelity, *(json.loads(p.read_text()) for p in args.companion_fidelity_reports)])
        if args.stage in ('left','right'):
            assert args.lane_report, 'reviewable passing first lane required before turns'
            lane = json.loads(args.lane_report.read_text())
            assert lane['status'] == 'PASS' and lane['collection']['stage'] == 'lane'
            assert lane['estimator_sha256'] == fidelity['estimator_sha256']
            assert lane['collection']['candidate'] == args.candidate
            assert lane.get('clock_bridge') == fidelity.get('clock_bridge'), 'lane used a different clock configuration'
            if args.experimental_lane_prototype:
                from score_lane_prototype import score
                base = args.fidelity_report.resolve().parent
                assert args.lane_report.resolve() == Path(str(base)+'-lane1')/'qualified-score.json'
                for suffix in ('-lane1', '-lane2'):
                    trial = Path(str(base)+suffix)
                    assert json.loads((trial/'qualified-score.json').read_text())['clock_bridge'] == fidelity['clock_bridge']
                    assert score(trial)['status'] == 'PASS', 'two passing lane observations required'
    if args.experimental_lane_prototype:
        from feedback_window import defer_full_collection
        with defer_full_collection():
            return collect_attempt(args, sensors)
    return collect_attempt(args, sensors)


def collect_attempt(args, sensors):
    rig = WheelRig(args.output, args.estimator_prefix, args.candidate, args.observer, args.estimator_source,
                   clock_bridge_prefix=args.clock_bridge_prefix,clock_participant_profile=args.clock_participant_profile,
                   imu_participant_profile=sensors[0], lidar_participant_profile=sensors[1],
                   estimator_participant_profile=args.estimator_participant_profile,
                   track_clock_wait=args.experimental_track_clock_wait,
                   lane_prototype=args.experimental_lane_prototype)
    report = dict(status='INCOMPLETE', stage=args.stage, candidate=args.candidate, phases=[])
    rig.defer_shutdown_snapshot = args.experimental_lane_prototype or (
        args.experimental_track_clock_wait and args.stage == 'fidelity')
    def mark(name):
        report['phases'].append(dict(name=name, ros_ns=rig.now_ns, monotonic_ns=time.monotonic_ns()))
    try:
        rig.start(start_actions=args.stage != 'fidelity')
        if args.experimental_lane_prototype and args.stage == 'fidelity':
            rig.capture_server_world()
        rig.inspect()
        rig.until(rig.initial_ready, rig.config.settle_timeout_s)
        mark('validation_start')
        if args.experimental_lane_prototype and args.stage != 'fidelity':
            checks = {}
            for line in (args.output.parent/'live-checks.jsonl').read_text().splitlines():
                checks.update(json.loads(line))
            assert set(checks) == {'rover_clock_bridge','rover_imu_bridge',
                                   'rover_lidar_bridge','rover_point_lio'}
            assert all(r['verified_ns'] < report['phases'][0]['monotonic_ns']
                       and Path('/proc',str(r['pid']),'exe').resolve() == Path(r['exe'])
                       for r in checks.values())
            assert not (args.output.parent/'identity-failure.txt').exists()
        if args.stage == 'fidelity':
            assert not rig.call('status')['armed']
            rig.pump(10.)
        elif args.stage == 'lane':
            # Bind only the first translation. A prototype cannot dispatch a Spin.
            cfg = load_route_config(ROOT/'config/navigation/lawnmower_fixture.yaml')
            route = rig.prepare(replace(cfg.parameters, lane_count=1))
            report['reference_stamp_ns'] = route.reference.stamp_ns
            report['physical_target_in_initial_body'] = [cfg.parameters.lane_length_m, 0., 0.]
            assert type(rig.tracker) is SegmentTracker
            if args.experimental_lane_prototype:
                assert len(route.segments) == 1 and cfg.parameters.lane_length_m == 2.4
                assert not (args.output.parent/'identity-failure.txt').exists()
            rig.begin()
            rig.until(lambda: rig.tracker.phase in ('COMPLETE','FAULT'), 60)
            report['tracking'] = dict(phase=rig.tracker.phase, reason=rig.tracker.reason,
                stopped=rig.tracker.stop_verified, actions=list(rig.port.results))
            if args.experimental_lane_prototype:
                report['prototype_dwell'] = rig.tracker.accepted_dwell
            assert not any(r['kind']=='spin' for r in rig.requests)
            mark('zero_request')
            rig.pump(6.)
        else:
            # Existing scoped pivot tracker with unchanged endpoint/stopped guards.
            route = rig.prepare()
            report['reference_stamp_ns'] = route.reference.stamp_ns
            report['physical_target_in_initial_body'] = [0., 0., -1.5707963267948966 if args.stage == 'right' else 1.5707963267948966]
            rig.tracker = PivotTracker(rig.session, route, rig.config, -1 if args.stage == 'right' else 1)
            rig.port.tracker = rig.tracker
            rig.until(lambda: rig.tracker._feedback is not None and rig.tracker._settled(rig.tracker._feedback),
                      rig.config.settle_timeout_s)
            rig.begin()
            rig.until(lambda: rig.tracker.phase in ('COMPLETE','FAULT'), 30)
            report['tracking'] = dict(phase=rig.tracker.phase, reason=rig.tracker.reason,
                stopped=rig.tracker.stop_verified, actions=list(rig.port.results))
            mark('zero_request')
            rig.pump(6.)
        mark('validation_end')
        if args.experimental_lane_prototype and args.stage != 'fidelity':
            from feedback_window import observation
            report['observation'] = observation(report['phases'], rig.poses, rig.states)
            if not report['observation']['valid'] and rig.tracker.phase == 'COMPLETE':
                raise RuntimeError('incomplete or stale post-stop observation')
        report['status'] = 'COLLECTED'
    except Exception as exc:
        report.update(status='FAILED', reason=str(exc), error_type=type(exc).__name__)
    finally:
        if args.experimental_lane_prototype and rig.tracker is not None:
            report['tracking'] = dict(phase=rig.tracker.phase, reason=rig.tracker.reason,
                stopped=rig.tracker.stop_verified, actions=list(rig.port.results))
        if any(sensors):
            try:
                rig.audit_clock_process()
                rig.audit_clock_process('rover_imu_bridge','imu-publish')
                rig.audit_clock_process('rover_lidar_bridge','lidar-publish')
                rig.audit_clock_process('rover_point_lio','intake')
                rig.clock_endpoints('lidar-endpoints-final','/lidar/points')
                if rig.defer_shutdown_snapshot and report['status'] == 'COLLECTED':
                    status = rig.call('status')
                    # Revoke retains the last selected source. No action may
                    # remain bound, and stationary runs never select a source.
                    assert not status['armed'] and status['pending_action'] is None, status
                    if args.stage == 'fidelity':
                        assert status['source'] == 'disarmed', status
            except Exception as exc:
                report.update(status='FAILED', audit_error=str(exc))
        rig.native.unsubscribe('/imu/data')
        rig.close()
        if args.experimental_track_clock_wait and any(
                'revoke_error' in item or 'lifecycle_error' in item for item in rig.cleanup):
            report.update(status='FAILED', cleanup_error='authority or lifecycle teardown failed')
        (rig.folder/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    if report['status'] != 'COLLECTED':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
