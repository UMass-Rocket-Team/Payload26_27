"""Trial-local bridge diagnostics; production launchers/defaults stay unchanged."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys


def configure_clock_bridge(rig, *, clock_participant_profile=None,
                           clock_publisher_reliability=None, clock_publication_mode=None,
                           clock_builtin_transports=None, sample_clock_thread=False,
                           capture_blocked_stack=False, imu_publication_probe=None,
                           imu_participant_profile=None, lidar_publication_probe=None,
                           lidar_participant_profile=None, intake_probe=None,
                           estimator_participant_profile=None):
    shutil.copy2(__file__, rig.folder/"clock-bridge-trial.py")
    binary = rig.clock_bridge_prefix/'lib/ros_gz_bridge/parameter_bridge'
    library = rig.clock_bridge_prefix/'lib/libros_gz_bridge.so'
    assert binary.is_file() and library.is_file()
    # Replace only this trial's clock process. Never source the bridge
    # overlay globally: IMU/LiDAR keep using the installed bridge.
    launcher = rig.folder/'launch-clock.py'
    overrides = (['-p', 'qos_overrides./clock.publisher.reliability:='+clock_publisher_reliability]
                 if clock_publisher_reliability else [])
    participant_environment = {}
    if clock_participant_profile:
        profile_copy = rig.folder/'clock-participant-profile.xml'
        shutil.copy2(clock_participant_profile,profile_copy)
        participant_environment = dict(ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
            FASTRTPS_DEFAULT_PROFILES_FILE=str(profile_copy),RMW_FASTRTPS_USE_QOS_FROM_XML='0')
    launcher.write_text(
        'import os,sys\n'
        +('os.sched_setaffinity(0, {2})\n' if getattr(rig, 'lane_prototype', False) else '')
        +('import ctypes\n'
          'assert ctypes.CDLL(None).prctl(0x59616d61, ctypes.c_ulong(-1), 0, 0, 0)==0\n'
          if capture_blocked_stack else '')+
        f'os.environ["LD_LIBRARY_PATH"] = {str(library.parent)!r}+os.pathsep+os.environ.get("LD_LIBRARY_PATH", "")\n'
        +(f'os.environ["RMW_FASTRTPS_PUBLICATION_MODE"] = {clock_publication_mode!r}\n'
          if clock_publication_mode else '')+
        (f'os.environ["FASTDDS_BUILTIN_TRANSPORTS"] = {clock_builtin_transports!r}\n'
          if clock_builtin_transports else '')+
        f'os.environ.update({participant_environment!r})\n'+
        f'os.execv({str(binary)!r}, [{str(binary)!r}, *sys.argv[2:], *{overrides!r}])\n')
    wrapper = rig.folder/'clock-simulation.launch.py'
    def sensor_launcher(sensor, profile, probe):
        environment = {}
        if profile:
            copy = rig.folder/f'{sensor}-participant-profile.xml'
            shutil.copy2(profile, copy)
            environment = dict(ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
                FASTRTPS_DEFAULT_PROFILES_FILE=str(copy), RMW_FASTRTPS_USE_QOS_FROM_XML='0')
        if not (profile or probe):
            return '', None, environment
        preload = ''
        if probe:
            library_copy = rig.folder/f'lib{sensor}-publish-probe.so'
            shutil.copy2(probe, library_copy)
            preload = (
                f'os.environ["LD_PRELOAD"] = {str(library_copy)!r}+" "+os.environ.get("LD_PRELOAD", "")\n'
                f'os.environ["ROVER_CLOCK_TRACE"] = {str(rig.folder/(sensor+"-publish-trace.bin"))!r}\n'
                f'os.environ["ROVER_CLOCK_THREAD"] = {str(rig.folder/(sensor+"-publish-thread.txt"))!r}\n')
        script = rig.folder/f'launch-{sensor}-probe.py'
        script.write_text('import os,sys\n' + preload +
            f'os.environ.update({environment!r})\n'
            'os.execv(sys.argv[1],sys.argv[1:])\n')
        prefix = (f'    if kwargs.get("name")=="rover_{sensor}_bridge":\n'
                  f'        kwargs["prefix"]=shlex.join([{sys.executable!r}, {str(script)!r}])\n')
        return prefix, hashlib.sha256(library_copy.read_bytes()).hexdigest() if probe else None, environment

    imu_wrapper, imu_probe_sha256, imu_participant_environment = sensor_launcher(
        'imu', imu_participant_profile, imu_publication_probe)
    lidar_wrapper, lidar_probe_sha256, lidar_environment = sensor_launcher(
        'lidar', lidar_participant_profile, lidar_publication_probe)
    simulation = Path(__file__).resolve().parents[2]/'launch/simulation/view_rover_launch.py'
    wrapper.write_text(
        'import importlib.util,shlex\n'
        f'spec=importlib.util.spec_from_file_location("clock_sim", {str(simulation)!r})\n'
        'module=importlib.util.module_from_spec(spec)\nspec.loader.exec_module(module)\n'
        'original=module.Node\n'
        'def node(**kwargs):\n'
        '    if kwargs.get("name")=="rover_clock_bridge":\n'
        f'        kwargs["prefix"]=shlex.join([{sys.executable!r}, {str(launcher)!r}])\n'
        +imu_wrapper+lidar_wrapper+
        '    return original(**kwargs)\n'
        'module.Node=node\ngenerate_launch_description=module.generate_launch_description\n')
    authority = simulation.parents[2]/'tests/navigation/authority_sim.launch.py'
    source = authority.read_text().replace(
        'ROOT = Path(__file__).resolve().parents[2]', f'ROOT = Path({str(simulation.parents[2])!r})')
    source = source.replace("str(ROOT / 'launch/simulation/view_rover_launch.py')", repr(str(wrapper)))
    estimator_env = {}
    if estimator_participant_profile:
        estimator_copy = rig.folder/'estimator-participant-profile.xml'
        shutil.copy2(estimator_participant_profile, estimator_copy)
        estimator_env = dict(ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT',
                             FASTRTPS_DEFAULT_PROFILES_FILE=str(estimator_copy),
                             RMW_FASTRTPS_USE_QOS_FROM_XML='0')
    env = estimator_env.copy()
    if intake_probe:
        probe = rig.folder/'libintake_probe.so'
        shutil.copy2(intake_probe, probe)
        env.update(LD_PRELOAD=str(probe)+' '+os.environ.get('LD_PRELOAD',''),
                   ROVER_INTAKE_TRACE=str(rig.folder/'intake.bin'),
                   ROVER_INTAKE_THREAD=str(rig.folder/'intake-thread.txt'))
    if env:
        prefix = ('        kwargs["prefix"] = "/usr/bin/taskset -c 3"\n'
                  if getattr(rig, 'lane_prototype', False) else '')
        source += ('\n_original_node = localization.Node\n'
                   'def _intake_node(**kwargs):\n'
                   '    if kwargs.get("name") == "rover_point_lio":\n'
                   + prefix +
                   f'        kwargs["additional_env"] = dict(kwargs.get("additional_env") or {{}}, **{env!r})\n'
                   '    return _original_node(**kwargs)\n'
                   'localization.Node = _intake_node\n')
    rig.clock_authority = rig.folder/'clock-authority.launch.py'
    rig.clock_authority.write_text(source)
    rig.env['ROVER_CLOCK_TRACE'] = str(rig.folder/'clock-trace.bin')
    if sample_clock_thread:
        rig.env['ROVER_CLOCK_THREAD'] = str(rig.folder/'clock-thread.txt')
        shutil.copy2(Path(__file__).with_name('sample_clock_thread.py'),rig.folder/'clock-thread-sampler.py')
    from rclpy.utilities import get_rmw_implementation_identifier
    manifest = dict(selector=selector_identity(getattr(rig, 'lane_prototype', False))
                    if getattr(rig, 'track_clock_wait', False) else None,
        sensor_setup=sensor_setup() if imu_participant_profile or lidar_participant_profile else None,
        binary=str(binary), binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        library=str(library), library_sha256=hashlib.sha256(library.read_bytes()).hexdigest(),
        setup_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        imu_probe_sha256=imu_probe_sha256,
        lidar_probe_sha256=lidar_probe_sha256,
        estimator_participant_environment=estimator_env,
        estimator_participant_profile_sha256=digest(estimator_copy) if estimator_participant_profile else None,
        intake_probe_sha256=hashlib.sha256(probe.read_bytes()).hexdigest() if intake_probe else None,
        lidar_participant_environment=lidar_environment,
        lidar_participant_profile_sha256=hashlib.sha256(lidar_participant_profile.read_bytes()).hexdigest()
            if lidar_participant_profile else None,
        imu_participant_profile_sha256=hashlib.sha256(imu_participant_profile.read_bytes()).hexdigest()
            if imu_participant_profile else None,
        imu_participant_environment=imu_participant_environment,
        reliability_override=clock_publisher_reliability,
        publication_mode_override=clock_publication_mode,
        builtin_transports_override=clock_builtin_transports,
        participant_profile_sha256=hashlib.sha256(clock_participant_profile.read_bytes()).hexdigest()
            if clock_participant_profile else None,
        participant_environment=participant_environment,
        debugger_capture_enabled=capture_blocked_stack,
        rmw=get_rmw_implementation_identifier(),
        middleware_environment={k:v for k,v in os.environ.items() if any(s in k for s in ('RMW','DDS','FASTRTPS','ROS_'))})
    (rig.folder/'clock-bridge-manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')


def configuration_identity(manifest):
    """Comparable runtime choices, excluding per-trial paths and endpoint GIDs."""
    return {key:manifest.get(key) for key in (
        "binary_sha256", "library_sha256", "participant_profile_sha256",
        "reliability_override", "publication_mode_override", "builtin_transports_override", "rmw",
        "setup_source_sha256", "imu_probe_sha256", "imu_participant_profile_sha256", "lidar_probe_sha256",
        "intake_probe_sha256", "estimator_participant_profile_sha256", "lidar_participant_profile_sha256", "sensor_setup", "selector")}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def sensor_setup():
    # Both sensor bridges use the same installed executable and shared library.
    lib = Path('/opt/ros/jazzy/lib')
    root = Path(__file__).resolve().parents[2]
    files = ('tests/navigation/run_wheel_aid_gate.py', 'tests/navigation/score_wheel_aid_gate.py',
             'tests/navigation/authority_sim.launch.py', 'launch/simulation/view_rover_launch.py',
             'config/sensors/imu_bridge.yaml', 'config/sensors/lidar_bridge.yaml')
    return dict(rmw_sha256=digest(lib/'librmw_fastrtps_cpp.so'),
                binary_sha256=digest(lib/'ros_gz_bridge/parameter_bridge'),
                library_sha256=digest(lib/'libros_gz_bridge.so'),
                procedure={name:digest(root/name) for name in files})


def selector_identity(lane_prototype=False):
    """Bind the installed node, module, launch file and opt-in to this checkout."""
    from ament_index_python.packages import get_package_prefix
    from rover_navigation import authority
    root = Path(__file__).resolve().parents[2]
    prefix = Path(get_package_prefix('rover_navigation'))
    executable = (prefix/'lib/rover_navigation/command_selector').resolve()
    module = Path(authority.__file__).resolve()
    launch = prefix/'share/rover_navigation/launch/authority.launch.py'
    assert module.is_relative_to(prefix), 'mixed selector overlays'
    for path, original in ((executable,'src/rover_navigation/python/authority_ros.py'),
                           (module,'src/rover_navigation/python/authority.py'),
                           (launch,'launch/navigation/authority.launch.py')):
        assert digest(path) == digest(root/original), 'selector overlay differs from source'
    result = dict(enabled=True, files={str(p):digest(p) for p in (executable,module)},
                  launch_sha256=digest(launch), argument='experimental_track_clock_wait:=true')
    if lane_prototype:
        from rover_navigation import tracking, authority_tracking_ros
        files = [Path(m.__file__).resolve() for m in (tracking, authority_tracking_ros)]
        for p in files:
            assert p.is_relative_to(prefix) and digest(p) == digest(root/'src/rover_navigation/python'/p.name)
        files.extend(root/'tests/navigation'/name for name in
                     ('run_authority_sim.py','run_wheel_aid_gate.py','authority_sim.launch.py'))
        result['prototype'] = dict(argument='experimental_two_tick_wait:=true', lead_ns=[1000000,2000000],
                                   approach_distance_m=.18,
                                   estimator_cpus=[3], control_cpus=[2], simulation_cpus=[0,1],
                                   world_real_time_factor=.65, physics_step_s=.001,
                                   deadline_exclusive_ns=2000000, final_mps=.015, dwell_ns=200000000,
                                   files={str(p):digest(p) for p in files})
        if 'D_GOAL_ENTRY_PREFIX' in os.environ:
            from goal_entry_trial import identity
            result['prototype']['goal_entry'] = identity(prefix)
    return result


def verify_selector(folder, expected):
    prototype = expected.get('prototype')
    assert expected == selector_identity(bool(prototype)), 'selector identity drift'
    live = json.loads((folder/'selector-identity.json').read_text())
    assert live['enabled'] is True and live['files'] == expected['files']
    command = json.loads((folder/'simulation-command.json').read_text())
    assert live.get('two_tick_wait', False) is bool(prototype)
    if prototype:
        from xml.etree import ElementTree
        import yaml
        params = yaml.safe_load((folder/'parameters.yaml').read_text())
        controller = params['/navigation_c_fixture/controller_server']['ros__parameters']
        if 'goal_entry' in prototype:
            entry = prototype['goal_entry']
            assert digest(folder/'parameters.yaml') == entry['parameters']
            assert controller['FollowPath']['plugin'] == entry['plugin']
        assert controller['FollowPath']['approach_velocity_scaling_dist'] == prototype['approach_distance_m']
        physics = ElementTree.parse(folder/'server-world.sdf').find('world/physics')
        assert float(physics.findtext('real_time_factor')) == prototype['world_real_time_factor']
        assert float(physics.findtext('max_step_size')) == prototype['physics_step_s']
        affinity = json.loads((folder/'cpu-affinity.json').read_text())
        control = {'rover_clock_bridge','command_selector'}
        if (folder/'controller_server-command.json').exists():
            control.update(('controller_server','behavior_server'))
        assert set(affinity)==control | {'rover_point_lio','rover_imu_bridge','rover_lidar_bridge','harness'}
        for name, cpus in affinity.items():
            key = ('control_cpus' if name in control else
                   'estimator_cpus' if name=='rover_point_lio' else 'simulation_cpus')
            assert cpus == prototype[key]
    assert [v for v in command if v.startswith('experimental_two_tick_wait:=')] == (
        [prototype['argument']] if prototype else [])
    assert [v for v in command if v.startswith('experimental_track_clock_wait:=')] == [expected['argument']]


def requested_configuration(prefix, profile, imu=None, lidar=None, estimator=None, *,
                            track_clock_wait=False, lane_prototype=False):
    assert not lane_prototype or track_clock_wait
    if prefix is None:
        assert profile is None and imu is None and lidar is None and estimator is None and not track_clock_wait
        return None
    from rclpy.utilities import get_rmw_implementation_identifier
    return configuration_identity(dict(
        selector=selector_identity(lane_prototype) if track_clock_wait else None,
        sensor_setup=sensor_setup() if imu or lidar else None,
        imu_participant_profile_sha256=digest(imu) if imu else None,
        estimator_participant_profile_sha256=digest(estimator) if estimator else None,
        lidar_participant_profile_sha256=digest(lidar) if lidar else None,
        binary_sha256=hashlib.sha256((prefix/'lib/ros_gz_bridge/parameter_bridge').read_bytes()).hexdigest(),
        library_sha256=hashlib.sha256((prefix/'lib/libros_gz_bridge.so').read_bytes()).hexdigest(),
        participant_profile_sha256=hashlib.sha256(profile.read_bytes()).hexdigest() if profile else None,
        setup_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        publication_mode_override='SYNCHRONOUS',rmw=get_rmw_implementation_identifier()))


def require_qualified_configuration(recorded, prefix, profile, imu=None, lidar=None, estimator=None, *,
                                    track_clock_wait=False, lane_prototype=False):
    assert recorded == requested_configuration(prefix,profile,imu,lidar,estimator,
                                                 track_clock_wait=track_clock_wait, lane_prototype=lane_prototype), (
        'requalify the exact bridge executable/library/profile/procedure before motion')


def require_stationary_set(reports):
    """One independent aid-off control and two aided windows on the same setup."""
    assert sorted(r['collection']['candidate'] for r in reports) == [False, True, True]
    assert len({r['partition'] for r in reports}) == 3
    for report in reports:
        assert report['status'] == report['input_fidelity']['status'] == 'PASS'
        assert report['bridge_audit'] == 'PASS'
        assert report['collection']['stage'] == 'fidelity'
        assert report['estimator_sha256'] == reports[0]['estimator_sha256']
        assert report['clock_bridge'] == reports[0]['clock_bridge']
        if report['collection']['candidate']:
            assert report['geometry_qualification']['status'] == 'PASS'


def verify_stationary_processes(folder, config, gate):
    """Fail closed on missing or mismatched runtime evidence before scoring."""
    def process(stem):
        proc, = json.loads((folder/(stem+'-process-audit.json')).read_text())
        env = proc['publication_environment']
        assert env['ROS_DOMAIN_ID'] == '219'
        assert not env.get('LD_PRELOAD') and 'FASTDDS_DEFAULT_PROFILES_FILE' not in env
        assert 'FASTDDS_BUILTIN_TRANSPORTS' not in env
        assert proc['libraries']['/opt/ros/jazzy/lib/librmw_fastrtps_cpp.so'] == setup['rmw_sha256']
        return proc, env
    if config.get('selector'):
        verify_selector(folder, config['selector'])
        assert not (folder/'traced-authority.launch.py').exists(), 'disarmed diagnostic only'
    setup = config['sensor_setup']
    runner = 'tests/navigation/run_wheel_aid_gate.py'
    assert setup['procedure'][runner] == gate[runner] == digest(folder/'gate-sources'/runner)
    assert setup['procedure']['tests/navigation/score_wheel_aid_gate.py'] == digest(
        Path(__file__).with_name('score_wheel_aid_gate.py'))
    assert config['setup_source_sha256'] == digest(folder/'clock-bridge-trial.py') == digest(Path(__file__))
    assert not any(config[k] for k in ('imu_probe_sha256','lidar_probe_sha256','intake_probe_sha256'))
    def verify_loopback(sensor, proc, env, profile_hash):
        profile = folder/(sensor+'-participant-profile.xml')
        assert digest(profile) == profile_hash
        assert Path(env['FASTRTPS_DEFAULT_PROFILES_FILE']) == profile.resolve()
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT'
        assert env['RMW_FASTRTPS_USE_QOS_FROM_XML'] == '0'
        assert env.get('RMW_FASTRTPS_PUBLICATION_MODE') == ('SYNCHRONOUS' if sensor=='clock' else None)
        names = proc['thread_names'].values()
        assert any(t.startswith('dds.udp.') for t in names)
        assert not any('shm' in t for t in names)

    for sensor in ('clock','imu','lidar'):
        clock = sensor == 'clock'
        proc, env = process(sensor if clock else sensor+'-publish')
        expected = config if clock else setup
        assert proc['executable_sha256'] == expected['binary_sha256']
        assert expected['library_sha256'] in proc['libraries'].values()
        verify_loopback(sensor, proc, env, config[('' if clock else sensor+'_')+'participant_profile_sha256'])
    proc, env = process('intake')
    assert proc['executable_sha256'] == gate['estimator_binary']
    if config['estimator_participant_profile_sha256']:
        verify_loopback('estimator', proc, env, config['estimator_participant_profile_sha256'])
    else:
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
        assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in env
        assert any('shm' in t for t in proc['thread_names'].values())
