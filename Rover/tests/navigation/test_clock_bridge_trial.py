"""Clock transport changes must remain isolated and invalidate motion prerequisites."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from clock_bridge_trial import (configure_clock_bridge, configuration_identity,
                                requested_configuration, require_qualified_configuration)


def fixture(tmp_path):
    prefix = tmp_path/'prefix'
    binary = prefix/'lib/ros_gz_bridge/parameter_bridge'
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b'synthetic executable; never executed')
    library = prefix/'lib/libros_gz_bridge.so'
    library.write_bytes(b'synthetic library; never loaded')
    profile = tmp_path/'profile.xml'
    profile.write_text('<synthetic-unit-fixture/>')
    return prefix,profile


def test_same_executable_different_library_blocks_motion(tmp_path):
    prefix,profile = fixture(tmp_path)
    qualified = requested_configuration(prefix,profile)
    require_qualified_configuration(qualified,prefix,profile)
    (prefix/'lib/libros_gz_bridge.so').write_bytes(b'changed library, same executable')
    assert qualified['binary_sha256']==requested_configuration(prefix,profile)['binary_sha256']
    with pytest.raises(AssertionError,match='requalify'):
        require_qualified_configuration(qualified,prefix,profile)


def test_profile_change_or_old_unqualified_report_blocks_motion(tmp_path):
    prefix,profile = fixture(tmp_path)
    qualified = requested_configuration(prefix,profile)
    with pytest.raises(AssertionError,match='requalify'):
        require_qualified_configuration(None,prefix,profile)
    profile.write_text('<different-profile/>')
    with pytest.raises(AssertionError,match='requalify'):
        require_qualified_configuration(qualified,prefix,profile)
    with pytest.raises(AssertionError,match='requalify'):
        require_qualified_configuration(qualified,None,None)
    require_qualified_configuration(None,None,None)


def test_launcher_isolates_clock_environment_and_preserves_original_ros_args(tmp_path):
    prefix,profile = fixture(tmp_path)
    folder = tmp_path/'trial';folder.mkdir()
    rig = SimpleNamespace(folder=folder,clock_bridge_prefix=prefix,env={'KEEP':'unchanged'})
    parent_environment = dict(os.environ)
    configure_clock_bridge(rig,clock_participant_profile=profile,clock_publication_mode='SYNCHRONOUS')
    assert dict(os.environ)==parent_environment
    assert rig.env['KEEP']=='unchanged'
    assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in rig.env
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in rig.env
    ros_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock','--ros-args','-r','__node:=rover_clock_bridge']
    captured = {}
    def intercept(binary,args):
        captured.update(binary=binary,args=args,environment=dict(os.environ))
    with patch.dict(os.environ,parent_environment,clear=True),patch.object(sys,'argv',['launcher','installed-binary',*ros_args]),patch('os.execv',side_effect=intercept):
        exec(compile((folder/'launch-clock.py').read_text(),'launcher','exec'),{})
    assert captured['args']==[str(prefix/'lib/ros_gz_bridge/parameter_bridge'),*ros_args]
    assert captured['environment']['ROS_AUTOMATIC_DISCOVERY_RANGE']=='SYSTEM_DEFAULT'
    assert captured['environment']['FASTRTPS_DEFAULT_PROFILES_FILE']==str(folder/'clock-participant-profile.xml')
    assert captured['environment']['RMW_FASTRTPS_USE_QOS_FROM_XML']=='0'
    assert dict(os.environ)==parent_environment
    manifest=json.loads((folder/'clock-bridge-manifest.json').read_text())
    assert configuration_identity(manifest)==requested_configuration(prefix,profile)


def test_imu_review_candidate_is_child_only_and_cannot_qualify_motion(tmp_path):
    prefix,profile = fixture(tmp_path)
    imu_profile=tmp_path/'imu.xml';imu_profile.write_text('<imu-profile/>')
    folder=tmp_path/'trial';folder.mkdir()
    rig=SimpleNamespace(folder=folder,clock_bridge_prefix=prefix,env={})
    parent_environment=dict(os.environ)
    configure_clock_bridge(rig,clock_participant_profile=profile,
        clock_publication_mode='SYNCHRONOUS',imu_participant_profile=imu_profile)
    assert dict(os.environ)==parent_environment
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in rig.env
    arguments=['installed-imu-bridge','/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
               '--ros-args','-r','__node:=rover_imu_bridge','--params-file','unchanged.yaml']
    captured={}
    def intercept(binary,args):
        captured.update(binary=binary,args=args,environment=dict(os.environ))
    with patch.dict(os.environ,parent_environment,clear=True),patch.object(sys,'argv',['launcher',*arguments]),patch('os.execv',side_effect=intercept):
        exec(compile((folder/'launch-imu-probe.py').read_text(),'launcher','exec'),{})
    assert captured['binary']==arguments[0] and captured['args']==arguments
    assert captured['environment']['FASTRTPS_DEFAULT_PROFILES_FILE']==str(folder/'imu-participant-profile.xml')
    assert captured['environment']['ROS_AUTOMATIC_DISCOVERY_RANGE']=='SYSTEM_DEFAULT'
    assert captured['environment'].get('LD_PRELOAD')==parent_environment.get('LD_PRELOAD')
    manifest=json.loads((folder/'clock-bridge-manifest.json').read_text())
    with pytest.raises(AssertionError,match='requalify'):
        require_qualified_configuration(configuration_identity(manifest),prefix,profile)


def test_probe_changes_only_imu_child_and_preserves_original_arguments(tmp_path):
    prefix,profile=fixture(tmp_path)
    probe=tmp_path/'probe.so';probe.write_bytes(b'synthetic probe; never loaded')
    folder=tmp_path/'trial';folder.mkdir()
    rig=SimpleNamespace(folder=folder,clock_bridge_prefix=prefix,env={})
    parent_environment=dict(os.environ)
    configure_clock_bridge(rig,clock_participant_profile=profile,imu_publication_probe=probe)
    captured={}
    def intercept(binary,args):
        captured.update(binary=binary,args=args,environment=dict(os.environ))
    arguments=['installed-imu-bridge','original','arguments']
    with patch.dict(os.environ,parent_environment,clear=True),patch.object(sys,'argv',['launcher',*arguments]),patch('os.execv',side_effect=intercept):
        exec(compile((folder/'launch-imu-probe.py').read_text(),'launcher','exec'),{})
    assert captured['args']==arguments
    assert captured['environment']['LD_PRELOAD'].split()[0]==str(folder/'libimu-publish-probe.so')
    assert captured['environment']['ROVER_CLOCK_TRACE']==str(folder/'imu-publish-trace.bin')
    assert captured['environment'].get('FASTRTPS_DEFAULT_PROFILES_FILE')==parent_environment.get('FASTRTPS_DEFAULT_PROFILES_FILE')
    assert dict(os.environ)==parent_environment


def test_lidar_probe_preserves_policy_qos_arguments_and_blocks_motion(tmp_path):
    prefix,profile=fixture(tmp_path)
    probe=tmp_path/'probe.so';probe.write_bytes(b'synthetic LiDAR probe; never loaded')
    folder=tmp_path/'trial';folder.mkdir()
    rig=SimpleNamespace(folder=folder,clock_bridge_prefix=prefix,env={})
    parent_environment=dict(os.environ)
    configure_clock_bridge(rig,clock_participant_profile=profile,lidar_publication_probe=probe)
    captured={}
    def intercept(binary,args):
        captured.update(binary=binary,args=args,environment=dict(os.environ))
    arguments=['installed-lidar-bridge','--ros-args','-r','__node:=rover_lidar_bridge',
               '--params-file','unchanged.yaml']
    with patch.dict(os.environ,parent_environment,clear=True),patch.object(sys,'argv',['launcher',*arguments]),patch('os.execv',side_effect=intercept):
        exec(compile((folder/'launch-lidar-probe.py').read_text(),'launcher','exec'),{})
    assert captured['args']==arguments and captured['binary']==arguments[0]
    for key in ('ROS_AUTOMATIC_DISCOVERY_RANGE','FASTRTPS_DEFAULT_PROFILES_FILE',
                'RMW_FASTRTPS_USE_QOS_FROM_XML','RMW_FASTRTPS_PUBLICATION_MODE','LD_LIBRARY_PATH'):
        assert captured['environment'].get(key)==parent_environment.get(key)
    assert captured['environment']['LD_PRELOAD'].split()[0]==str(folder/'liblidar-publish-probe.so')
    assert captured['environment']['ROVER_CLOCK_TRACE']==str(folder/'lidar-publish-trace.bin')
    assert dict(os.environ)==parent_environment
    manifest=json.loads((folder/'clock-bridge-manifest.json').read_text())
    with pytest.raises(AssertionError,match='requalify'):
        require_qualified_configuration(configuration_identity(manifest),prefix,profile)


def test_three_profiles_and_intake_are_process_local(tmp_path):
    prefix, profile = fixture(tmp_path)
    folder = tmp_path/'trial'
    folder.mkdir()
    rig = SimpleNamespace(folder=folder, clock_bridge_prefix=prefix, env={})
    probe = tmp_path/'intake.so'
    probe.write_bytes(b'unloaded')
    parent = dict(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID='219')
    configure_clock_bridge(rig, clock_participant_profile=profile,
        imu_participant_profile=profile, lidar_participant_profile=profile, intake_probe=probe)
    for sensor in ('imu', 'lidar'):
        args = ['installed', '--params-file', 'unchanged.yaml']
        with patch.dict(os.environ,parent,clear=True), patch.object(sys,'argv',['launcher',*args]), \
                patch('os.execv') as launch:
            exec((folder/f'launch-{sensor}-probe.py').read_text(),{})
            launch.assert_called_once_with(args[0], args)
            assert os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']==str(folder/f'{sensor}-participant-profile.xml')
            assert os.environ['RMW_FASTRTPS_USE_QOS_FROM_XML']=='0'
            assert 'LD_PRELOAD' not in os.environ
    ns = {'localization':SimpleNamespace(Node=lambda **kw:kw)}
    source = rig.clock_authority.read_text()
    exec(source[source.index('_original_node ='):],ns)
    estimator = ns['localization'].Node(name='rover_point_lio')
    assert set(estimator['additional_env'])=={'LD_PRELOAD','ROVER_INTAKE_TRACE','ROVER_INTAKE_THREAD'}
    assert ns['localization'].Node(name='rover_body_odometry')==dict(name='rover_body_odometry')
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in rig.env
    assert 'LD_PRELOAD' not in rig.env
    compile(source, 'authority', 'exec')
    compile((folder/'clock-simulation.launch.py').read_text(), 'sim', 'exec')


def test_sensor_configuration_binds_profiles_and_procedure(tmp_path):
    prefix, clock = fixture(tmp_path)
    imu, lidar = tmp_path/'imu.xml', tmp_path/'lidar.xml'
    imu.write_text('imu')
    lidar.write_text('lidar')
    folder = tmp_path/'strict'
    folder.mkdir()
    rig = SimpleNamespace(folder=folder,clock_bridge_prefix=prefix,env={})
    configure_clock_bridge(rig, clock_participant_profile=clock, clock_publication_mode='SYNCHRONOUS',
                           imu_participant_profile=imu, lidar_participant_profile=lidar)
    recorded = configuration_identity(json.loads((folder/'clock-bridge-manifest.json').read_text()))
    require_qualified_configuration(recorded, prefix, clock, imu, lidar)
    assert not (folder/'libintake_probe.so').exists()
    assert not any('PRELOAD' in p.read_text() for p in folder.glob('launch-*.py'))
    for key in ('binary_sha256','library_sha256','procedure'):
        changed = dict(recorded, sensor_setup={**recorded['sensor_setup'], key:'changed'})
        with pytest.raises(AssertionError):
            require_qualified_configuration(changed, prefix, clock, imu, lidar)
    for path in (imu,lidar):
        original = path.read_bytes()
        path.write_text('changed')
        with pytest.raises(AssertionError):
            require_qualified_configuration(recorded, prefix, clock, imu, lidar)
        path.write_bytes(original)


def test_motion_requires_distinct_full_stationary_set():
    from clock_bridge_trial import require_stationary_set
    reports = [dict(status='PASS', input_fidelity={'status':'PASS'}, bridge_audit='PASS',
                    collection=dict(stage='fidelity',candidate=i!=0), estimator_sha256='binary',
                    clock_bridge={'key':'identity'},geometry_qualification={'status':'PASS'},partition=str(i))
               for i in range(3)]
    require_stationary_set(reports)
    for change in (dict(status='FAIL'), dict(bridge_audit='FAIL'), dict(partition='1'),
                   dict(clock_bridge=None), dict(geometry_qualification={'status':'FAIL'}),
                   dict(collection=dict(stage='disarmed_delivery_diagnostic',candidate=True))):
        with pytest.raises(AssertionError):
            require_stationary_set([*reports[:2],dict(reports[2],**change)])


@pytest.mark.parametrize('loopback', [True, False])
def test_estimator_only_profile_and_reversal(tmp_path, loopback):
    prefix, clock = fixture(tmp_path)
    folder = tmp_path/'diagnostic'
    folder.mkdir()
    rig = SimpleNamespace(folder=folder, clock_bridge_prefix=prefix, env={})
    fixtures = Path(__file__).parent/'fixtures'
    probe = tmp_path/'trace.so'
    probe.write_bytes(b'synthetic, never loaded')
    profile = fixtures/'estimator_loopback_udp.xml'
    parent = dict(os.environ)
    configure_clock_bridge(rig, clock_participant_profile=clock, intake_probe=probe,
        imu_participant_profile=fixtures/'imu_loopback_udp.xml',
        lidar_participant_profile=fixtures/'lidar_loopback_udp.xml',
        estimator_participant_profile=profile if loopback else None)
    ns = dict(localization=SimpleNamespace(Node=lambda **kwargs: kwargs))
    source = rig.clock_authority.read_text()
    compile(source, 'authority', 'exec')
    exec(source[source.index('_original_node ='):], ns)
    node = ns['localization'].Node
    env = node(name='rover_point_lio', additional_env={'KEEP':'yes'})['additional_env']
    assert env['KEEP']=='yes' and env['ROVER_INTAKE_TRACE']==str(folder/'intake.bin')
    assert node(name='rover_body_odometry') == {'name':'rover_body_odometry'}
    assert dict(os.environ) == parent and 'FASTRTPS_DEFAULT_PROFILES_FILE' not in rig.env
    copy = folder/'estimator-participant-profile.xml'
    assert copy.exists() == loopback
    if loopback:
        assert copy.read_bytes() == profile.read_bytes()
        assert env['FASTRTPS_DEFAULT_PROFILES_FILE']==str(copy)
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE']=='SYSTEM_DEFAULT'
        assert env['RMW_FASTRTPS_USE_QOS_FROM_XML']=='0'
    else:
        assert not any(key.startswith(('ROS_', 'FAST', 'RMW_')) for key in env)
    for sensor in ('clock','imu','lidar'):
        assert (folder/(sensor+'-participant-profile.xml')).exists()
        script, = folder.glob('launch-'+sensor+'*.py')
        assert str(copy) not in script.read_text()
    manifest = json.loads((folder/'clock-bridge-manifest.json').read_text())
    assert bool(configuration_identity(manifest)['estimator_participant_profile_sha256']) == loopback
    with pytest.raises(AssertionError, match='requalify'):
        require_qualified_configuration(configuration_identity(manifest), prefix, clock)


def test_stationary_estimator_profile_identity(tmp_path):
    prefix, clock = fixture(tmp_path)
    folder = tmp_path/'stationary'
    folder.mkdir()
    rig = SimpleNamespace(folder=folder, clock_bridge_prefix=prefix, env={})
    profiles = [Path(__file__).parent/'fixtures'/f'{name}_loopback_udp.xml'
                for name in ('imu', 'lidar', 'estimator')]
    imu, lidar, estimator = profiles
    configure_clock_bridge(rig, clock_participant_profile=clock, clock_publication_mode='SYNCHRONOUS',
                           imu_participant_profile=imu, lidar_participant_profile=lidar,
                           estimator_participant_profile=estimator)
    source = rig.clock_authority.read_text()
    assert 'LD_PRELOAD' not in source and 'ROVER_INTAKE_TRACE' not in source
    recorded = configuration_identity(json.loads((folder/'clock-bridge-manifest.json').read_text()))
    require_qualified_configuration(recorded, prefix, clock, *profiles)
    for other in (None, lidar):
        with pytest.raises(AssertionError, match='requalify'):
            require_qualified_configuration(recorded, prefix, clock, imu, lidar, other)
    with pytest.raises(AssertionError, match='requalify'):
        require_qualified_configuration(dict(recorded, estimator_participant_profile_sha256=None),
                                       prefix, clock, *profiles)


def test_selector_setting_code_and_procedure_invalidate_reports(tmp_path):
    prefix, clock = fixture(tmp_path)
    files = Path(__file__).parent/'fixtures'
    args = (prefix, clock, *(files/f'{sensor}_loopback_udp.xml' for sensor in ('imu','lidar','estimator')))
    setup = dict(enabled=True, files={'selector':'executable','authority':'core'},
                 launch_sha256='launch', argument='experimental_track_clock_wait:=true')
    with patch('clock_bridge_trial.selector_identity', return_value=setup):
        current = requested_configuration(*args, track_clock_wait=True)
        require_qualified_configuration(current, *args, track_clock_wait=True)
        for stale in (requested_configuration(*args), dict(current, setup_source_sha256='old'),
                      dict(current, selector=dict(setup, enabled=False)),
                      dict(current, selector=dict(setup, launch_sha256='old')),
                      dict(current, selector=dict(setup, files=dict(setup['files'], selector='old'))),
                      dict(current, selector=dict(setup, files=dict(setup['files'], authority='old')))):
            with pytest.raises(AssertionError, match='requalify'):
                require_qualified_configuration(stale, *args, track_clock_wait=True)
        with pytest.raises(AssertionError, match='requalify'):
            require_qualified_configuration(current, *args)
