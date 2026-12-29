"""Standalone, lifecycle-managed Nav2 local costmap; no navigation behaviors."""
import json
import math
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from importlib.util import spec_from_file_location, module_from_spec

ROVER=Path(__file__).resolve().parents[2]


def module(path,name):
    spec=spec_from_file_location(name,path); result=module_from_spec(spec)
    spec.loader.exec_module(result); return result


def parameters(costmap_config,perception_config,lidar_config,imu_config):
    config=yaml.safe_load(Path(costmap_config).read_text())['local_costmap']['ros__parameters']
    perception=yaml.safe_load(Path(perception_config).read_text())['rover_perception']['ros__parameters']
    warning=perception['health.warning_sec']; unavailable=perception['health.unavailable_sec']
    if not all(isinstance(v,(float,int)) and math.isfinite(v) for v in [warning,unavailable]) or not 0<warning<unavailable:
        raise ValueError('Invalid perception health timeouts')
    if not 0<perception['max_scan_age_sec']<=warning:
        raise ValueError('Acquisition age must not exceed health warning timeout')
    config.update({'health.warning_sec':warning,'health.unavailable_sec':unavailable,
                   'health.max_observation_age_sec':perception['max_scan_age_sec'],
                   'health.future_tolerance_sec':perception['future_tolerance_sec'],
                   'health.range_max_m':perception['range_max_m'],'health.sensor_frame':perception['sensor_frame']})
    lidar=yaml.safe_load(Path(lidar_config).read_text())
    config['health.range_min_m']=float(lidar['scan']['range_min_m'])
    for key in ['width','height','resolution','update_frequency','publish_frequency','footprint_padding']:
        value=config[key]
        if not isinstance(value,(int,float)) or not math.isfinite(value) or value<0 or (key!='footprint_padding' and value==0):
            raise ValueError('Invalid costmap '+key)
    if config['publish_frequency']>config['update_frequency']: raise ValueError('Publish rate exceeds update rate')
    if config['update_frequency']>50: raise ValueError('Update rate exceeds guarded host timer rate')
    if config['width']*config['height']/config['resolution']**2>4_000_000: raise ValueError('Costmap exceeds prototype cell budget')
    if config['global_frame']!='odom' or config['robot_base_frame']!='base_link': raise ValueError('Unsupported frame contract')
    if not config['rolling_window'] or not isinstance(config['track_unknown_space'], bool):
        raise ValueError('Rolling map and boolean unknown-space policy required')
    # The shared YAML is also a pinned wheel-demo input. Apply the navigation
    # policy here so both the public map and raw snapshots start unmarked cells free.
    config['track_unknown_space'] = False
    if config['plugins']!=['obstacle_layer','inflation_layer']: raise ValueError('Only approved obstacle/inflation layers are supported')
    obstacle=config['obstacle_layer']
    if obstacle['plugin'] != 'nav2_costmap_2d::ObstacleLayer':
        raise ValueError('Only stock obstacle marking is supported')
    obstacle['plugin'] = 'rover_map_bridge::AuditedObstacleLayer'
    if any(obstacle[source]['clearing'] for source in ['marking','clearing']) or obstacle['footprint_clearing_enabled']:
        raise ValueError('Clearing remains gated on 3D pass-over validation')
    if not obstacle['marking']['marking'] or obstacle['clearing']['marking']:
        raise ValueError('Distinct marking/clearing source roles are required')
    for key in ['inflation_radius','cost_scaling_factor']:
        if not math.isfinite(config['inflation_layer'][key]) or config['inflation_layer'][key]<=0:
            raise ValueError('Invalid inflation '+key)
    cap=perception['range_max_m']; minimum=lidar['scan']['range_min_m']
    if not minimum<cap<=lidar['scan']['range_max_m']: raise ValueError('Inconsistent observation ranges')
    for source in ['marking','clearing']:
        settings=obstacle[source]
        if settings['sensor_frame']!=perception['sensor_frame']: raise ValueError('Sensor origin frame mismatch')
        if settings['topic']!='/perception/costmap_input/'+source:
            raise ValueError('Costmap observations must pass guarded ingress')
        settings['expected_update_rate']=warning
        if not 0<settings['observation_persistence']<=perception['max_scan_age_sec']: raise ValueError('Invalid observation persistence')
        settings.update(obstacle_min_range=0.0,obstacle_max_range=cap+2*config['resolution'],
                        raytrace_min_range=minimum,raytrace_max_range=cap+2*config['resolution'])
    model=module(ROVER/'launch/robot_model.py','costmap_model')
    footprint=module(Path(__file__).with_name('footprint_geometry.py'),'costmap_footprint')
    config['footprint']=json.dumps(footprint.footprint(model.robot_description(imu_config,lidar_config)))
    return config


def start(context):
    value=lambda key:LaunchConfiguration(key).perform(context)
    config=parameters(*(value(key) for key in ['costmap_config','perception_config','lidar_config','imu_config']))
    config['use_sim_time']=value('use_sim_time')=='true'
    # Jazzy's standalone executable creates a lifecycle node named costmap.
    # Namespace gives exactly /local_costmap/costmap for the public grid.
    return [Node(package='rover_perception',executable='local_costmap',name='local_costmap',namespace='local_costmap',
                 parameters=[config],output='screen'),
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
                 name='perception_costmap_lifecycle_manager',output='screen',
                 parameters=[{'use_sim_time':config['use_sim_time'],'autostart':True,
                              'node_names':['/local_costmap/local_costmap'],'bond_timeout':0.0}])]


def generate_launch_description():
    defaults={'costmap_config':ROVER/'config/perception/costmap.yaml',
              'perception_config':ROVER/'config/perception/perception.yaml',
              'lidar_config':ROVER/'config/sensors/lidar.yaml','imu_config':ROVER/'config/sensors/imu.yaml'}
    return LaunchDescription([*(DeclareLaunchArgument(k,default_value=str(v)) for k,v in defaults.items()),
        DeclareLaunchArgument('use_sim_time',default_value='true',choices=['true','false']),OpaqueFunction(function=start)])
