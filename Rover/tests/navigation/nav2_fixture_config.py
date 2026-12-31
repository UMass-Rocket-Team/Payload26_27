"""C-only stock server parameters; synthetic free map, shared model footprint."""

import importlib.util
import json
from dataclasses import replace

import yaml

from rover_navigation.reference import ReferenceConfig
from rover_navigation.tracking import load_tracking_config


NAMESPACE = '/navigation_c_fixture'


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def profile(root, *, controller_rate_hz=None):
    tracking = load_tracking_config(root / 'config/navigation/tracking.yaml')
    if controller_rate_hz is not None:
        tracking = replace(tracking, controller_rate_hz=controller_rate_hz)
    reference = ReferenceConfig(**yaml.safe_load((root / 'config/navigation/reference.yaml').read_text()))
    cnc = yaml.safe_load((root / 'config/rover_control/cnc.yaml').read_text())['command_gateway']['ros__parameters']
    perception = yaml.safe_load((root / 'config/perception/costmap.yaml').read_text())['local_costmap']['ros__parameters']
    if (tracking.translation_mps > cnc['linear_velocity']['max']
            or tracking.spin_radps > cnc['angular_velocity']['max']
            or tracking.minimum_approach_mps > reference.stationary_linear_mps):
        raise ValueError('tracking candidate exceeds shared velocity/stationary envelope')
    model = module(root / 'launch/robot_model.py', 'navigation_fixture_model')
    footprint = module(root / 'launch/perception/footprint_geometry.py', 'navigation_fixture_footprint')
    polygon = footprint.footprint(model.robot_description(root / 'config/sensors/imu.yaml', root / 'config/sensors/lidar.yaml'))
    common = dict(use_sim_time=True, bond_heartbeat_period=0.0)
    controller = dict(common, controller_frequency=tracking.controller_rate_hz, enable_stamped_cmd_vel=True,
                      odom_topic=NAMESPACE + '/odom',
                      min_x_velocity_threshold=0.0, min_y_velocity_threshold=0.0, min_theta_velocity_threshold=0.0,
                      progress_checker_plugins=['progress'], goal_checker_plugins=['stopped'],
                      controller_plugins=['FollowPath'], failure_tolerance=0.0, publish_zero_velocity=True,
                      progress={'plugin': 'nav2_controller::SimpleProgressChecker',
                                'required_movement_radius': 0.05, 'movement_time_allowance': 3.0},
                      stopped={'plugin': 'nav2_controller::StoppedGoalChecker',
                               'xy_goal_tolerance': tracking.position_tolerance_m,
                               'yaw_goal_tolerance': tracking.heading_tolerance_rad, 'stateful': False,
                               'trans_stopped_velocity': reference.stationary_linear_mps,
                               'rot_stopped_velocity': reference.stationary_angular_radps},
                      FollowPath={'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                                  'desired_linear_vel': tracking.translation_mps, 'lookahead_dist': tracking.lookahead_m,
                                  'use_velocity_scaled_lookahead_dist': False, 'use_rotate_to_heading': False,
                                  'allow_reversing': False, 'use_collision_detection': True,
                                  'max_angular_accel': cnc['angular_acceleration']['max'],
                                  'rotate_to_heading_angular_vel': tracking.spin_radps,
                                  'min_approach_linear_velocity': tracking.minimum_approach_mps,
                                  'approach_velocity_scaling_dist': tracking.approach_distance_m,
                                  'use_regulated_linear_velocity_scaling': True,
                                  'regulated_linear_scaling_min_radius': tracking.curvature_radius_m,
                                  'regulated_linear_scaling_min_speed': tracking.curvature_min_mps,
                                  'use_cost_regulated_linear_velocity_scaling': False})
    costmap = dict(common, global_frame=reference.odom_frame, robot_base_frame=reference.body_frame,
                   rolling_window=False, track_unknown_space=False, always_send_full_costmap=True,
                   footprint=json.dumps(polygon), plugins=['static_layer', 'inflation_layer'],
                   static_layer={'plugin': 'nav2_costmap_2d::StaticLayer',
                                 'map_topic': NAMESPACE + '/fixture_map', 'map_subscribe_transient_local': True,
                                 'subscribe_to_updates': False},
                   inflation_layer=perception['inflation_layer'])
    for name in ('width', 'height', 'resolution', 'update_frequency', 'publish_frequency',
                 'footprint_padding', 'transform_tolerance'):
        costmap[name] = perception[name]
    behavior = dict(common, enable_stamped_cmd_vel=True, cycle_frequency=tracking.controller_rate_hz,
                    behavior_plugins=['spin'], spin={'plugin': 'nav2_behaviors::Spin'},
                    local_frame=reference.odom_frame, global_frame=reference.odom_frame,
                    robot_base_frame=reference.body_frame, transform_tolerance=costmap['transform_tolerance'],
                    local_costmap_topic=NAMESPACE + '/local_costmap/costmap_raw',
                    local_footprint_topic=NAMESPACE + '/local_costmap/published_footprint',
                    max_rotational_vel=tracking.spin_radps, min_rotational_vel=tracking.spin_min_radps,
                    rotational_acc_lim=cnc['angular_acceleration']['max'], simulate_ahead_time=2.0)
    values = {NAMESPACE + '/controller_server': {'ros__parameters': controller},
              NAMESPACE + '/local_costmap/local_costmap': {'ros__parameters': costmap},
              NAMESPACE + '/behavior_server': {'ros__parameters': behavior}}
    return tracking, reference, cnc, values, polygon
