import atexit
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def configure(params):
    def node(name):
        return params[name]['ros__parameters']

    node('amcl').update(scan_topic='/scan', update_min_d=.025, update_min_a=.035,
                        robot_model_type='nav2_amcl::OmniMotionModel',
                        alpha1=.002, alpha2=.002, alpha3=.002, alpha4=.002, alpha5=.002,
                        sigma_hit=.08, max_beams=120, set_initial_pose=True)
    # Keep the final rotation state unless the path becomes invalid.
    node('bt_navigator')['default_nav_to_pose_bt_xml'] = str(
        Path(share('nav2_bt_navigator')) / 'behavior_trees' /
        'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml')
    controller = node('controller_server')
    controller['progress_checker'].update(required_movement_radius=.08, movement_time_allowance=22.)
    controller['FollowPath'] = dict(
        plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        desired_linear_vel=.32, lookahead_dist=.35, rotate_to_heading_angular_vel=.55,
        rotate_to_heading_min_angle=.6, max_angular_accel=1.4, transform_tolerance=.3,
        min_approach_linear_velocity=.045, approach_velocity_scaling_dist=.35,
        stateful=True, use_collision_detection=True, use_rotate_to_heading=True)
    for name in controller['goal_checker_plugins']:
        controller[name].update(xy_goal_tolerance=0.018, yaw_goal_tolerance=0.04)
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        costmap['robot_radius'] = max(0.32, costmap.get('robot_radius', 0.0))
        if 'static_layer' not in costmap['plugins']:
            costmap['plugins'].insert(0, 'static_layer')
        costmap['static_layer'].update(enabled=True, map_topic='/map', map_subscribe_transient_local=True)
        layer = costmap['voxel_layer' if name == 'local_costmap' else 'obstacle_layer']
        layer.update(enabled=True, observation_sources='scan')
        layer['scan'].update(topic='/scan', data_type='LaserScan', marking=True, clearing=True)
        costmap['inflation_layer']['enabled'] = True
    for name in ('controller_server', 'velocity_smoother', 'behavior_server', 'collision_monitor'):
        node(name)['enable_stamped_cmd_vel'] = False
    monitor = node('collision_monitor')
    monitor.update(cmd_vel_in_topic='cmd_vel_smoothed', cmd_vel_out_topic='cmd_vel',
                   state_topic='collision_monitor_state', observation_sources=['scan'])
    monitor['scan'].update(topic='/scan', enabled=True)
    # Keep the predictive approach polygon; also stop for a close wall on any side.
    monitor['polygons'] = ['CloseStop', 'FootprintApproach']
    monitor['CloseStop'] = dict(type='polygon', action_type='stop', min_points=6,
                                points='[[0.42,0.27],[0.42,-0.27],[-0.36,-0.27],[-0.36,0.27]]',
                                enabled=True)
    return params


def launch_navigation(context):
    nav = Path(share('nav2_bringup'))
    params = configure(yaml.safe_load((nav / 'params/nav2_params.yaml').read_text()))
    tmp = TemporaryDirectory(prefix='courier_nav2_')
    atexit.register(tmp.cleanup)
    path = Path(tmp.name) / 'params.yaml'
    path.write_text(yaml.safe_dump(params, sort_keys=False))
    args = {'use_sim_time': 'true', 'params_file': str(path),
            'autostart': 'true', 'use_composition': 'False'}
    # Keep standalone bringup available. The demo starts each stage separately.
    stage = LaunchConfiguration('stage').perform(context)
    entry = {'all': 'bringup_launch.py', 'localization': 'localization_launch.py',
             'servers': 'navigation_launch.py'}[stage]
    if stage != 'servers':
        args['map'] = str(Path(share('stet_bot')) / 'config/room.yaml')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav / 'launch' / entry)),
        launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stage', default_value='all', choices=['all', 'localization', 'servers']),
        OpaqueFunction(function=launch_navigation)
    ])
