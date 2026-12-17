from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = Path(share('stet_bot'))
    cfg = pkg / 'config'
    description = ParameterValue(xacro.process_file(str(pkg / 'urdf/courier.urdf.xacro')).toxml(), value_type=str)
    common = {'use_sim_time': True, 'robot_description': description}
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': [LaunchConfiguration('gz_mode'), ' -r ', str(pkg / 'worlds/room.sdf')]}.items())
    spawn = Node(package='ros_gz_sim', executable='create', arguments=[
        '-world', 'lab', '-name', 'courier', '-topic', 'robot_description', '-z', '0.005'])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': str(cfg / 'bridge.yaml')}])
    # Skid-steer wheel speed predicts forward travel but overstates yaw in turns.
    walls = Node(package='stet_bot', executable='wall_pose', parameters=[{'use_sim_time': True}])
    odometry = Node(package='robot_localization', executable='ekf_node', name='courier_ekf',
                    remappings=[('odometry/filtered', '/odom')], parameters=[{
                        'use_sim_time': True, 'frequency': 40., 'two_d_mode': True,
                        'base_link_frame': 'base_footprint', 'world_frame': 'odom',
                        'publish_tf': True, 'odom0': '/wheel_odom', 'imu0': '/imu',
                        'odom0_queue_size': 10, 'imu0_queue_size': 10,
                        'pose0': '/wall_pose', 'pose0_config': [i in (0, 1) for i in range(15)],
                        'odom0_config': [i in (6, 7) for i in range(15)],
                        'imu0_config': [i in (5, 11) for i in range(15)]}])
    planner = {'planning_plugins': ['ompl_interface/OMPLPlanner'],
               'response_adapters': ['default_planning_response_adapters/AddTimeOptimalParameterization',
                                     'default_planning_response_adapters/ValidateSolution'],
               'planner_configs': {'RRTConnect': {'type': 'geometric::RRTConnect'}},
               'arm': {'planner_configs': ['RRTConnect']}}
    move = Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                # Keep the controller plugin resident through rclcpp callback destruction.
                additional_env={'LD_PRELOAD': 'libmoveit_simple_controller_manager.so'}, parameters=[
        common, {'robot_description_semantic': (cfg / 'courier.srdf').read_text(),
                 'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
                 'ompl': planner, 'robot_description_planning': yaml.safe_load((cfg / 'joint_limits.yaml').read_text())},
        yaml.safe_load((cfg / 'moveit_controllers.yaml').read_text())])
    controllers = Node(package='controller_manager', executable='spawner', arguments=[
        'joint_state_broadcaster', 'arm_controller', 'hand_controller', '--controller-manager-timeout', '120'])
    return LaunchDescription([DeclareLaunchArgument('gz_mode', default_value=''), gz, Node(package='robot_state_publisher', executable='robot_state_publisher',
                                      parameters=[common]), bridge, walls, odometry, spawn, controllers, move])
