"""Start one live Lab 3 setup for mapping or for following saved-map routes."""

import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, filename, **arguments):
    source = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source)), launch_arguments=arguments.items())


def setup(context):
    workspace = Path(LaunchConfiguration('workspace').perform(context))
    lab = workspace / 'maps' / 'assignment3'
    config = Path(get_package_share_directory('l3s1_mapping')) / 'config'
    mode = LaunchConfiguration('mode').perform(context)
    map_path = Path(LaunchConfiguration('map').perform(context))
    if not map_path.is_absolute():
        map_path = workspace / map_path
    if mode == 'navigate' and not map_path.is_file():
        raise RuntimeError(f'Maze map does not exist: {map_path}')
    actions = []
    if LaunchConfiguration('hardware').perform(context) == 'true':
        actions.extend([
            include('ugv_bringup', 'bringup_imu_origin.launch.py',
                    odometry='external', lidar_crop='false', use_rviz='false'),
            ExecuteProcess(cmd=[sys.executable, str(lab / 'filter_lidar_scan.py')], output='screen'),
            Node(package='ugv_bringup', executable='odometry_inputs', name='odometry_inputs',
                 parameters=[str(lab / 'ekf_lidar_imu_only.yaml')], output='screen'),
            Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
                 name='rf2o_laser_odometry', parameters=[str(lab / 'rf2o_filtered.yaml')], output='screen'),
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 parameters=[str(lab / 'ekf_lidar_imu_only.yaml')],
                 remappings=[('/odometry/filtered', '/odom')], output='screen'),
        ])
    if LaunchConfiguration('vizanti').perform(context) == 'true':
        actions.append(include('vizanti_server', 'vizanti_server.launch.py',
                               default_widget_config=str(config / f'vizanti_{mode}.json')))
    if mode in ('mapping', 'explore'):
        live_slam = {'use_sim_time': False, 'do_loop_closing': False}
        if mode == 'explore':
            # Use observed rays from the first scan. The rover is stationary
            # until it has enough mapped free space to fit its footprint.
            live_slam['min_pass_through'] = 0
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            parameters=[str(lab / 'filtered_slam_params.yaml'), live_slam],
            output='screen',
        ))
    if mode in ('navigate', 'explore'):
        params = str(config / 'maze_navigation.yaml')
        if mode == 'navigate':
            actions.append(include('nav2_bringup', 'localization_launch.py', map=str(map_path),
                                   params_file=params, use_sim_time='false', use_composition='False'))
        actions.extend([
            Node(package='nav2_controller', executable='controller_server', name='controller_server',
                 parameters=[params], remappings=[('cmd_vel', '/maze/controller_cmd_vel')], output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_maze_controller',
                 parameters=[{'autostart': True, 'node_names': ['controller_server']}], output='screen'),
        ])
        if mode == 'navigate':
            actions.append(Node(package='l3s1_mapping', executable='maze_drive', parameters=[{
                'map_file': str(map_path), 'algorithm': LaunchConfiguration('algorithm').perform(context),
            }], output='screen'))
        else:
            actions.append(Node(package='l3s1_mapping', executable='maze_explore', parameters=[{
                'max_radius': float(LaunchConfiguration('max_radius').perform(context)),
                'max_seconds': float(LaunchConfiguration('max_seconds').perform(context)),
            }], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('workspace'),
        DeclareLaunchArgument('mode', default_value='navigate', choices=['navigate', 'mapping', 'explore']),
        DeclareLaunchArgument('map', default_value='maps/assignment3/maze.yaml'),
        DeclareLaunchArgument('algorithm', default_value='astar', choices=['astar', 'dijkstra']),
        DeclareLaunchArgument('hardware', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('vizanti', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('max_radius', default_value='4.0'),
        DeclareLaunchArgument('max_seconds', default_value='480.0'),
        OpaqueFunction(function=setup),
    ])
