from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('l3s1_mapping')) / 'config' / 'maze_slam.yaml'
    return LaunchDescription([
        Node(package='l3s1_mapping', executable='maze_tf', output='screen'),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[str(config)],
            output='screen',
        ),
    ])
