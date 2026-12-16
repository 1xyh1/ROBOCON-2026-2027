"""备用在线 SLAM；不要与 AMCL 导航同时启动。"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robocon_navbot')
    rviz_config = os.path.join(pkg_share, 'rviz', 'navbot.rviz')

    slam_params = {
        'use_sim_time': True,
        'base_frame': 'base_footprint',
        'odom_frame': 'odom',
        'scan_topic': '/scan',
        'mode': 'mapping',
        'resolution': 0.05,
    }

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params],
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
        ),
    ])
