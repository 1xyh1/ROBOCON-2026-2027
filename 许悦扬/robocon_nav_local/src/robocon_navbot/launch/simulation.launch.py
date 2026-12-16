"""启动完整 ROBOCON 场地、小车、传感器及真值 TF。"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('robocon_navbot')
    world_file = os.path.join(pkg_share, 'worlds', 'robocon2027.world')
    urdf_file = os.path.join(pkg_share, 'urdf', 'omni_bot.urdf.xacro')

    robot_description = xacro.process_file(urdf_file).toxml()

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(pkg_share, 'models') + os.pathsep + os.environ.get('GAZEBO_MODEL_PATH', '')),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', pkg_share + os.pathsep + os.environ.get('GAZEBO_RESOURCE_PATH', '')),
        DeclareLaunchArgument('gui', default_value='true',
                              description='是否启动 gzclient'),
        DeclareLaunchArgument('init_x', default_value='4.5'),
        DeclareLaunchArgument('init_y', default_value='-4.5'),
        DeclareLaunchArgument('init_z', default_value='0.02'),
        DeclareLaunchArgument('init_yaw', default_value='0.0'),

        # gzserver 默认加载 libgazebo_ros_init.so (发布 /clock)
        # 注意: force_system 插件会干扰 sensor 更新, 必须禁用
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('gazebo_ros'),
                             'launch', 'gazebo.launch.py')),
            launch_arguments={'world': world_file,
                              'gui': LaunchConfiguration('gui'), 'pause': 'false',
                              'force_system': 'false'}.items(),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': True,
                         'robot_description': robot_description}],
        ),

        # 轮子是 revolute 关节, 需要 joint_states 来源
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            parameters=[{'use_sim_time': True,
                         'robot_description': robot_description}],
        ),

        # odom->base_footprint tf 用真值广播 (见 scripts/ground_truth_tf.py)
        ExecuteProcess(
            cmd=['python3', os.path.join(pkg_share, 'scripts', 'ground_truth_tf.py'),
                 '--ros-args', '-p', 'use_sim_time:=true'],
            output='screen',
        ),

        # 默认在地面 (4.5, -4.5) 出生，留 0.02 米落地间隙
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'omni_bot',
                       '-topic', 'robot_description',
                       '-x', LaunchConfiguration('init_x'),
                       '-y', LaunchConfiguration('init_y'),
                       '-z', LaunchConfiguration('init_z'),
                       '-Y', LaunchConfiguration('init_yaw')],
            output='screen',
        ),
    ])
