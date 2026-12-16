"""兼容总入口：委托给包含 Gazebo 的 navigation.launch.py。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults={'start_simulation':'true','gui':'true','rviz':'true','localization':'ground_truth',
              'init_x':'5.0','init_y':'-4.27','init_z':'0.02','init_yaw':'3.14159',
              'map':'ground','switch_maps':'true','controller':'rpp'}
    entry=Path(get_package_share_directory('robocon_navbot'))/'launch/navigation.launch.py'
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(entry)),
                                 launch_arguments={k:LaunchConfiguration(k) for k in defaults}.items())])
