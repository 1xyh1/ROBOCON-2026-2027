"""完整导航入口：默认启动 Gazebo，并使用仿真真值定位。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    share=Path(get_package_share_directory('robocon_navbot'))
    value=lambda name: LaunchConfiguration(name).perform(context)
    localization=value('localization')
    map_name=value('map')
    if localization not in ('ground_truth','amcl'):
        raise ValueError('localization must be ground_truth or amcl')
    if map_name not in ('ground','l1','l2','full_field'):
        raise ValueError('map must be ground/l1/l2/full_field')
    controller=value('controller')
    if controller not in ('dwb','rpp'):
        raise ValueError('controller must be dwb or rpp')
    actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share/'launch/simulation.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_simulation')),
        launch_arguments={k:value(k) for k in ('gui','init_x','init_y','init_z','init_yaw')}.items())]
    params=str(share/'config/nav2_params.yaml')
    rpp_params=str(share/'config/nav2_rpp_params.yaml')
    def nav_node(name,package,executable,extra=None):
        # FollowPath 覆盖文件仅对 controller_server 生效。
        files=[params]+([rpp_params] if name=='controller_server' and controller=='rpp' else [])
        return Node(package=package,executable=executable,name=name,output='screen',
                    parameters=files+[{'use_sim_time':True}]+([extra] if extra else []))
    managed=['map_server','planner_server','controller_server','behavior_server','bt_navigator']
    actions.append(nav_node('map_server','nav2_map_server','map_server',
                            {'yaml_filename':str(share/'maps'/f'{map_name}.yaml')}))
    if localization=='amcl':
        actions.append(nav_node('amcl','nav2_amcl','amcl',
                                {'initial_pose.x':float(value('init_x')),
                                 'initial_pose.y':float(value('init_y')),
                                 'initial_pose.yaw':float(value('init_yaw'))}))
        managed.insert(1,'amcl')
    else:
        # odom already uses Gazebo world x/y. Only this node anchors map->odom.
        actions.append(Node(package='tf2_ros',executable='static_transform_publisher',
                            name='simulation_map_anchor',output='screen',
                            arguments=['--x','0','--y','0','--z','0',
                                       '--roll','0','--pitch','0','--yaw','0',
                                       '--frame-id','map','--child-frame-id','odom'],
                            parameters=[{'use_sim_time':True}]))
    for name,package in [('planner_server','nav2_planner'),('controller_server','nav2_controller'),
                         ('behavior_server','nav2_behaviors'),('bt_navigator','nav2_bt_navigator')]:
        extra={'default_nav_to_pose_bt_xml':str(share/'config/br_follow_path.xml')} if name=='bt_navigator' else None
        actions.append(nav_node(name,package,name,extra))
    actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
                        name='lifecycle_manager_navigation',output='screen',
                        parameters=[{'use_sim_time':True,'autostart':True,'node_names':managed}]))
    actions.append(Node(package='rviz2',executable='rviz2',name='rviz2',
                        condition=IfCondition(LaunchConfiguration('rviz')),
                        arguments=['-d',str(share/'rviz/navbot.rviz')],
                        parameters=[{'use_sim_time':True}]))
    actions.append(ExecuteProcess(
        cmd=['python3',str(share/'scripts/map_switcher.py'),'--ros-args',
             '-p',f'initial_map:={map_name}','-p','use_sim_time:=true'],
        condition=IfCondition(LaunchConfiguration('switch_maps')),output='screen'))
    return actions


def generate_launch_description():
    defaults={'start_simulation':'true','gui':'true','rviz':'true','localization':'ground_truth',
              'init_x':'5.0','init_y':'-4.27','init_z':'0.02','init_yaw':'3.14159',
              'map':'ground','switch_maps':'true','controller':'rpp'}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
                             +[OpaqueFunction(function=_launch)])
