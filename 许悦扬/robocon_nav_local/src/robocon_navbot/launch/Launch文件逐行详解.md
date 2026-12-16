# Launch 文件中文逐行详解（定位与切图修订版）

已与四个当前源码重新逐行对齐。默认改成 Gazebo 真值定位，AMCL 保留实验选项；不是宣称实车定位已验证。

## 调用关系

~~~text
bringup（兼容入口）→ navigation（完整入口）
  ├─ simulation（start_simulation 默认 true）→ Gazebo + 小车 + 真值 TF
  ├─ ground_truth：固定 map→odom，不启动 AMCL
  ├─ amcl：AMCL 发布 map→odom，不启动固定锚点
  ├─ map_server、规划、控制、行为、行为树、生命周期
  ├─ RViz（可选）
  └─ map_switcher（可选）
备用：simulation + slam，不同时启动 navigation
~~~

DeclareLaunchArgument 声明流程参数，LaunchConfiguration 延迟读取；Node(parameters) 传节点参数，arguments/cmd 传程序命令行。OpaqueFunction 在上下文就绪后读取实际值并按定位模式构造节点。动作排列不保证节点完成初始化。

包索引定位安装 share，不依赖 Windows 路径。CMake 安装 models/worlds/urdf/maps/launch/scripts/config/rviz。Gazebo world 来自 worlds/robocon2027.world，model:// 经 GAZEBO_MODEL_PATH 查 models；机器人由 xacro 展开 omni_bot.urdf.xacro。地图 YAML 的 image 相对 YAML 所在目录定位。外部 gazebo_ros、Nav2、tf2_ros、robot_state_publisher、slam_toolbox 由虚拟机安装。

## bringup.launch.py

### 完整源码

~~~text
001 """兼容总入口：委托给包含 Gazebo 的 navigation.launch.py。"""
002 from pathlib import Path
003 from ament_index_python.packages import get_package_share_directory
004 from launch import LaunchDescription
005 from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
006 from launch.launch_description_sources import PythonLaunchDescriptionSource
007 from launch.substitutions import LaunchConfiguration
008 
009 
010 def generate_launch_description():
011     defaults={'start_simulation':'true','gui':'true','rviz':'true','localization':'ground_truth',
012               'init_x':'4.5','init_y':'-4.5','init_z':'0.02','init_yaw':'0.0',
013               'map':'ground','switch_maps':'true'}
014     entry=Path(get_package_share_directory('robocon_navbot'))/'launch/navigation.launch.py'
015     return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[
016         IncludeLaunchDescription(PythonLaunchDescriptionSource(str(entry)),
017                                  launch_arguments={k:LaunchConfiguration(k) for k in defaults}.items())])
~~~

### 逐行解释

| 行号 | 说明 |
|---|---|
| 1 | 文件说明字符串，描述用途；真正行为由后面的启动动作定义。 |
| 2 | Python 标准库 Path，用 / 拼接路径，用 str() 转成接口所需字符串。 |
| 3 | ROS 的包索引查询函数：从当前 source 后的 ament 索引寻找指定包的安装 share 目录，不是查找当前目录的源码。 |
| 4 | 启动描述容器：保存启动动作列表。它不是 ROS 节点，也不是已经运行的进程。 |
| 5 | 导入通用启动动作：DeclareLaunchArgument 声明启动参数；ExecuteProcess 运行普通进程；IncludeLaunchDescription 包含子入口；SetEnvironmentVariable 设置启动环境。本行只导入列出的项。 |
| 6 | Python launch 加载器：包装文件路径，供 IncludeLaunchDescription 加载文件并调用其标准入口。 |
| 7 | 导入延迟替换工具。LaunchConfiguration 在启动时读取配置；PythonExpression 在启动时算表达式。slam 当前导入 LaunchConfiguration 但没有使用。 |
| 8 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 9 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 10 | Python launch 标准入口，ROS 加载后调用，返回 LaunchDescription；没有普通脚本 main() 也能启动。 |
| 11 | 开始 defaults 字典，默认包含仿真和两个窗口，默认定位模式 ground_truth。 |
| 12 | 默认出生 x/y/z 为 4.5/-4.5/0.02 米，朝向为 0 弧度。 |
| 13 | 默认初始地图 ground，启动切图脚本，结束参数字典。 |
| 14 | 定位新包 navigation.launch.py。它现在包含仿真，总入口不再另开 Gazebo。 |
| 15 | 字典推导逐个声明参数，然后在列表后追加子入口包含动作。 |
| 16 | 用 Python 文件加载器包装导航入口路径。 |
| 17 | 将全部参数同名传给 navigation；LaunchConfiguration 延迟读取用户值，.items() 提供键值对，结束启动描述。 |

## navigation.launch.py

### 完整源码

~~~text
001 """完整导航入口：默认启动 Gazebo，并使用仿真真值定位。"""
002 from pathlib import Path
003 from ament_index_python.packages import get_package_share_directory
004 from launch import LaunchDescription
005 from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
006 from launch.conditions import IfCondition
007 from launch.launch_description_sources import PythonLaunchDescriptionSource
008 from launch.substitutions import LaunchConfiguration
009 from launch_ros.actions import Node
010 
011 
012 def _launch(context):
013     share=Path(get_package_share_directory('robocon_navbot'))
014     value=lambda name: LaunchConfiguration(name).perform(context)
015     localization=value('localization')
016     map_name=value('map')
017     if localization not in ('ground_truth','amcl'):
018         raise ValueError('localization must be ground_truth or amcl')
019     if map_name not in ('ground','l1','l2','full_field'):
020         raise ValueError('map must be ground/l1/l2/full_field')
021     actions=[IncludeLaunchDescription(
022         PythonLaunchDescriptionSource(str(share/'launch/simulation.launch.py')),
023         condition=IfCondition(LaunchConfiguration('start_simulation')),
024         launch_arguments={k:value(k) for k in ('gui','init_x','init_y','init_z','init_yaw')}.items())]
025     params=str(share/'config/nav2_params.yaml')
026     def nav_node(name,package,executable,extra=None):
027         return Node(package=package,executable=executable,name=name,output='screen',
028                     parameters=[params,{'use_sim_time':True},extra or {}])
029     managed=['map_server','planner_server','controller_server','behavior_server','bt_navigator']
030     actions.append(nav_node('map_server','nav2_map_server','map_server',
031                             {'yaml_filename':str(share/'maps'/f'{map_name}.yaml')}))
032     if localization=='amcl':
033         actions.append(nav_node('amcl','nav2_amcl','amcl',
034                                 {'initial_pose.x':float(value('init_x')),
035                                  'initial_pose.y':float(value('init_y')),
036                                  'initial_pose.yaw':float(value('init_yaw'))}))
037         managed.insert(1,'amcl')
038     else:
039         # odom already uses Gazebo world x/y. Only this node anchors map->odom.
040         actions.append(Node(package='tf2_ros',executable='static_transform_publisher',
041                             name='simulation_map_anchor',output='screen',
042                             arguments=['--x','0','--y','0','--z','0',
043                                        '--roll','0','--pitch','0','--yaw','0',
044                                        '--frame-id','map','--child-frame-id','odom'],
045                             parameters=[{'use_sim_time':True}]))
046     for name,package in [('planner_server','nav2_planner'),('controller_server','nav2_controller'),
047                          ('behavior_server','nav2_behaviors'),('bt_navigator','nav2_bt_navigator')]:
048         actions.append(nav_node(name,package,name))
049     actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
050                         name='lifecycle_manager_navigation',output='screen',
051                         parameters=[{'use_sim_time':True,'autostart':True,'node_names':managed}]))
052     actions.append(Node(package='rviz2',executable='rviz2',name='rviz2',
053                         condition=IfCondition(LaunchConfiguration('rviz')),
054                         arguments=['-d',str(share/'rviz/navbot.rviz')],
055                         parameters=[{'use_sim_time':True}]))
056     actions.append(ExecuteProcess(
057         cmd=['python3',str(share/'scripts/map_switcher.py'),'--ros-args',
058              '-p',f'initial_map:={map_name}','-p','use_sim_time:=true'],
059         condition=IfCondition(LaunchConfiguration('switch_maps')),output='screen'))
060     return actions
061 
062 
063 def generate_launch_description():
064     defaults={'start_simulation':'true','gui':'true','rviz':'true','localization':'ground_truth',
065               'init_x':'4.5','init_y':'-4.5','init_z':'0.02','init_yaw':'0.0',
066               'map':'ground','switch_maps':'true'}
067     return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
068                              +[OpaqueFunction(function=_launch)])
~~~

### 逐行解释

| 行号 | 说明 |
|---|---|
| 1 | 文件说明字符串，描述用途；真正行为由后面的启动动作定义。 |
| 2 | Python 标准库 Path，用 / 拼接路径，用 str() 转成接口所需字符串。 |
| 3 | ROS 的包索引查询函数：从当前 source 后的 ament 索引寻找指定包的安装 share 目录，不是查找当前目录的源码。 |
| 4 | 启动描述容器：保存启动动作列表。它不是 ROS 节点，也不是已经运行的进程。 |
| 5 | 导入参数声明、进程启动、包含子入口和 OpaqueFunction。OpaqueFunction 在上下文建立后调用 _launch，读取实际参数并按模式构造节点。 |
| 6 | 导入条件判断 IfCondition。navigation 用它控制 RViz 和切图；simulation 当前未使用这一导入。 |
| 7 | Python launch 加载器：包装文件路径，供 IncludeLaunchDescription 加载文件并调用其标准入口。 |
| 8 | 导入延迟替换工具。LaunchConfiguration 在启动时读取配置；PythonExpression 在启动时算表达式。slam 当前导入 LaunchConfiguration 但没有使用。 |
| 9 | ROS 专用启动动作：按 package 找包、按 executable 找程序，再传节点名、参数、命令行参数等。Node 对象描述启动动作，并非业务算法本身。 |
| 10 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 11 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 12 | _launch 是运行阶段的回调，context 内有实际参数，后面的 OpaqueFunction 调用它。 |
| 13 | 查包索引并定位新包安装 share 目录。 |
| 14 | lambda 短函数读取 LaunchConfiguration(name).perform(context)，得到实际参数字符串。 |
| 15 | 读取 localization，决定 AMCL 或真值模式。 |
| 16 | 读取初始地图名字。 |
| 17 | 检查定位模式是否在允许名单内。 |
| 18 | 模式非法直接报错，不静默选择 TF 来源。 |
| 19 | 检查地图名字在四张生成地图名单内。 |
| 20 | 地图非法时报错，不拼任意路径。 |
| 21 | 创建动作列表，首先包含 simulation。 |
| 22 | 包装本包 simulation.launch.py 完整路径。 |
| 23 | start_simulation=false 时不运行仿真子入口；已单独开 Gazebo 时使用。 |
| 24 | 传 gui、出生 x/y/z/yaw 的实际值给仿真，结束包含动作和列表。 |
| 25 | 定位通用 Nav2 参数 YAML。 |
| 26 | 定义辅助函数，输入节点名、包、程序与额外参数。 |
| 27 | 返回 Node 动作，指定可执行文件、节点名和终端输出。 |
| 28 | 参数依次是 YAML、仿真时钟字典、额外覆盖字典；没有额外参数用空字典。 |
| 29 | 生命周期名单默认没有 AMCL，真值模式不会创建它。 |
| 30 | 追加地图服务器动作。 |
| 31 | 以已校验地图名直接拼 maps/<名字>.yaml，覆盖 yaml_filename。 |
| 32 | 仅 AMCL 模式进入此分支。 |
| 33 | 开始创建 AMCL 节点。 |
| 34 | 初始 x 转 float，覆盖 initial_pose.x。 |
| 35 | 初始 y 转 float，覆盖 initial_pose.y。 |
| 36 | 初始 yaw 转 float，覆盖 initial_pose.yaw，结束节点追加。 |
| 37 | 将 AMCL 插入生命周期名单第 2 位。 |
| 38 | 否则进入真值分支，与 AMCL 互斥。 |
| 39 | 注释：真值 odom 已是世界 x/y，地图同原点，可用单位变换。 |
| 40 | 从 tf2_ros 启动 static_transform_publisher，不再由 AMCL 改 map→odom。 |
| 41 | 节点名 simulation_map_anchor，日志显示终端。 |
| 42 | 命令参数平移 x/y/z 全为 0。 |
| 43 | 旋转 roll/pitch/yaw 全为 0。 |
| 44 | 指定父系 map、子系 odom；机器人运动由下游真值 TF 表达。 |
| 45 | 启用仿真时钟并结束动作；此分支没有 AMCL，避免重复 map→odom 发布者。 |
| 46 | 开始循环创建规划与控制服务器，列表项是节点名和包名。 |
| 47 | 补行为服务器与行为树导航器，结束循环列表。 |
| 48 | 通过辅助函数追加每个节点；这里程序名与节点名相同。 |
| 49 | 追加生命周期管理器。 |
| 50 | 指定管理器名称和日志输出。 |
| 51 | 自动配置激活实际 managed 名单，不等待未创建的 AMCL。 |
| 52 | 追加 RViz 动作。 |
| 53 | rviz=false 时跳过窗口。 |
| 54 | -d 加载本包 RViz 布局。 |
| 55 | 给 RViz 仿真时钟，结束追加。 |
| 56 | 追加普通 Python 切图进程。 |
| 57 | 命令为 python3、脚本安装路径以及 --ros-args。 |
| 58 | 同步 initial_map 和地图服务器初始地图，启用仿真时钟。 |
| 59 | switch_maps=false 时跳过脚本，日志显示终端。 |
| 60 | 返回动作列表给 OpaqueFunction 执行。 |
| 61 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 62 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 63 | Python launch 标准入口，ROS 加载后调用，返回 LaunchDescription；没有普通脚本 main() 也能启动。 |
| 64 | 开始默认值字典，start_simulation=true，两个窗口打开，localization=ground_truth。 |
| 65 | 默认出生位置与朝向，单位米和弧度。 |
| 66 | 默认地图 ground，切图打开，结束字典。 |
| 67 | 字典推导声明全部启动参数。 |
| 68 | 加入 OpaqueFunction，运行时调用 _launch(context) 构建启动图。 |

## simulation.launch.py

### 完整源码

~~~text
001 """启动完整 ROBOCON 场地、小车、传感器及真值 TF。"""
002 import os
003 
004 from ament_index_python.packages import get_package_share_directory
005 
006 from launch import LaunchDescription
007 from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
008 from launch.conditions import IfCondition
009 from launch.launch_description_sources import PythonLaunchDescriptionSource
010 from launch.substitutions import LaunchConfiguration
011 
012 from launch_ros.actions import Node
013 
014 import xacro
015 
016 
017 def generate_launch_description():
018     pkg_share = get_package_share_directory('robocon_navbot')
019     world_file = os.path.join(pkg_share, 'worlds', 'robocon2027.world')
020     urdf_file = os.path.join(pkg_share, 'urdf', 'omni_bot.urdf.xacro')
021 
022     robot_description = xacro.process_file(urdf_file).toxml()
023 
024     return LaunchDescription([
025         SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(pkg_share, 'models') + os.pathsep + os.environ.get('GAZEBO_MODEL_PATH', '')),
026         SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', pkg_share + os.pathsep + os.environ.get('GAZEBO_RESOURCE_PATH', '')),
027         DeclareLaunchArgument('gui', default_value='true',
028                               description='是否启动 gzclient'),
029         DeclareLaunchArgument('init_x', default_value='4.5'),
030         DeclareLaunchArgument('init_y', default_value='-4.5'),
031         DeclareLaunchArgument('init_z', default_value='0.02'),
032         DeclareLaunchArgument('init_yaw', default_value='0.0'),
033 
034         # gzserver 默认加载 libgazebo_ros_init.so (发布 /clock)
035         # 注意: force_system 插件会干扰 sensor 更新, 必须禁用
036         IncludeLaunchDescription(
037             PythonLaunchDescriptionSource(
038                 os.path.join(get_package_share_directory('gazebo_ros'),
039                              'launch', 'gazebo.launch.py')),
040             launch_arguments={'world': world_file,
041                               'gui': LaunchConfiguration('gui'), 'pause': 'false',
042                               'force_system': 'false'}.items(),
043         ),
044 
045         Node(
046             package='robot_state_publisher',
047             executable='robot_state_publisher',
048             output='screen',
049             parameters=[{'use_sim_time': True,
050                          'robot_description': robot_description}],
051         ),
052 
053         # 轮子是 revolute 关节, 需要 joint_states 来源
054         Node(
055             package='joint_state_publisher',
056             executable='joint_state_publisher',
057             name='joint_state_publisher',
058             parameters=[{'use_sim_time': True,
059                          'robot_description': robot_description}],
060         ),
061 
062         # odom->base_footprint tf 用真值广播 (见 scripts/ground_truth_tf.py)
063         ExecuteProcess(
064             cmd=['python3', os.path.join(pkg_share, 'scripts', 'ground_truth_tf.py'),
065                  '--ros-args', '-p', 'use_sim_time:=true'],
066             output='screen',
067         ),
068 
069         # 默认在地面 (4.5, -4.5) 出生，留 0.02 米落地间隙
070         Node(
071             package='gazebo_ros',
072             executable='spawn_entity.py',
073             arguments=['-entity', 'omni_bot',
074                        '-topic', 'robot_description',
075                        '-x', LaunchConfiguration('init_x'),
076                        '-y', LaunchConfiguration('init_y'),
077                        '-z', LaunchConfiguration('init_z'),
078                        '-Y', LaunchConfiguration('init_yaw')],
079             output='screen',
080         ),
081     ])
~~~

### 逐行解释

| 行号 | 说明 |
|---|---|
| 1 | 文件说明字符串，描述用途；真正行为由后面的启动动作定义。 |
| 2 | Python 标准库：用 os.path.join 拼接资源路径；simulation 还用 os.environ 读取原有环境变量、os.pathsep 获取系统路径分隔符（Linux 为冒号）。导入不启动任何进程。 |
| 3 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 4 | ROS 的包索引查询函数：从当前 source 后的 ament 索引寻找指定包的安装 share 目录，不是查找当前目录的源码。 |
| 5 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 6 | 启动描述容器：保存启动动作列表。它不是 ROS 节点，也不是已经运行的进程。 |
| 7 | 导入通用启动动作：DeclareLaunchArgument 声明启动参数；ExecuteProcess 运行普通进程；IncludeLaunchDescription 包含子入口；SetEnvironmentVariable 设置启动环境。本行只导入列出的项。 |
| 8 | 导入条件判断 IfCondition。navigation 用它控制 RViz 和切图；simulation 当前未使用这一导入。 |
| 9 | Python launch 加载器：包装文件路径，供 IncludeLaunchDescription 加载文件并调用其标准入口。 |
| 10 | 导入延迟替换工具。LaunchConfiguration 在启动时读取配置；PythonExpression 在启动时算表达式。slam 当前导入 LaunchConfiguration 但没有使用。 |
| 11 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 12 | ROS 专用启动动作：按 package 找包、按 executable 找程序，再传节点名、参数、命令行参数等。Node 对象描述启动动作，并非业务算法本身。 |
| 13 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 14 | ROS 的 Xacro 处理模块：展开机器人模型的宏和变量，生成普通 URDF XML；本身不会把机器人放进 Gazebo。 |
| 15 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 16 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 17 | Python launch 标准入口，ROS 加载后调用，返回 LaunchDescription；没有普通脚本 main() 也能启动。 |
| 18 | 查询 robocon_navbot 安装资源目录；需要先编译并 source install/setup.bash。 |
| 19 | 定位 worlds/robocon2027.world：完整比赛世界，包含场地引用和 53 个初始物品。 |
| 20 | 定位 urdf/omni_bot.urdf.xacro；名称沿用原包，实际驱动是四轮差速而非全向横移。 |
| 21 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 22 | xacro.process_file 读取文件、展开宏，toxml 生成 URDF 文本，保存给机器人描述参数使用。 |
| 23 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 24 | 开始返回动作列表，声明与节点动作交给 launch 运行；列表前后顺序并不保证前一节点已经完全就绪。 |
| 25 | 将本包 models 放在 GAZEBO_MODEL_PATH 前面，保留原值。Linux 用冒号分隔。Gazebo 据此解析 model://robocon2027_field 等引用；只影响本次启动环境。 |
| 26 | 将本包 share 根目录加入 GAZEBO_RESOURCE_PATH，保留已有资源搜索目录。os.environ.get 的空字符串默认值避免未定义时报错。 |
| 27 | 声明启动参数 gui：Gazebo 图形窗口开关，不关闭物理服务器。default_value 给出默认字符串，用户用 gui:=值 覆盖。声明本身不把参数自动传给节点。 |
| 28 | 给 gui 声明补说明并结束声明。gzclient 是图形客户端，关闭窗口不等于关闭物理服务器。 |
| 29 | 声明启动参数 init_x：模型出生与 AMCL 初始 x，单位米。default_value 给出默认字符串，用户用 init_x:=值 覆盖。声明本身不把参数自动传给节点。 |
| 30 | 声明启动参数 init_y：模型出生与 AMCL 初始 y，单位米。default_value 给出默认字符串，用户用 init_y:=值 覆盖。声明本身不把参数自动传给节点。 |
| 31 | 声明启动参数 init_z：仅仿真模型出生高度，单位米，默认地面上 0.02 米。default_value 给出默认字符串，用户用 init_z:=值 覆盖。声明本身不把参数自动传给节点。 |
| 32 | 声明启动参数 init_yaw：出生和 AMCL 初始朝向，单位弧度。default_value 给出默认字符串，用户用 init_yaw:=值 覆盖。声明本身不把参数自动传给节点。 |
| 33 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 34 | 注释提示 ROS 初始化插件发布 /clock；注释不加载插件，实际加载由外部 gazebo_ros launch 负责。 |
| 35 | 原包保留的经验注释，对应后面 force_system=false。是否支持此参数及行为以虚拟机实际 gazebo_ros 版本为准。 |
| 36 | 开始包含外部 Gazebo 启动文件的动作。 |
| 37 | 创建 Python launch 文件加载器，路径在后两行拼接。 |
| 38 | 查询外部 gazebo_ros 的 share 目录，而非当前新包的 share。 |
| 39 | 拼接 launch/gazebo.launch.py，结束路径拼接和加载器构造。服务器、窗口和 ROS 插件交给外部入口处理。 |
| 40 | 开始子入口参数字典，world 指向本包完整比赛世界。 |
| 41 | gui 随用户启动参数；pause 固定为 false，默认物理运行。这里传的是子 launch 参数，不是 ROS 节点参数。 |
| 42 | 传 force_system=false，并用 .items() 转成键值对；是否被外部入口使用取决于安装版本。 |
| 43 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 44 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 45 | 开始 robot_state_publisher 动作：描述机器人 TF，不驱动车轮。 |
| 46 | 选择外部 robot_state_publisher ROS 包。 |
| 47 | 运行包内 robot_state_publisher 可执行文件。包名与程序名相同不是通用要求。 |
| 48 | 把当前动作的进程输出显示在终端，便于看日志；不是打开 GUI 的选项。 |
| 49 | 节点参数列表包含字典，use_sim_time=True 表示使用 /clock。Python True 与 launch 字符串 true 所处位置不同。 |
| 50 | 把展开后的 URDF 文本传入 robot_description。节点据此发布机器人描述和固定关节 TF，并结合 /joint_states 发布活动关节 TF。 |
| 51 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 52 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 53 | 注释说明轮子是 revolute 活动关节，需要关节状态；注释不产生真实车轮反馈。 |
| 54 | 开始 joint_state_publisher 动作，提供描述用关节状态，不负责驱动。 |
| 55 | 选择 joint_state_publisher 包。 |
| 56 | 运行该包 joint_state_publisher 程序。 |
| 57 | 显式设置运行时节点名为 joint_state_publisher。 |
| 58 | 给关节状态节点启用仿真时钟。 |
| 59 | 提供同一份 URDF。当前节点不是 Gazebo 真实轮转角测量来源，不能将它的角度当成驱动反馈。 |
| 60 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 61 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 62 | 注释指出真值脚本负责 odom→base_footprint；驱动插件关闭了同一 TF 的发布，避免争用。 |
| 63 | 开始 ExecuteProcess 普通进程动作；脚本内部自己创建 rclpy 节点。 |
| 64 | cmd 列表为 python3 加 scripts/ground_truth_tf.py 的安装路径。脚本订阅 /ground_truth_pose，发布平面 odom→base_footprint。 |
| 65 | 给真值 TF 进程补 ROS 参数 use_sim_time:=true，结束命令列表，确保节点使用仿真时间。 |
| 66 | 把当前动作的进程输出显示在终端，便于看日志；不是打开 GUI 的选项。 |
| 67 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 68 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 69 | 注释说明默认出生位置和落地间隙，实际值来自后面的可覆盖参数。 |
| 70 | 开始生成 Gazebo 机器人实体的节点动作，生成与启动世界是两个步骤。 |
| 71 | 生成工具属于 gazebo_ros 包。 |
| 72 | 运行 spawn_entity.py：读取模型 XML，通过 Gazebo 服务生成实体；它不是持续运行的导航器。 |
| 73 | arguments 是命令行参数。-entity omni_bot 指定 Gazebo 实体名，与真值插件的模型引用保持一致。 |
| 74 | -topic robot_description 从描述话题读取 URDF，而非寻找同名文件；描述由 robot_state_publisher 提供。 |
| 75 | -x 读取 init_x，指定世界出生 x，单位米。 |
| 76 | -y 读取 init_y，指定世界出生 y，单位米。 |
| 77 | -z 读取 init_z，指定出生高度；平台测试需要加上对应平台高度。 |
| 78 | 大写 -Y 读取 init_yaw，单位弧度，设置 yaw；随后结束命令参数列表。 |
| 79 | 把当前动作的进程输出显示在终端，便于看日志；不是打开 GUI 的选项。 |
| 80 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 81 | 关闭动作/表达式列表和外层函数调用；作用取决于本段起始行，完成 LaunchDescription 返回或 PythonExpression 构造。 |

## slam.launch.py

### 完整源码

~~~text
001 """备用在线 SLAM；不要与 AMCL 导航同时启动。"""
002 import os
003 
004 from ament_index_python.packages import get_package_share_directory
005 
006 from launch import LaunchDescription
007 from launch.substitutions import LaunchConfiguration
008 from launch.actions import DeclareLaunchArgument
009 
010 from launch_ros.actions import Node
011 
012 
013 def generate_launch_description():
014     pkg_share = get_package_share_directory('robocon_navbot')
015     rviz_config = os.path.join(pkg_share, 'rviz', 'navbot.rviz')
016 
017     slam_params = {
018         'use_sim_time': True,
019         'base_frame': 'base_footprint',
020         'odom_frame': 'odom',
021         'scan_topic': '/scan',
022         'mode': 'mapping',
023         'resolution': 0.05,
024     }
025 
026     return LaunchDescription([
027         DeclareLaunchArgument('rviz', default_value='true'),
028         Node(
029             package='slam_toolbox',
030             executable='async_slam_toolbox_node',
031             name='slam_toolbox',
032             output='screen',
033             parameters=[slam_params],
034         ),
035         Node(
036             package='rviz2', executable='rviz2', name='rviz2',
037             arguments=['-d', rviz_config],
038             parameters=[{'use_sim_time': True}],
039         ),
040     ])
~~~

### 逐行解释

| 行号 | 说明 |
|---|---|
| 1 | 文件说明字符串，描述用途；真正行为由后面的启动动作定义。 |
| 2 | Python 标准库：用 os.path.join 拼接资源路径；simulation 还用 os.environ 读取原有环境变量、os.pathsep 获取系统路径分隔符（Linux 为冒号）。导入不启动任何进程。 |
| 3 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 4 | ROS 的包索引查询函数：从当前 source 后的 ament 索引寻找指定包的安装 share 目录，不是查找当前目录的源码。 |
| 5 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 6 | 启动描述容器：保存启动动作列表。它不是 ROS 节点，也不是已经运行的进程。 |
| 7 | 导入延迟替换工具。LaunchConfiguration 在启动时读取配置；PythonExpression 在启动时算表达式。slam 当前导入 LaunchConfiguration 但没有使用。 |
| 8 | 导入通用启动动作：DeclareLaunchArgument 声明启动参数；ExecuteProcess 运行普通进程；IncludeLaunchDescription 包含子入口；SetEnvironmentVariable 设置启动环境。本行只导入列出的项。 |
| 9 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 10 | ROS 专用启动动作：按 package 找包、按 executable 找程序，再传节点名、参数、命令行参数等。Node 对象描述启动动作，并非业务算法本身。 |
| 11 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 12 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 13 | Python launch 标准入口，ROS 加载后调用，返回 LaunchDescription；没有普通脚本 main() 也能启动。 |
| 14 | 查新包 share 目录，此处只用于加载 RViz 布局，不加载预生成静态地图。 |
| 15 | 定位 rviz/navbot.rviz；建图时显示的地图由 SLAM 产生。 |
| 16 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 17 | 开始 slam_params 节点参数字典，不是 launch 参数声明。 |
| 18 | 使用 Gazebo /clock；没有启动仿真可能没有时钟与传感器数据。 |
| 19 | 基础坐标系 base_footprint，SLAM 通过 TF 获取其与雷达间关系。 |
| 20 | 里程计坐标系 odom，本包 odom→base_footprint 来自真值脚本。 |
| 21 | 订阅 /scan，来源是 Xacro 中的 Gazebo 雷达插件。 |
| 22 | mapping 模式表示在线生成地图，不是 AMCL 已知地图定位。 |
| 23 | 地图分辨率 0.05 米/格，是空间尺寸，不是更新频率。 |
| 24 | 结束字典；这里只显式传少量参数，其他设置依赖安装版本默认值。 |
| 25 | 空行，用来分隔逻辑块，不执行任何操作。 |
| 26 | 开始返回动作列表，声明与节点动作交给 launch 运行；列表前后顺序并不保证前一节点已经完全就绪。 |
| 27 | 声明 rviz 默认 true，但当前下方 Node 没有 condition，所以本入口传 rviz:=false 仍会启动窗口。本文指出实际行为，不修改代码。 |
| 28 | 开始 SLAM Node 动作。 |
| 29 | 程序来自外部 slam_toolbox ROS 包，虚拟机必须安装。 |
| 30 | 运行异步在线建图程序 async_slam_toolbox_node。 |
| 31 | 显式设运行节点名称 slam_toolbox。 |
| 32 | 把当前动作的进程输出显示在终端，便于看日志；不是打开 GUI 的选项。 |
| 33 | 传入前面构造的 SLAM 参数字典。 |
| 34 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 35 | 开始独立 RViz 进程动作。 |
| 36 | 选择 rviz2 包、程序和节点名；当前没有开关条件。 |
| 37 | -d 指定显示配置路径。 |
| 38 | RViz 使用仿真时钟，与仿真和 SLAM 的消息时间一致。 |
| 39 | 结束上面当前 Node、ExecuteProcess 或 IncludeLaunchDescription 的构造；逗号表示它是动作列表的一项。 |
| 40 | 关闭动作/表达式列表和外层函数调用；作用取决于本段起始行，完成 LaunchDescription 返回或 PythonExpression 构造。 |

## 运行与模式

~~~bash
cd ~/robocon_nav_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select robocon_navbot --symlink-install
source install/setup.bash
ros2 launch robocon_navbot navigation.launch.py
~~~

bringup 同样有效，不要同时运行两个入口。已单独运行 simulation 时导航传 start_simulation:=false。AMCL 实验传 localization:=amcl，不保证几何地图能可靠雷达匹配。真值模式不评价实车定位，2D Pose Estimate 不用于修改真值位置。

默认 TF：map→odom（固定）→base_footprint（真值 x/y/yaw）→车体和传感器（URDF）。真值 TF 的 z 压平；切图读取 /ground_truth_pose 真实 z。/odom 话题与 odom 坐标系不同。IMU 保留，不作为当前切图输入。真值缺失仍可能出现 TF 中断。

切图由 layer_logic.py 管连续样本、仿真时间、滞回、冷却；map_switcher.py 管请求与 /map 内容确认。详见根目录《定位与地图切换修复说明.md》。sim 未使用的 IfCondition、slam 未接线的 rviz 开关仍保留原行为。关节状态不是实际轮角反馈，SLAM 没有自动探索器。

参考：[Humble AMCL 源码](https://github.com/ros-navigation/navigation2/blob/humble/nav2_amcl/src/amcl_node.cpp)、[Gazebo ROS 启动源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_ros/launch/gazebo.launch.py)。参数和行号以实际本包代码为准，未在 VMware 运行验收。
