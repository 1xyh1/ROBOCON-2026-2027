# MID-360 无图目标点导航

麦轮底盘沿目标方向平移，保持 `angular.z=0`。算法把 `mid360_start` 中的 XY 目标转换到底盘坐标，再按距离降低速度，用实时点云检查车体沿平移方向扫过的区域。到点、障碍挡路、输入超时、定位重置和手动取消都会发零速并清掉目标。障碍移开后须重新发目标。这个版本的路径是一段直线，无需预载地图。

将整个 `robocon_local_navigation` 目录复制到 `2027Robot/src/`。导航从主控工作空间启动一份即可。雷达工作空间负责启动 MID-360 定位。两边终端使用相同的 `ROS_DOMAIN_ID`。

| 接口 | 用途 |
| --- | --- |
| `/localization/pose` | 雷达初始坐标系里的位姿 |
| `/lidar_navigation/base_pose` | `PoseStamped`，底盘在 `mid360_start` 下的平面位姿。位置只输出 x/y，z 固定为零，四元数只含偏航角。 |
| `/localization/odom_epoch` | 定位会话编号 |
| `/cloud_registered_body` | IMU 坐标下去畸变的实时点云 |
| `/lidar_navigation/goal` | `PointStamped` 目标，坐标系必须为 `mid360_start`，x/y 单位为米 |
| `/lidar_navigation/status` | 就绪、移动、到点和停止原因 |
| `/lidar_navigation/cmd_vel` | 预览速度 |
| `/lidar_navigation/cancel` | `std_srvs/srv/Trigger`，清掉当前目标并发零速 |
| `/mecanum_drive_controller/reference_unstamped` | 显式开启实车模式后额外发布的 `geometry_msgs/msg/Twist` |

## 先检查话题和算法输出

在小车的主控工作空间，准备好 Humble 和 `sensor_msgs_py`。如果 `ros2 pkg prefix sensor_msgs_py` 找不到包，可安装 `ros-humble-sensor-msgs-py`。假设主控工作空间在 `~/xyy/2027Robot`：

```bash
cd ~/xyy/2027Robot
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select robocon_local_navigation
source install/local_setup.bash
```

在另一个终端从定位工作空间运行 `bash run_localization.sh`。回到主控终端启动预览：

```bash
ros2 run robocon_local_navigation goal_navigator
```

第三个终端 source Humble。可先读底盘位姿。看到状态 `ready` 后，发一个雷达启动坐标下的测试目标。根据实际起点和场地选距离。实测雷达在车体上的水平偏移会体现在启动时的底盘 x/y 上。

```bash
ros2 topic echo /lidar_navigation/status --once
ros2 topic echo /lidar_navigation/base_pose --once
ros2 topic pub --once /lidar_navigation/goal geometry_msgs/msg/PointStamped \
  '{header: {frame_id: mid360_start}, point: {x: 0.5, y: 0.0, z: 0.0}}'
ros2 topic echo /lidar_navigation/cmd_vel --once
```

## 接实车底盘

在小车主机另一个终端启动 `2027Robot` 的底盘控制器，两个工作空间使用相同的 `ROS_DOMAIN_ID`。在实机上确认速度话题有控制器订阅。

```bash
ros2 topic info -v /mecanum_drive_controller/reference_unstamped
```

给导航节点准备一份 ROS 参数文件，节点名为 `mid360_goal_navigator`。在 `ros__parameters` 下填写实测值。

| 参数 | 怎么填 |
| --- | --- |
| `imu_in_base_xyz_rpy` | 六个小数。雷达 IMU 原点在 `base_link` 中的 x/y/z，单位米，后接绕 x/y/z 的 roll/pitch/yaw，单位弧度。 |
| `footprint_radius_m` | 从 `base_link` 原点到车体最远外缘的水平距离，加避障余量。车体外伸部分也计入。 |
| `obstacle_z_bounds_m` | 两个小数。在 `base_link` 中参与检测的最低和最高高度，单位米。排除地面回波，同时覆盖需要探测的障碍高度。 |
| `max_speed_mps` | 平移限速，默认 `0.12` m/s。 |
| `lookahead_m` | 车体中心沿运动方向的检查距离，默认 `0.6` m。 |
| `goal_tolerance_m` | 到点允许的 XY 距离，默认 `0.08` m。 |
| `goal_timeout_s` | 单目标最长执行时间，默认 `30.0` 秒。 |

可从下面的参数文件起步。前三项填好实测值后再开实车模式。

```yaml
mid360_goal_navigator:
  ros__parameters:
    imu_in_base_xyz_rpy: [0.0]
    footprint_radius_m: 0.0
    obstacle_z_bounds_m: [0.0]
    max_speed_mps: 0.12
    lookahead_m: 0.6
    goal_tolerance_m: 0.08
```

先带上实测参数在预览模式核对 x/y 方向和障碍检测，再显式开启底盘输出：

```bash
ros2 run robocon_local_navigation goal_navigator --ros-args \
  --params-file /绝对路径/现场参数.yaml -p drive_enabled:=true
```

首次实车测试用封闭空旷场地并保留实体急停。实车模式占用速度话题，测试期间确保只有这个节点发底盘速度。单帧点云检测受雷达盲区、遮挡和地形影响，遇到障碍需要绕行时，应再加局部规划。

```bash
ros2 service call /lidar_navigation/cancel std_srvs/srv/Trigger '{}'
```
