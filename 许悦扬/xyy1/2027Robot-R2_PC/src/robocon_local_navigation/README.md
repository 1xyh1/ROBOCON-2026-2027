# MID-360 平面目标点测试

这个版本依靠实时定位追踪一个 XY 目标，用于在空旷区域核对方向、到点容差和底盘速度。请先清空测试路径并保留实体急停。定位过期、会话重置、超时、到点和手动取消会发零速并清除目标。

| 话题 | 用途 |
| --- | --- |
| `/localization/pose`、`/localization/odom_epoch` | 无图定位位姿和会话编号 |
| `/lidar_navigation/goal` | `PointStamped`，坐标系填 `mid360_start`，单位米 |
| `/lidar_navigation/base_pose` | 底盘平面位置和偏航角 |
| `/lidar_navigation/status` | 导航状态 |
| `/lidar_navigation/cmd_vel` | 预览速度 |
| `/mecanum_drive_controller/reference_unstamped` | 实车模式下发给麦轮控制器的 `Twist` |

## 启动

两个工作空间继续分别编译和启动。用相同的 `ROS_DOMAIN_ID` 运行雷达侧的 `bash run_localization.sh` 和主控侧的 `bash launch.sh`。从主控根目录启动导航预览：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run robocon_local_navigation goal_navigator --ros-args \
  --params-file "$PWD/nav_params.yaml"
```

此版本按最新定位位姿和目标计算速度，跳过点云障碍检测。核对预览速度的方向后，重启导航并给启动命令加 `-p drive_enabled:=true` 即可向实车发速度。

状态为 `ready` 后发短目标：

```bash
ros2 topic pub --once /lidar_navigation/goal geometry_msgs/msg/PointStamped \
  '{header: {frame_id: mid360_start}, point: {x: 0.25, y: 0.0, z: 0.0}}'
```

中途取消目标：

```bash
ros2 service call /lidar_navigation/cancel std_srvs/srv/Trigger '{}'
```

在主控根目录的 `nav_params.yaml` 调整 `max_speed_mps`、`goal_tolerance_m` 和 `goal_timeout_s`。外参沿用零偏移和轴向对齐的初次联调配置。
