# MID-360 雷达定位

这份 ROS 2 Humble 工作空间默认以 MID-360 初始化后的第一帧有效位姿为原点，无需准备点云地图。主控订阅 `/localization/pose` 获取相对位姿。指定 `map_dir` 可以切换到已有地图定位。

## 定位和导航包

| 包 | 作用 |
| --- | --- |
| `livox_ros_driver2` | 接收雷达数据并检查包时钟 |
| `fast_lio` | 用点云和 IMU 计算局部里程计 |
| `robocon_global_localization` | 读取 PCD，做全局搜索和持续配准 |
| `robocon_localization` | 定位启动、自动锚定和会话恢复 |
| `robocon_time_alignment` | 雷达设备时钟查询和消息时间监测 |
| `robocon_interfaces` | 定位状态、时间状态和重定位接口 |
| `robocon_core` | 参数、协议和运行逻辑 |
| `robocon_local_navigation` | 可单独启动的无图目标点导航，见 [导航使用说明](src/robocon_local_navigation/README.md) |

## Ubuntu 22.04 / ROS 2 Humble

用 Ubuntu 终端进入本工作空间。安装 ROS 2 Humble、colcon、rosdep 和 linuxptp，初始化过 rosdep 的机器可直接执行：

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
bash build.sh
```

若这台主机已经成功编译过，更新源码后可重跑 `bash build.sh`。若 `rosdep update` 报镜像证书校验错误，已有依赖时仍可编译。带可选导航包的版本应看到 `Summary: 8 packages finished`。

`vendor/livox-sdk2` 使用原工作空间配套的 Linux x86-64 SDK2。其他架构可把 `LIVOX_SDK2_ROOT` 指向对应架构的 SDK2 安装目录，构建和运行都用同一个 SDK。SDK 根目录应有 `include/livox_lidar_api.h` 和 `lib/liblivox_lidar_sdk_shared.so`。

首次构建时只 source Humble，构建成功后再 source 本工作空间的 `install/local_setup.bash`。若 Livox 日志报找不到 `kLivoxLidarDoubleEchoData`，检查构建日志的 `Livox SDK2 headers` 和 `Livox SDK2 library` 是否指向同一份兼容 SDK。默认均指向本工作空间的 `vendor/livox-sdk2`。

### 接雷达和启动

1. 将 MID-360 接到上位机雷达网口。随附配置为主机 `192.168.1.2/24`、雷达 `192.168.1.139`。换地址时在运行命令传入 `livox_config:=/绝对路径/livox.json`。
2. 在实际雷达网卡上配置 PTP。原工程的 `ptp4l`、`phc2sys` systemd 模板在 [systemd](systemd/)，网卡写的是 `eno1`，使用前核对接口名和时间源。两边已有同类服务时使用一套即可。
3. 将机器人放在想设为原点的位置，保持静止并启动。

```bash
bash run_localization.sh
```

看到 `MID-360 startup origin initialized` 就可以开始移动。FAST-LIO2 启动后会从新扫描构建内存里的局部点云索引，用来估计运动。

需要已有地图定位时，指定存有 `map.yaml`、对应 PCD、`fast_lio.yaml` 和 `livox.json` 的地图目录。缺少地图内的 `livox.json` 时会使用包内默认网口配置。任一参数可通过 `lio_config:=...` 或 `livox_config:=...` 覆盖。

```bash
bash run_localization.sh map_dir:=/绝对路径/地图目录
```

装到其他 ROS 2 工作空间后，也可在 source 其安装环境、准备好 SDK 库路径后，从整车启动配置调用：

```bash
ros2 launch robocon_localization localization.launch.py
```

定位和主控使用同一个 `ROS_DOMAIN_ID`。在另一终端 source ROS 和定位工作空间，查看定位状态和输出：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 topic echo /time_alignment/status --once
ros2 topic echo /localization/pose --once
ros2 topic hz /localization/pose
```

## 接入 2027Robot

- `/localization/pose` 是 `geometry_msgs/msg/PoseStamped`。无图时 `header.frame_id=mid360_start`，第一条有效位姿为位置 `(0, 0, 0)`、四元数 `(0, 0, 0, 1)`。坐标轴取第一帧雷达 IMU 的朝向。旧地图模式用 `header.frame_id=map`，锚定后约 5 Hz，并提供 `/localization/quality`。订阅方法见 [Python 示例](examples/subscribe_localization.py)。
- 无图位姿会随运动累积漂移。手动重启或时钟锁止后会话自动重建时，原点会重新初始化。主控使用启动坐标下的目标点时，应检查位姿时间戳，并在 `/localization/odom_epoch` 改变时清除旧目标。
- `/odom` 是 FAST-LIO2 的局部里程计，TF 为 `odom → mid360_imu`。 `mid360_start` 作为无图位姿消息的坐标系。旧地图模式会额外发布 `map → odom`。
- 需要小车底盘在地图上的位姿时，使用实测的雷达 IMU 与 `base_link` 安装变换。初期只订阅位姿时，可以在主控内完成这次变换计算。接入整车 TF 前，统一轮式里程计和雷达里程计的坐标来源，避免给 `base_link` 建两个父节点。
- [无图目标点导航](src/robocon_local_navigation/README.md) 可用实时点云检查直线路径，并通过麦轮底盘接口执行单个 XY 目标点。

## 无图位姿滤波

`/localization/pose` 默认先按相邻有效测量的位移和转角拒绝跳变，再做指数平滑。被拒绝的帧会跳过发布，下一帧重新和上一条通过检查的原始测量比较。位置发布时按 0.001 m 四舍五入，姿态发布为归一化四元数。有效帧使用原始采样时间戳。可同时观察原始 `/odom` 和无图 `/localization/pose`，判断跳变来自哪里。

需要调参时，可新建一个参数文件，保存以下内容并运行 `bash run_localization.sh pose_filter_config:=/绝对路径/pose_filter.yaml`：

```yaml
lio_session_supervisor:
  ros__parameters:
    position_decimals: 3
    pose_filter_enabled: true
    pose_filter_tau_s: 0.08
    max_linear_speed_mps: 0.6
    max_angular_speed_rps: 2.0
    position_jump_margin_m: 0.025
    angle_jump_margin_deg: 6.0
```

位移门限等于固定余量加上「线速度上限 × 采样间隔」，转角门限同理。门限计算的采样间隔最多取 0.15 s，避免连续跳变放宽门限。真实快移或快转被误拒时，提高对应门限。`pose_filter_tau_s` 越大平滑越强，响应也越慢。设为 `0.0` 可保留跳变检查并关闭平滑。`position_decimals: -1` 保留坐标原始输出精度。
