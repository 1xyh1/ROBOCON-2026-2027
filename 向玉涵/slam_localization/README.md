# ROBOCON 2027｜SLAM 与固定地图定位

2026-12-13 · 向玉涵 · ROS 2 Humble / Ubuntu 22.04

**默认采用 MID-360 点云和内置 IMU。** 本目录更新自已归档的源码、配置及实机校验记录。它是团队算法源码包，需要在配有驱动、依赖和地图的 Ubuntu 工作空间中使用。仓库不附录包、地图点云、原始标定照片、运行日志、构建产物或整车控制工程。

## 运行与选图

以下命令用于已有安装的实机工作空间。先执行环境加载，再按任务单独选择一个入口。

~~~bash
cd /home/nvidia/slam/ROBOCON2027
source ./env.sh
~~~

| 任务 | 命令 | 选择文件 |
| --- | --- | --- |
| 建图、优化、同步录包 | `ros2 launch ./launch/mapping.launch.py` | [建图参数](config/mapping_launch.yaml)，默认按时间命名，录包与 RViz 开启 |
| 在已有地图中定位 | `ros2 launch ./launch/localization.launch.py` | [定位选图](config/localization_launch.yaml)，实机快照选 `20261207_153823` |
| 预览保存的地图 | `ros2 launch ./launch/saved_map.launch.py` | [预览选图](config/saved_map_launch.yaml)，实机快照选 `20261114_135733` |

建图按一次 Ctrl+C 后等地图和录包写完。新地图不会自动替换两份选图配置。建图与定位分开运行，避免重复驱动和 TF 发布。现场默认 ROS 域 0，离线回放用本机隔离域 179。

## 本次更新

- [FAST-LIO2 前端](src/fast_lio) 使用固定雷达与 IMU 外参。后端优化了 [3D-BBS 全图搜索](src/robocon_global_localization/src/global_search.cpp)和[回环验证](src/robocon_global_localization/src/loop_closure.cpp)，以 GICP 精配准，结合多视点一致性和 iSAM2 优化，保存地图时过滤动态点。
- [固定图定位](src/robocon_global_localization/src/global_localizer_node.cpp) 自动建立首锚点，随后连续匹配，持续失配后重新搜索。[定位会话](scripts/localization_session.py)在时钟保护锁解除条件满足后重启并重新锚定，终端关闭走统一退出流程。
- [双模式开关](config/slam.yaml) 默认为 `false`。启用后使用 D435i 1080p 彩色和 [FAST-LIVO2 标定参数](config/fast_livo2/)，深度不再阻塞彩色输入。新标定下的运动精度待验收。
- [Python 订阅示例](resources/examples/subscribe_localization.py) 与 [C++ 订阅示例](src/robocon_global_localization/examples/subscribe_localization.cpp) 都读取 `/odom` 和 `/localization/pose` 两路消息。前者约 10 Hz，后者有效锚定后约 5 Hz。两者均以 `mid360_imu` 为参考点。车体中心还需要安装变换。

## 复测范围

12 月 13 日已安装的 Ubuntu 版本用 11 月重建图和短包完成 1 次锚定、20 次连续提交。98 条标准里程计与兼容接口完全一致，39 条地图位姿均可与同时刻 TF 对齐。11 月整包重建首尾差为 0.82 cm，固定图定位同源回放首尾差为 0.79 cm。以上指标不能代替整车搬移、独立路线误差和现场冷启动成功率。

本次按本地档案整理，未在干净的 Ubuntu 上从此目录重新构建。实机完整工作空间另含 Livox 与 RealSense 驱动、Livox-SDK2、公共包构建元数据、RViz 运行依赖、完整 vikit_common、实验区隔离标记及主控。原 `tools/` 中的运行脚本现归 `scripts/`，定位检查归 `resources/tests/localization/`，地图工具归 `resources/tools/map_review/`。

## 上游与许可

- FAST-LIO（`src/fast_lio`）：上游 [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO)，ROS 2 移植 fork（README 标注 maintainer Ericsiii）；保留原 `LICENSE`。
- FAST-LIVO2（`src/experimental/fast_livo`）：上游 commit 记录在 `.robocon-source.json`（`837b7bbc1431cb04cf936528e52c83c835efba8e`），保留原 `LICENSE`。
- 3D-BBS（`src/robocon_global_localization/third_party/3d_bbs`）：[KOKIAOKI/3d_bbs](https://github.com/KOKIAOKI/3d_bbs) revision `41529a34a2fb9618b5ff560fb3c2363f1615666d`，MIT；仅保留 CPU 分支及必要头文件。
- fastlio2_ros2_pgo（`third_party/fastlio2_ros2_pgo`）：[liangheming/FASTLIO2_ROS2](https://github.com/liangheming/FASTLIO2_ROS2) revision `7baa59f7339ba88ce3b646fe35b23f61031c5d3f`，MIT；仅位姿图核心，ROS 节点为本项目适配。
- `robocon_*` 包为本项目团队代码。

使用或再分发前请遵守各上游许可证（FAST-LIO / FAST-LIVO2 为 GPL-2.0，`LICENSE` 已随目录保留；BSD/MIT 组件见各自目录）。
