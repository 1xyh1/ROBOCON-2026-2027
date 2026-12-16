# BR 单车仿真与对手事件回放

场景中只运行红方 BR。蓝方建塔、塔顶变化、搬运分和安放五色石都从场景 JSON 注入。没有蓝方机器人，也没有运行我方 TR。红方交接区供料及五色石交接机会同样由场景事件提供。

`src/robocon_navbot/scripts/match_ai/scenarios.json` 有 64 个用固定种子生成的场景，分成 8 类。对手开工、放中段、封顶时间及部分点位按约束随机。包括只建专属塔、抢占 L1 公共塔、争夺 L2、同时在多座塔施压、残局封顶、对手补天、双色塔顶和双方争石。可修改单个事件的 `at`（从开赛起算的秒数）、`target`（包内点位 ID）或组件颜色。供料事件会更新交接区和对应搬运分。

对手事件先更新记分与塔况。BR 空闲时立即比较新候选，等待时收到事件提前结束等待。BR 已在导航或操作时，保留仍然可执行的任务。事件使目标失效时，在技能检查点阻止旧任务提交。重新选择时，规则引擎列出合法候选，每个候选单独编码成 73 项输入，模型预测其终场分差，回放驱动调用分值最高的候选所对应的技能。

## 一次跑完 64 局

在 Ubuntu 打开包的根目录，执行 `node --version` 确认有 Node.js。快速批测不需要启动 ROS、Gazebo 或 PyTorch。

```bash
node src/robocon_navbot/scripts/match_ai/replay.cjs all model-results.json
node src/robocon_navbot/scripts/match_ai/replay.cjs all rules-results.json rules
```

将 `all` 改为 `S17` 可单独跑一局。终端打印双方终场得分、胜负和决策数，JSON 记录事件、决策、比分分项和胜负。仓库内 `batch-baseline.json` 和 `batch-rules.json` 是旧场景集的历史结果。快速批测按秒推进规则模型，动作失败按固定种子采样。

## 用 Gazebo 跑自己的 BR

第一终端从工作空间根目录启动已有比赛场地与 Nav2。工作空间是本共享目录的 Ubuntu 实际挂载路径。工作空间刚复制或安装产物来自其他绝对路径时，在 Ubuntu 重新构建。

```bash
colcon build --packages-select robocon_navbot --symlink-install
source install/setup.bash
ros2 launch robocon_navbot bringup.launch.py init_x:=5.0 init_y:=-4.27 init_yaw:=3.14159
```

第二终端进入同一工作空间并加载 ROS 工作空间环境，等 Nav2 就绪后再启动选定场景。

```bash
source install/setup.bash
python3 src/robocon_navbot/scripts/match_replay.py S10 --output S10-ros.json
```

单局采用单调墙钟的 180 秒比赛时间。先调用 BR 已有的 `enter_l1`，再把每一轮候选转成原包里的 `pick_block_from_transfer`、`pick_cap_from_transfer`、`climb_to_l2`、`descend_to_l1`、`place_base`、`place_middle`、`place_cap`、`flip_cap`、`receive_stone_direct`、`place_stone`、`observe_or_wait` 等方法。Nav2 和仿真状态反馈决定技能是否成功。事件导致目标失效时，允许当前导航返回，阻止失效的操作提交，并重新选择。图形版机械动作沿用原包的导航和停留确认，塔况和五色石是逻辑状态，Gazebo 不会自动渲染注入的对手施工。

若只想检查 ROS 技能接口和会话日志，可给上述 Python 命令追加 `--ros-args -p use_fake_nav:=true -p manipulate_seconds:=0.0`。这仍使用 180 秒墙钟，导航位姿由原包的 fake-nav 模式更新。

日志中的 `scheduled_event` 表示事件到时，条件式塔况事件可能因目标状态而跳过。`ranked` 记录候选、模型预测及最终选择。`feedback` 是原技能返回结果，`complete` 表示是否运行到终场。快速批测与 Gazebo 回放分别使用估算时长和实际技能耗时，比分可以不同。

## 导航与训练坡

默认 DWB 直线速度上限和可选 RPP 目标速度均为 0.45 m/s。全局规划启用 A*，避免把未知楼层当作路面。局部代价地图使用静态地图和激光叠加，激光清障不能把静态墙清掉。DWB 更重视路径与障碍代价，接近目标时仍检查停靠朝向。新的交接区和靠墙塔位停靠姿态给车身留出余量。

默认导航行为树是 `config/br_follow_path.xml`。跟踪失败时允许清理局部代价图并重试一次，继续失败则返回失败。回放会把失败候选推迟 12 秒，考虑其他候选。超时取消后要等原导航结束才接受新目标。RViz 可同时观察全局路径、局部代价图和底盘实际位置，以区分规划贴墙、局部偏离和打滑。

L2 两侧新增宽 1.0 m、水平长度 1.3 m 的训练坡，升高 0.30 m。坡道同时进入 Gazebo 碰撞模型和分层导航地图。上坡与下坡使用共用的两端航点，L1/L2 地图保留重叠通道供按高度切换。训练坡是仿真配置。物理爬坡、转圈和贴墙改善幅度应在 Gazebo 实测。

## 旧场景首轮质量

64 局快速批测中，模型首步排序使红方赢 16 局，平均终场分差 -80.63。规则排序使红方赢 49 局，平均分差 +123.91。现有模型主要用中后段随机局面训练，整场回放里频繁选择等待。这批场景可以用来定位问题；后续若用它们改模型，另外保留未参与调参的整场场景进行评估。对手脚本和补料时序都是测试假设。
