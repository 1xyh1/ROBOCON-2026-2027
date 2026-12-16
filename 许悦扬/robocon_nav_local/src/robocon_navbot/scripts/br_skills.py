#!/usr/bin/env python3
"""BR 动作接口封装，接口表见仓库根目录《函数封装.txt》。

仿真中无法实现的夹取/放置/交接/翻顶等机构动作，一律简化为
“导航到目标点 + 停留确认”，并按 {task_id,status,phase,observed_object_pose,reason}
反馈，status=RUNNING|SUCCEEDED|FAILED|INVALIDATED|TIMED_OUT|CANCELLED，
phase=APPROACH|ALIGN|MANIPULATE|VERIFY。

用法：本节点不要放入外部 executor，按顺序阻塞调用各技能方法。
    import rclpy
    from br_skills import BrSkills
    rclpy.init()
    br = BrSkills()
    br.enter_l1()
    br.go_to_transfer()
    br.pick_block_from_transfer()
    br.place_base('L1_1')
参数 use_fake_nav:=true 时不依赖 Gazebo/nav2，位姿直接跳到目标点，供无仿真环境测试。
"""
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy

import field_points as fp
from layer_logic import LayerGate, target_layer

STATUS_OK = 'SUCCEEDED'
STATUS_FAIL = 'FAILED'
STATUS_TIMEOUT = 'TIMED_OUT'
STATUS_CANCEL = 'CANCELLED'


class BrSkills(Node):
    def __init__(self, **kwargs):
        super().__init__('br_skills', **kwargs)
        self.declare_parameter('team', 'red')
        self.declare_parameter('use_fake_nav', False)
        self.declare_parameter('manipulate_seconds', 1.0)
        self.declare_parameter('nav_timeout', 120.0)
        self.declare_parameter('forced_retry_hold_seconds', 15.0)
        self.declare_parameter('initial_layer', 'ground')
        self.declare_parameter('pose_topic', '/ground_truth_pose')
        gp = self.get_parameter
        self.team = gp('team').value
        if self.team not in ('red', 'blue'):
            raise ValueError('team must be red or blue')
        self.use_fake_nav = gp('use_fake_nav').value
        self.manipulate_seconds = gp('manipulate_seconds').value
        self.nav_timeout = gp('nav_timeout').value
        self.forced_retry_hold = gp('forced_retry_hold_seconds').value
        self.layer = gp('initial_layer').value
        self.pose = (0.0, 0.0, 0.0)
        self.pose_ready = False
        self.map_layer_ready = None
        self.last_velocity_command = None
        self.z = fp.Z_GROUND
        self.gate = LayerGate(self.layer)
        self.cargo = []
        self.towers = {tid: {'base': False, 'middle': False, 'cap': None} for tid in fp.TOWERS}
        self.entered_l1_once = False
        self.unlocked = False
        self.stone_placed = False
        self.paused = False
        self.stopped = False
        self.retry_pending = False
        self.cancel_requested = False
        self.unsettled_navigation = None
        self.task_seq = 0
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, 'spin')
        self.create_subscription(Odometry, gp('pose_topic').value, self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_velocity_command, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/robocon/map_layer_ready', self.on_map_layer, map_qos)
        self.get_logger().info(f'BrSkills team={self.team} fake_nav={self.use_fake_nav}')

    def on_pose(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        self.pose_ready = True
        self.z = p.z
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.gate.ingest(p.z, stamp)
        if self.gate.ready:
            self.gate.commit(self.gate.ready, stamp)
            self.layer = self.gate.current

    def on_velocity_command(self, msg):
        if abs(msg.linear.x) > .001 or abs(msg.angular.z) > .001:
            self.last_velocity_command = (time.monotonic(), msg.linear.x, msg.angular.z)

    def on_map_layer(self, msg):
        self.map_layer_ready = msg.data

    def _wait_for_layer(self, layer, timeout=6.0):
        if self.use_fake_nav:
            return self.layer == layer
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.layer == layer and self.map_layer_ready in (layer, 'full_field'):
                self.get_logger().info(f'分层确认 physical={self.layer} map={self.map_layer_ready} z={self.z:.3f}')
                return True
            rclpy.spin_once(self, timeout_sec=.1)
        self.get_logger().warn(f'分层超时 expected={layer} physical={self.layer} map={self.map_layer_ready} z={self.z:.3f}')
        return False

    def _align_heading(self, yaw):
        delta = math.atan2(math.sin(yaw-self.pose[2]), math.cos(yaw-self.pose[2]))
        if abs(delta) < .15 or self.use_fake_nav:
            return None
        if not self.spin_client.wait_for_server(timeout_sec=2.0):
            return 'Nav2 spin 行为未就绪'
        goal = Spin.Goal()
        goal.target_yaw = delta
        goal.time_allowance.sec = 8
        pending = self.spin_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, pending, timeout_sec=2.0)
        if not pending.done():
            pending.add_done_callback(self._cancel_late_spin)
            return '等待 spin 接收超时'
        handle = pending.result()
        if handle is None or not handle.accepted:
            return 'spin 目标被拒绝'
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=10.0)
        if not result.done():
            self._cancel_navigation(handle, result)
            return 'spin 转向超时'
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            return f'spin 失败 status={result.result().status}'
        return None

    @staticmethod
    def _cancel_late_spin(future):
        handle = future.result()
        if handle is not None and handle.accepted:
            handle.cancel_goal_async()

    def state_snapshot(self):
        return {'team': self.team, 'pose': self.pose, 'z': self.z, 'layer': self.layer,
                'cargo': list(self.cargo), 'towers': {k: dict(v) for k, v in self.towers.items()},
                'entered_l1_once': self.entered_l1_once, 'unlocked': self.unlocked,
                'stone_placed': self.stone_placed, 'paused': self.paused, 'stopped': self.stopped}

    def _begin(self, kind):
        self.task_seq += 1
        return {'task_id': f'{kind}_{self.task_seq:03d}', 'kind': kind, 'status': 'RUNNING',
                'phase': 'APPROACH', 'observed_object_pose': None, 'reason': ''}

    def _ok(self, task, observed=None, reason=''):
        task.update(status=STATUS_OK, phase='VERIFY', observed_object_pose=observed, reason=reason)
        self.get_logger().info(f"{task['task_id']} {task['status']} {reason}")
        return task

    def _fail(self, task, reason, status=STATUS_FAIL):
        task.update(status=status, reason=reason)
        self.get_logger().warn(f"{task['task_id']} {status} {reason}")
        return task

    def _blocked(self, task):
        if self.stopped:
            return self._fail(task, '比赛已结束')
        if self.paused:
            return self._fail(task, '机器人已暂停')
        return None

    def _spin_until(self, deadline):
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _nav(self, x, y, yaw, z_hint=None, *, transit=False):
        if self.use_fake_nav:
            self.pose = (x, y, yaw)
            if z_hint is not None:
                self.z = z_hint
                self.layer = target_layer(self.layer, z_hint)
            return None
        if self.unsettled_navigation is not None:
            if not self.unsettled_navigation.done():
                return '上一条导航尚未结束'
            self.unsettled_navigation = None
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            return 'navigate_to_pose 服务不可用'
        goal = NavigateToPose.Goal()
        if transit:
            goal.behavior_tree = str(Path(get_package_share_directory('robocon_navbot')) /
                                     'config' / 'br_transit.xml')
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done():
            # A late acceptance could otherwise leave a goal driving in parallel.
            from rclpy.task import Future
            settled = Future()
            self.unsettled_navigation = settled

            def cancel_late(future):
                accepted = future.result()
                if accepted is None or not accepted.accepted:
                    settled.set_result(None)
                    return
                accepted.get_result_async().add_done_callback(lambda _: settled.set_result(None))
                accepted.cancel_goal_async()

            send_future.add_done_callback(cancel_late)
            return 'timeout'
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return '导航目标被拒绝'
        result_future = handle.get_result_async()
        deadline = time.monotonic() + self.nav_timeout
        while not result_future.done():
            if self.cancel_requested:
                self.cancel_requested = False
                self._cancel_navigation(handle, result_future)
                return 'cancelled'
            if time.monotonic() > deadline:
                self._cancel_navigation(handle, result_future)
                return 'timeout'
            rclpy.spin_once(self, timeout_sec=0.05)
        status = result_future.result().status
        return None if status == GoalStatus.STATUS_SUCCEEDED else f'导航失败 status={status}'

    def _cancel_navigation(self, handle, result_future):
        self.unsettled_navigation = result_future
        handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=2.0)

    def _nav_err(self, task, err):
        status = {'cancelled': STATUS_CANCEL, 'timeout': STATUS_TIMEOUT}.get(err, STATUS_FAIL)
        return self._fail(task, err, status)

    def _dwell(self, task):
        task['phase'] = 'MANIPULATE'
        self._spin_until(time.monotonic() + self.manipulate_seconds)
        task['phase'] = 'VERIFY'

    @staticmethod
    def _xy(pose, fallback_yaw):
        x, y = pose[0], pose[1]
        yaw = pose[2] if len(pose) > 2 else fallback_yaw
        return x, y, yaw

    def _holding(self, kind):
        return kind in self.cargo

    def _load_room(self, kind):
        if 'stone' in self.cargo:
            return False
        if kind == 'stone':
            return not self.cargo
        return len(self.cargo) < 2

    def enter_l1(self, start_id=None, route='ramp'):
        task = self._begin('enter_l1')
        bad = self._blocked(task)
        if bad:
            return bad
        if self.layer != 'ground':
            return self._fail(task, '进入 L1 前必须在地面区')
        if route not in ('ramp', 'stairs'):
            return self._fail(task, 'route 必须为 ramp 或 stairs')
        start = start_id or f'{self.team.upper()}_START_INNER'
        if start not in (f'{self.team.upper()}_START_INNER', f'{self.team.upper()}_START_OUTER'):
            return self._fail(task, '无效的本队启动区')
        if not self.use_fake_nav:
            deadline = time.monotonic() + 3
            while not self.pose_ready and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.1)
            if not self.pose_ready:
                return self._fail(task, '未收到 BR 真值位姿，请检查 /ground_truth_pose')
        # Gazebo already spawned the BR. Leave the corner before aligning for the ramp.
        plan = [('START_EXIT', fp.Z_GROUND, math.pi)]
        if route == 'ramp':
            turn_in = math.pi/2 if self.team == 'red' else -math.pi/2
            plan.extend([
                ('RAMP_LANE_ENTRY', fp.Z_GROUND, math.pi),
                ('RAMP_LANE', fp.Z_GROUND, math.pi),
                ('RAMP_ALIGN', fp.Z_GROUND, turn_in),
                ('RAMP_CENTERLINE', fp.Z_GROUND, 0.0),
                ('RAMP_SWITCH', .395, 0.0),
            ])
        else:
            plan.append(('STAIRS_GROUND', fp.Z_GROUND, math.pi))
        plan.extend([
            ('TRANSFER', fp.Z_L1, math.pi if route == 'stairs' else 0.0),
            ('L1_ENTRY', fp.Z_L1, math.pi/2 if self.team == 'red' else -math.pi/2),
        ])
        for name, z, yaw in plan:
            if name in fp.POINTS:
                x, y, _ = fp.point_map(name)
            else:
                x, y, _ = fp.waypoint_map(self.team, name)
            self.get_logger().info(
                f'{task["task_id"]} waypoint={name} goal=({x:.2f},{y:.2f},{yaw:.2f}) '
                f'current=({self.pose[0]:.2f},{self.pose[1]:.2f},{self.pose[2]:.2f})')
            self.last_velocity_command = None
            phase = 'drive'
            err = None
            if route == 'ramp' and name in ('RAMP_ALIGN', 'RAMP_CENTERLINE', 'RAMP_SWITCH'):
                phase = 'turn'
                self.get_logger().info(f'{name}: aligning heading with Nav2 Spin')
                err = self._align_heading(yaw)
            if err is None:
                phase = 'drive'
                if name in ('START_EXIT', 'RAMP_LANE_ENTRY', 'RAMP_LANE'):
                    err = self._nav(x, y, yaw, z, transit=True)
                else:
                    err = self._nav(x, y, yaw, z)
            if err:
                feedback = self._nav_err(task, err)
                command = self.last_velocity_command
                velocity = None if command is None else {
                    'linear_x':round(command[1],3), 'angular_z':round(command[2],3),
                    'age_s':round(time.monotonic()-command[0],2)}
                feedback.update(waypoint=name, navigation_phase=phase, goal=[x,y,yaw],
                                pose=list(self.pose), last_moving_cmd=velocity)
                self.get_logger().warn(f'{name} failed in {phase}: {err}; pose={self.pose}; last_moving_cmd={velocity}')
                return feedback
            if name == 'RAMP_SWITCH' and not self._wait_for_layer('l1'):
                return self._fail(task, 'RAMP_SWITCH 未确认 L1 地图就绪')
        if not self._wait_for_layer('l1'):
            return self._fail(task, '未确认进入 L1 并完成切图')
        self.entered_l1_once = True
        return self._ok(task, observed=self.pose, reason='已完全进入 L1')

    def go_to_transfer(self, transfer_id=None):
        task = self._begin('go_to_transfer')
        bad = self._blocked(task)
        if bad:
            return bad
        name = transfer_id or f'TRANSFER_{self.team.upper()}'
        x, y, z = fp.point_map(name)
        dx, dy, yaw = fp.point_dock(name)
        err = self._nav(dx, dy, yaw, z)
        if err:
            return self._nav_err(task, err)
        return self._ok(task, observed=(dx, dy, z))

    def pick_block_from_transfer(self, transfer_id=None, observed_pose=None):
        return self._pick('pick_block_from_transfer', 'block', transfer_id, observed_pose)

    def pick_cap_from_transfer(self, transfer_id=None, observed_pose=None):
        return self._pick('pick_cap_from_transfer', 'cap', transfer_id, observed_pose)

    def _pick(self, kind, piece, transfer_id, observed_pose):
        task = self._begin(kind)
        bad = self._blocked(task)
        if bad:
            return bad
        if not self._load_room(piece):
            return self._fail(task, 'BR 载荷已达上限 2 件')
        name = transfer_id or f'TRANSFER_{self.team.upper()}'
        if observed_pose is None:
            x, y, yaw = fp.point_dock(name)
        else:
            x, y, yaw = self._xy(observed_pose, self.pose[2])
        z = fp.point_map(name)[2]
        err = self._nav(x, y, yaw, z)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        self.cargo.append(piece)
        return self._ok(task, observed=(x, y, z), reason=f'持有 {piece}，载荷 {len(self.cargo)}')

    def receive_piece_direct(self, transfer_id=None, piece_type='block', observed_pose=None):
        task = self._begin('receive_piece_direct')
        bad = self._blocked(task)
        if bad:
            return bad
        if piece_type not in ('block', 'cap'):
            return self._fail(task, 'piece_type 必须为 block 或 cap')
        if not self._load_room(piece_type):
            return self._fail(task, 'BR 载荷已达上限 2 件')
        name = transfer_id or f'TRANSFER_{self.team.upper()}'
        x, y, z = fp.point_map(name)
        dx, dy, yaw = fp.point_dock(name)
        err = self._nav(dx, dy, yaw, z)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        self.cargo.append(piece_type)
        return self._ok(task, observed=(x, y, z), reason=f'直接交接 {piece_type}')

    def move_to_tower(self, tower_id, dock_pose=None):
        task = self._begin('move_to_tower')
        bad = self._blocked(task)
        if bad:
            return bad
        if tower_id not in fp.TOWERS:
            return self._fail(task, f'未知塔点 {tower_id}')
        if dock_pose is None:
            x, y, yaw = fp.default_tower_dock(tower_id, team=self.team)
        else:
            x, y, yaw = self._xy(dock_pose, self.pose[2])
        _, _, z = fp.tower_map(tower_id)
        err = self._nav(x, y, yaw, z if tower_id.startswith('L2') else fp.Z_L1)
        if err:
            return self._nav_err(task, err)
        return self._ok(task, observed=(x, y, yaw))

    def climb_to_l2(self, approach_pose=None, landing_pose=None):
        task = self._begin('climb_to_l2')
        bad = self._blocked(task)
        if bad:
            return bad
        if self.layer != 'l1':
            return self._fail(task, '只能在 L1 攀登 L2')
        ap = approach_pose or fp.waypoint_map(self.team, 'L2_APPROACH')[:2]
        lp = landing_pose or fp.waypoint_map(self.team, 'L2_INSIDE')[:2]
        yaw = math.pi/2 if self.team=='red' else -math.pi/2
        err = self._nav(*self._xy(ap, yaw), .67)
        if err:
            return self._nav_err(task, err)
        err = self._nav(*self._xy(lp, yaw), fp.Z_L2)
        if err:
            return self._nav_err(task, err)
        if not self._wait_for_layer('l2'):
            return self._fail(task, '尚未确认进入 L2 并完成切图')
        return self._ok(task, observed=self.pose, reason='已进入 L2')

    def descend_to_l1(self, approach_pose=None, landing_pose=None):
        task = self._begin('descend_to_l1')
        bad = self._blocked(task)
        if bad:
            return bad
        if self.layer != 'l2':
            return self._fail(task, '只能在 L2 下至 L1')
        lp = landing_pose or fp.waypoint_map(self.team, 'L1_ENTRY')[:2]
        yaw = -math.pi/2 if self.team=='red' else math.pi/2
        approach = approach_pose or fp.waypoint_map(self.team, 'L2_INSIDE')[:2]
        ramp_end = fp.waypoint_map(self.team, 'L2_APPROACH')[:2]
        for pose, height in ((approach, fp.Z_L2),(ramp_end,.67)):
            err=self._nav(*self._xy(pose,yaw),height)
            if err:
                return self._nav_err(task,err)
        if not self._wait_for_layer('l1'):
            return self._fail(task, '下降后未确认 L1 地图就绪')
        err = self._nav(*self._xy(lp, yaw), fp.Z_L1)
        if err:
            return self._nav_err(task, err)
        return self._ok(task, observed=self.pose, reason='已回到 L1')

    def _goto_tower(self, task, tower_id):
        x, y, yaw = fp.default_tower_dock(tower_id, team=self.team)
        z = fp.Z_L2 if tower_id.startswith('L2') else fp.Z_L1
        return self._nav(x, y, yaw, z), (x, y, z)

    def place_base(self, tower_id):
        task = self._begin('place_base')
        bad = self._blocked(task)
        if bad:
            return bad
        st = self.towers[tower_id]
        if st['base']:
            return self._fail(task, f'{tower_id} 已有塔基')
        if tower_id.startswith('L2') and self.layer != 'l2':
            return self._fail(task, 'L2 塔点操作需车体完全在 L2')
        if not self._holding('block'):
            return self._fail(task, '未持有大地块')
        err, obs = self._goto_tower(task, tower_id)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        st['base'] = True
        st['base_owner'] = self.team
        self.cargo.remove('block')
        return self._ok(task, observed=obs, reason=f'{tower_id} 塔基放置完成')

    def place_middle(self, tower_id):
        task = self._begin('place_middle')
        bad = self._blocked(task)
        if bad:
            return bad
        st = self.towers[tower_id]
        if not st['base']:
            return self._fail(task, f'{tower_id} 无有效塔基')
        if st['middle']:
            return self._fail(task, f'{tower_id} 已有中段')
        if tower_id.startswith('L2') and self.layer != 'l2':
            return self._fail(task, 'L2 塔点操作需车体完全在 L2')
        if not self._holding('block'):
            return self._fail(task, '未持有大地块')
        err, obs = self._goto_tower(task, tower_id)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        st['middle'] = True
        st['middle_owner'] = self.team
        self.cargo.remove('block')
        return self._ok(task, observed=obs, reason=f'{tower_id} 中段放置完成')

    def place_cap(self, tower_id, face_up=None):
        task = self._begin('place_cap')
        bad = self._blocked(task)
        if bad:
            return bad
        st = self.towers[tower_id]
        if not (st['base'] and st['middle']):
            return self._fail(task, f'{tower_id} 塔身不完整')
        if st['cap'] is not None:
            return self._fail(task, f'{tower_id} 已有塔顶')
        if not self._holding('cap'):
            return self._fail(task, '未持有天空方块')
        if tower_id.startswith('L2') and self.layer != 'l2':
            return self._fail(task, 'L2 封顶时车体未完全进入 L2')
        err, obs = self._goto_tower(task, tower_id)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        st['cap'] = face_up or self.team
        self.cargo.remove('cap')
        return self._ok(task, observed=obs, reason=f'{tower_id} 封顶 {st["cap"]}')

    def flip_cap(self, tower_id, face_up=None):
        task = self._begin('flip_cap')
        bad = self._blocked(task)
        if bad:
            return bad
        st = self.towers[tower_id]
        if st['cap'] is None:
            return self._fail(task, f'{tower_id} 无塔顶可翻')
        err, obs = self._goto_tower(task, tower_id)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        before = st['cap']
        st['cap'] = face_up or self.team
        return self._ok(task, observed=obs, reason=f'{tower_id} 塔顶 {before} -> {st["cap"]}')

    def receive_stone_direct(self, transfer_id=None, observed_pose=None):
        task = self._begin('receive_stone_direct')
        bad = self._blocked(task)
        if bad:
            return bad
        if not self.unlocked:
            return self._fail(task, '保护法则未满足，禁止获取五色石')
        if self.stone_placed:
            return self._fail(task, '中央基座已有有效五色石')
        if self.cargo:
            return self._fail(task, '携带五色石时不得持有其它比赛用品')
        name = transfer_id or f'TRANSFER_{self.team.upper()}'
        x, y, z = fp.point_map(name)
        dx, dy, yaw = fp.point_dock(name)
        err = self._nav(dx, dy, yaw, z)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        self.cargo.append('stone')
        return self._ok(task, observed=(x, y, z), reason='直接交接五色石')

    def place_stone(self, center_id='CENTER', dock_pose=None):
        task = self._begin('place_stone')
        bad = self._blocked(task)
        if bad:
            return bad
        if not self._holding('stone'):
            return self._fail(task, '未持有五色石')
        if self.stone_placed:
            return self._fail(task, '中央基座已有有效五色石')
        if dock_pose is None:
            x, y, yaw = fp.dock_map(0, 0, 700)
        else:
            x, y, yaw = self._xy(dock_pose, self.pose[2])
        err = self._nav(x, y, yaw, fp.Z_L2)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        self.cargo.remove('stone')
        self.stone_placed = True
        obs = fp.point_map(center_id)
        return self._ok(task, observed=obs, reason='五色石安放中央基座，+250')

    def reposition_own_piece(self, tower_id, part='base', correction_pose=None):
        task = self._begin('reposition_own_piece')
        bad = self._blocked(task)
        if bad:
            return bad
        st = self.towers[tower_id]
        if not st.get(part, False):
            return self._fail(task, f'{tower_id} 无本方 {part} 可修正')
        if correction_pose is None:
            x, y, yaw = fp.default_tower_dock(tower_id, team=self.team)
        else:
            x, y, yaw = self._xy(correction_pose, self.pose[2])
        err = self._nav(x, y, yaw, fp.Z_L2 if tower_id.startswith('L2') else fp.Z_L1)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        return self._ok(task, observed=(x, y, yaw), reason=f'{tower_id} {part} 修正完成')

    def relocate_invalid_piece(self, source_pose, destination_pose):
        task = self._begin('relocate_invalid_piece')
        bad = self._blocked(task)
        if bad:
            return bad
        sx, sy, syaw = self._xy(source_pose, self.pose[2])
        err = self._nav(sx, sy, syaw)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        dx, dy, dyaw = self._xy(destination_pose, syaw)
        err = self._nav(dx, dy, dyaw)
        if err:
            return self._nav_err(task, err)
        self._dwell(task)
        return self._ok(task, observed=(dx, dy, dyaw), reason='无效块已抬离并移置')

    def observe_or_wait(self, target_id, timeout=1.0):
        task = self._begin('observe_or_wait')
        bad = self._blocked(task)
        if bad:
            return bad
        try:
            obs = fp.resolve_target(self.team, target_id)
        except KeyError as exc:
            return self._fail(task, str(exc))
        self._spin_until(time.monotonic() + timeout)
        return self._ok(task, observed=obs, reason=f'{target_id} 观测刷新')

    def request_retry(self, reason=''):
        task = self._begin('request_retry')
        self.retry_pending = True
        return self._ok(task, reason=f'已申请重试: {reason}')

    def on_retry_authorized(self, zone_id=None, forced=False):
        task = self._begin('on_retry_authorized')
        if zone_id is None:
            zone_id = f'{self.team.upper()}_RETRY_L1' if self.entered_l1_once \
                else f'{self.team.upper()}_START_INNER'
        if zone_id.endswith('RETRY_L1') and not self.entered_l1_once:
            return self._fail(task, 'BR 未曾完全进入 L1，不能使用 L1 重试区')
        x, y, z = fp.point_map(zone_id)
        err = self._nav(x, y, self.pose[2], z)
        if err:
            return self._nav_err(task, err)
        if 'stone' in self.cargo:
            self.cargo.remove('stone')
            self.get_logger().warn('重试时持有的五色石被移除，源基座补球')
        self.retry_pending = False
        self.paused = False
        if forced:
            self._spin_until(time.monotonic() + self.forced_retry_hold)
        return self._ok(task, observed=(x, y, z), reason=f'重试就位 {zone_id}')

    def pause_task(self, reason=''):
        task = self._begin('pause_task')
        self.cancel_requested = True
        self.paused = True
        return self._ok(task, reason=f'暂停: {reason}')

    def resume_task(self):
        task = self._begin('resume_task')
        self.paused = False
        return self._ok(task, reason='恢复运行')

    def cancel_at_safe_point(self, task_id=None):
        task = self._begin('cancel_at_safe_point')
        self.cancel_requested = True
        return self._ok(task, reason=f'取消 {task_id or "当前任务"}')

    def stop_match(self):
        task = self._begin('stop_match')
        self.cancel_requested = True
        self.stopped = True
        return self._ok(task, reason='终场，所有机器人停止')


def main():
    rclpy.init()
    node = BrSkills()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
