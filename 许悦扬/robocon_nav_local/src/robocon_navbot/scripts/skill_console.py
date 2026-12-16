#!/usr/bin/env python3
"""BrSkills 动作点菜台：交互或一次性调用任意动作。

真实仿真：另一终端照旧 ros2 launch robocon_navbot navigation.launch.py，本终端直接运行本脚本。
无仿真：  python3 skill_console.py --ros-args -p use_fake_nav:=true
一次性：  python3 skill_console.py -- "enter_l1" "pick_block_from_transfer" "place_base L1_1"
交互模式每行一条命令，参数空格分隔，元组/数字按 Python 字面量解析：
  enter_l1
  go_to_transfer
  pick_block_from_transfer
  move_to_tower L1_1
  move_to_tower L1_1 (-0.65,-1.25,3.14)
  place_cap L2_1 red
  observe_or_wait L2_2 0.5
  state | help | quit
"""
import ast
import json
import sys

import rclpy

from br_skills import BrSkills

COMMANDS = [
    'enter_l1', 'go_to_transfer', 'pick_block_from_transfer', 'pick_cap_from_transfer',
    'receive_piece_direct', 'move_to_tower', 'climb_to_l2', 'descend_to_l1',
    'place_base', 'place_middle', 'place_cap', 'flip_cap',
    'receive_stone_direct', 'place_stone', 'reposition_own_piece', 'relocate_invalid_piece',
    'observe_or_wait', 'request_retry', 'on_retry_authorized',
    'pause_task', 'resume_task', 'cancel_at_safe_point', 'stop_match',
]


def parse_token(tok):
    try:
        return ast.literal_eval(tok)
    except (ValueError, SyntaxError):
        return tok


def execute(node, line):
    tokens = line.split()
    if not tokens:
        return None
    name, args = tokens[0], [parse_token(t) for t in tokens[1:]]
    if name in ('quit', 'exit'):
        return 'quit'
    if name == 'state':
        return json.dumps(node.state_snapshot(), ensure_ascii=False, indent=1)
    if name == 'help':
        return '\n'.join(COMMANDS) + '\nstate | help | quit'
    if name not in COMMANDS:
        return f'未知命令: {name}，输入 help 查看列表'
    res = getattr(node, name)(*args)
    return (f"{res['task_id']} {res['status']} phase={res['phase']} "
            f"reason={res['reason']} obs={res['observed_object_pose']}")


def split_argv(argv):
    if '--ros-args' in argv:
        i = argv.index('--ros-args')
        rest = argv[i:]
        j = rest.index('--') if '--' in rest else len(rest)
        return argv[i:i + j + 1], argv[:i] + argv[i + j + 1:]
    return [], argv


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ros_argv, cmds = split_argv(argv)
    rclpy.init(args=ros_argv or None)
    node = BrSkills()
    try:
        if cmds:
            for line in cmds:
                out = execute(node, line)
                print(out)
                if out == 'quit':
                    break
        else:
            print('BrSkills 控制台，help 查看命令，quit 退出')
            while True:
                try:
                    line = input('br> ')
                except (EOFError, KeyboardInterrupt):
                    break
                out = execute(node, line)
                if out == 'quit':
                    break
                if out:
                    print(out)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
