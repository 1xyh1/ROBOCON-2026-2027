"""skill_console 单元测试：命令解析与点菜派发。"""
import sys
from pathlib import Path
import pytest
import rclpy
from rclpy.parameter import Parameter
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import skill_console
from br_skills import BrSkills


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def br():
    node = BrSkills(parameter_overrides=[
        Parameter('use_fake_nav', Parameter.Type.BOOL, True),
        Parameter('manipulate_seconds', Parameter.Type.DOUBLE, 0.0),
    ])
    yield node
    node.destroy_node()


class TestParse:
    def test_bare_word_stays_string(self):
        assert skill_console.parse_token('L1_1') == 'L1_1'

    def test_number_and_tuple(self):
        assert skill_console.parse_token('0.5') == 0.5
        assert skill_console.parse_token('(-0.65,-1.25,3.14)') == pytest.approx((-0.65, -1.25, 3.14))


class TestExecute:
    def test_unknown_command(self, br):
        assert '未知命令' in skill_console.execute(br, 'fly_to_moon')

    def test_run_enter_l1(self, br):
        assert 'SUCCEEDED' in skill_console.execute(br, 'enter_l1')

    def test_run_with_args(self, br):
        skill_console.execute(br, 'enter_l1')
        out = skill_console.execute(br, 'place_base L1_1')
        assert 'FAILED' in out and '未持有大地块' in out

    def test_state_and_help(self, br):
        assert '"cargo"' in skill_console.execute(br, 'state')
        assert 'place_cap' in skill_console.execute(br, 'help')

    def test_quit_token(self, br):
        assert skill_console.execute(br, 'quit') == 'quit'

    def test_split_argv(self):
        ros, cmds = skill_console.split_argv(['--ros-args', '-p', 'use_fake_nav:=true', '--', 'enter_l1'])
        assert ros[:2] == ['--ros-args', '-p'] and cmds == ['enter_l1']
        ros, cmds = skill_console.split_argv(['enter_l1', 'state'])
        assert ros == [] and cmds == ['enter_l1', 'state']


def main():
    sys.exit(pytest.main([__file__, '-v']))


if __name__ == '__main__':
    main()
