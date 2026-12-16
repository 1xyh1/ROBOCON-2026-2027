"""br_skills 单元测试：fake nav 模式下跑通接料-建塔-五色石-重试-终场流程。"""
import sys
from pathlib import Path
import pytest
import rclpy
from rclpy.parameter import Parameter
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from br_skills import BrSkills

OK = 'SUCCEEDED'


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
        Parameter('forced_retry_hold_seconds', Parameter.Type.DOUBLE, 0.0),
    ])
    yield node
    node.destroy_node()


def ok(res):
    assert res['status'] == OK, res
    return res


class TestBuildTower:
    def test_enter_l1_sets_state(self, br):
        ok(br.enter_l1())
        assert br.entered_l1_once and br.layer == 'l1'

    def test_enter_l1_rejects_bad_route(self, br):
        assert br.enter_l1(route='fly')['status'] == 'FAILED'

    def test_pick_limit_two(self, br):
        ok(br.enter_l1())
        ok(br.pick_block_from_transfer())
        ok(br.pick_block_from_transfer())
        assert br.cargo == ['block', 'block']
        assert br.pick_block_from_transfer()['status'] == 'FAILED'

    def test_full_tower_sequence(self, br):
        ok(br.enter_l1())
        ok(br.pick_block_from_transfer())
        ok(br.pick_block_from_transfer())
        ok(br.move_to_tower('L1_1'))
        ok(br.place_base('L1_1'))
        ok(br.place_middle('L1_1'))
        ok(br.go_to_transfer())
        ok(br.pick_cap_from_transfer())
        ok(br.move_to_tower('L1_1'))
        ok(br.place_cap('L1_1', 'red'))
        st = br.towers['L1_1']
        assert st['base'] and st['middle'] and st['cap'] == 'red'
        assert br.cargo == []
        assert br.place_base('L1_1')['status'] == 'FAILED'

    def test_place_without_cargo_fails(self, br):
        ok(br.enter_l1())
        assert br.place_base('L1_3')['status'] == 'FAILED'

    def test_flip_cap(self, br):
        ok(br.enter_l1())
        ok(br.pick_block_from_transfer())
        ok(br.pick_block_from_transfer())
        ok(br.place_base('L1_2'))
        ok(br.place_middle('L1_2'))
        ok(br.go_to_transfer())
        ok(br.pick_cap_from_transfer())
        ok(br.place_cap('L1_2', 'blue'))
        ok(br.flip_cap('L1_2', 'red'))
        assert br.towers['L1_2']['cap'] == 'red'
        assert br.flip_cap('L1_3')['status'] == 'FAILED'


class TestStone:
    def test_protection_gate(self, br):
        ok(br.enter_l1())
        assert br.receive_stone_direct()['status'] == 'FAILED'
        br.unlocked = True
        ok(br.receive_stone_direct())
        assert br.cargo == ['stone']
        assert br.pick_block_from_transfer()['status'] == 'FAILED'

    def test_stone_to_center(self, br):
        ok(br.enter_l1())
        br.unlocked = True
        ok(br.receive_stone_direct())
        ok(br.climb_to_l2())
        assert br.layer == 'l2'
        ok(br.place_stone())
        assert br.stone_placed and br.cargo == []
        assert br.place_stone()['status'] == 'FAILED'

    def test_l2_cap_requires_l2(self, br):
        ok(br.enter_l1())
        ok(br.pick_block_from_transfer())
        ok(br.pick_block_from_transfer())
        ok(br.climb_to_l2())
        ok(br.place_base('L2_1'))
        ok(br.place_middle('L2_1'))
        ok(br.descend_to_l1())
        ok(br.go_to_transfer())
        ok(br.pick_cap_from_transfer())
        assert br.place_cap('L2_1')['status'] == 'FAILED'
        ok(br.climb_to_l2())
        ok(br.place_cap('L2_1', 'red'))
        ok(br.descend_to_l1())
        assert br.layer == 'l1'


class TestMatchControl:
    def test_retry_flow(self, br):
        ok(br.enter_l1())
        ok(br.request_retry('卡住'))
        assert br.retry_pending
        ok(br.on_retry_authorized(forced=True))
        assert not br.retry_pending and br.layer == 'l1'

    def test_retry_l1_forbidden_before_enter(self, br):
        assert br.on_retry_authorized(zone_id='RED_RETRY_L1')['status'] == 'FAILED'

    def test_retry_drops_stone(self, br):
        ok(br.enter_l1())
        br.unlocked = True
        ok(br.receive_stone_direct())
        ok(br.on_retry_authorized())
        assert 'stone' not in br.cargo

    def test_pause_blocks_and_resume(self, br):
        ok(br.pause_task('裁判指示'))
        assert br.go_to_transfer()['status'] == 'FAILED'
        ok(br.resume_task())
        ok(br.go_to_transfer())

    def test_stop_match_ends_skills(self, br):
        ok(br.stop_match())
        assert br.enter_l1()['status'] == 'FAILED'

    def test_observe(self, br):
        res = ok(br.observe_or_wait('L2_2', timeout=0.0))
        assert res['observed_object_pose'] == pytest.approx((1.25, -1.25, 0.9))
        assert br.observe_or_wait('NOPE')['status'] == 'FAILED'


def main():
    sys.exit(pytest.main([__file__, '-v']))


if __name__ == '__main__':
    main()
