"""target_layer/LayerGate 单元测试：阈值、滞回与稳定窗口。"""
import sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from layer_logic import LayerGate, Thresholds, target_layer


class TestTargetLayer:
    def test_ground_to_l1(self):
        assert target_layer('ground',0.5)=='l1'

    def test_ground_to_l2_direct(self):
        assert target_layer('ground',0.9)=='l2'

    def test_ground_hysteresis_band_keeps_ground(self):
        # 0.26~0.34 保持区：ground 不回退、不上抬
        assert target_layer('ground',0.30)=='ground'

    def test_l1_back_to_ground_below_026(self):
        assert target_layer('l1',0.2)=='ground'

    def test_l1_to_l2_above_078(self):
        assert target_layer('l1',0.8)=='l2'

    def test_l1_hysteresis_band(self):
        assert target_layer('l1',0.75)=='l1'

    def test_l2_down_to_l1_below_072(self):
        assert target_layer('l2',0.7)=='l1'

    def test_l2_down_to_ground(self):
        assert target_layer('l2',0.25)=='ground'

    def test_l2_hysteresis_band(self):
        assert target_layer('l2',0.75)=='l2'

    def test_custom_thresholds(self):
        t=Thresholds(ground_to_l1=0.5,up_to_l2=1.0,down_from_l1=0.3,down_from_l2=0.8)
        assert target_layer('ground',0.4,t)=='ground'
        assert target_layer('ground',0.55,t)=='l1'

    def test_invalid_thresholds_rejected(self):
        with pytest.raises(ValueError):
            Thresholds(ground_to_l1=0.1,up_to_l2=0.2,down_from_l1=0.15,down_from_l2=0.18)

    def test_all_layers_boundary_semantics(self):
        # 严格大于/小于：恰好在阈值上不触发
        assert target_layer('ground',0.34)=='ground'
        assert target_layer('ground',0.35)=='l1'
        assert target_layer('ground',0.78)=='l1'   # 已越过 0.34，先到 l1
        assert target_layer('ground',0.79)=='l2'
        assert target_layer('l1',0.26)=='l1'
        assert target_layer('l1',0.25)=='ground'
        assert target_layer('l1',0.78)=='l1'
        assert target_layer('l2',0.72)=='l2'
        assert target_layer('l2',0.71)=='l1'


class TestLayerGate:
    def feed(self,gate,frames):
        for z,stamp in frames:
            gate.ingest(z,stamp)

    def test_stable_candidate_becomes_ready(self):
        g=LayerGate('ground')
        # 5 个样本、跨 1.0s > 0.8s 稳定窗口
        seq=[(0.5,0.0),(0.55,0.2),(0.6,0.4),(0.65,0.6),(0.6,0.8),(0.6,1.0)]
        self.feed(g,seq)
        assert g.ready=='l1'

    def test_not_enough_samples(self):
        g=LayerGate('ground')
        self.feed(g,[(0.5,0.0),(0.6,0.9),(0.6,1.0)])
        assert g.ready is None

    def test_not_stable_long_enough(self):
        g=LayerGate('ground')
        self.feed(g,[(0.5,0.0),(0.6,0.1),(0.6,0.2),(0.6,0.3),(0.6,0.4)])
        assert g.ready is None

    def test_reset_captures_partial_progress(self):
        g=LayerGate('ground')
        self.feed(g,[(0.5,0.0),(0.6,0.2)])
        assert g.samples==2
        # 间隔超 max_gap 触发 reset，进度归零
        g.ingest(0.6,1.0)
        assert g.ready is None and g.candidate is None and g.samples==0
        # 之后可以重新积累
        g.ingest(0.6,1.1)
        assert g.candidate=='l1'

    def test_no_change_resets(self):
        g=LayerGate('ground')
        self.feed(g,[(0.1,0.0),(0.1,0.3),(0.1,0.6)])
        assert g.ready is None and g.candidate is None

    def test_cooldown_blocks_candidate_after_commit(self):
        g=LayerGate('ground')
        self.feed(g,[(0.5,0.0),(0.6,0.2),(0.6,0.4),(0.6,0.6),(0.6,0.8),(0.6,1.0)])
        g.commit('l1',1.0)
        # 冷却期内的 ↑l2 提议不成立
        self.feed(g,[(0.9,1.2),(0.9,1.4),(0.9,1.6)])
        assert g.ready is None and g.candidate is None

    def test_time_regression_resets_and_allows_immediate_retry(self):
        g=LayerGate('ground')
        self.feed(g,[(0.5,0.0),(0.6,0.2),(0.6,0.4),(0.6,0.6),(0.6,0.8)])
        g.ingest(0.6,0.3)   # 时间倒流
        assert g.ready is None and g.until==-float('inf')

    def test_exact_max_gap_float_tolerance(self):
        # 0.9-0.6=0.30000000000000004，应视为等于 max_gap=0.3 而非超限
        g=LayerGate('ground')
        self.feed(g,[(0.6,0.6),(0.6,0.9),(0.6,1.2)])
        assert g.candidate=='l1' and not g.ready

    def test_nan_resets(self):
        g=LayerGate('ground')
        self.feed(g,[(0.6,0.2),(0.6,0.4)])
        g.ingest(float('nan'),0.4)
        assert g.samples==0
        g.ingest(0.6,0.6)
        g.ingest(0.6,0.8)
        assert g.candidate=='l1'

    def test_custom_thresholds_flow_through_gate(self):
        t=Thresholds(ground_to_l1=0.6,up_to_l2=1.0,down_from_l1=0.2,down_from_l2=0.8)
        g=LayerGate('ground',thresholds=t)
        seq=[(0.4,0.0),(0.45,0.2),(0.5,0.4),(0.55,0.6),(0.55,0.8),(0.55,1.0)]
        self.feed(g,seq)
        assert g.ready is None     # z=0.55 < 自定义 0.6，不切换
        g2=LayerGate('ground',thresholds=t)
        self.feed(g2,[(0.7,0.0),(0.7,0.2),(0.7,0.4),(0.7,0.6),(0.7,0.8),(0.7,1.0)])
        assert g2.ready=='l1'


def main():
    import sys
    sys.exit(pytest.main([__file__,'-v']))


if __name__=='__main__':
    main()
