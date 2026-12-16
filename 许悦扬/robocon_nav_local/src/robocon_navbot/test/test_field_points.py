"""field_points 单元测试：名义坐标换算、停靠位与点位表完整性。"""
import math
import sys
from pathlib import Path
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import field_points as fp


class TestConversion:
    def test_nominal_to_map_flips_y(self):
        x, y = fp.nominal_to_map(1300, 3500)
        assert (x, y) == pytest.approx((1.3, -3.5))

    def test_round_trip(self):
        assert fp.map_to_nominal(*fp.nominal_to_map(-2700, 1830)) == pytest.approx((-2700, 1830))

    def test_yaw_mirrors(self):
        _, _, yaw = fp.nominal_to_map(0, 0, math.pi / 2)
        assert yaw == pytest.approx(-math.pi / 2)

    def test_tower_map_z(self):
        assert fp.tower_map('L2_1') == pytest.approx((-1.25, -1.25, 0.9))


class TestDocks:
    def test_l2_1_dock_has_edge_clearance(self):
        x, y, yaw = fp.default_tower_dock('L2_1')
        assert (x, y) == pytest.approx((-0.65, -1.06))
        assert yaw == pytest.approx(math.atan2(-0.19, -0.60))

    def test_positive_x_dock_faces_plus_x(self):
        x, y, yaw = fp.default_tower_dock('L1_2')
        assert (x, y) == pytest.approx((2.1, -2.5))
        assert yaw == pytest.approx(math.atan2(-0.2, 0.6))

    def test_center_dock(self):
        x, y, yaw = fp.dock_map(0, 0, 700)
        assert (x, y) == pytest.approx((0.7, 0.0))
        assert abs(yaw) == pytest.approx(math.pi)

    def test_point_dock_transfer_red(self):
        assert fp.point_dock('TRANSFER_RED') == pytest.approx((1.3, -3.32, -math.pi/2))


class TestTables:
    def test_ten_towers(self):
        assert len(fp.TOWERS) == 10

    def test_ownership(self):
        assert fp.tower_owner('L1_1') == 'red'
        assert fp.tower_owner('L1_6') == 'blue'
        assert fp.tower_owner('L2_4') == 'public'

    def test_waypoint_team_symmetry(self):
        for name, sides in fp.WAYPOINTS.items():
            rx, ry, _ = sides['red']
            bx, by, _ = sides['blue']
            assert (rx, ry) == (bx, -by), name

    def test_resolve_target(self):
        assert fp.resolve_target('red', 'CENTER') == pytest.approx((0.0, 0.0, 0.9))
        assert fp.resolve_target('blue', 'TRANSFER')[1] == pytest.approx(3.5)
        with pytest.raises(KeyError):
            fp.resolve_target('red', 'NOPE')


def main():
    sys.exit(pytest.main([__file__, '-v']))


if __name__ == '__main__':
    main()
