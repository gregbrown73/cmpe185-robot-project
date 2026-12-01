"""Verify the recovered provisional detector recognizes a real stationary box."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from temporary_obstacles import TemporaryObstacleLayer


class StationaryBlockerTest(unittest.TestCase):
    @staticmethod
    def grid():
        cells = [[0] * 70 for _ in range(35)]
        for row in range(35):
            cells[row][30] = 100  # mapped stationary wall at x = ~3 metres
        return OccupancyGrid(cells, 0.1, 0., 0.)

    @staticmethod
    def conservative_layer():
        return TemporaryObstacleLayer(
            confirmation_count=3, ttl_s=1.5,
            wall_exclusion_base_m=0.20,
            wall_exclusion_range_fraction=0.10,
            extra_static_range_margin_m=0.16,
            maximum_observation_range_m=1.60,
            independent_vote_interval_s=0.,
            independent_vote_translation_m=0.,
        )

    def test_confirm_blocker_without_translation(self):
        grid = self.grid()
        layer = self.conservative_layer()
        robot = Pose2D(.50, 1.0, 0.)
        for now in [0.0, .032, .064]:
            layer.observe([(1.0, 0.)], robot, grid, now)
        self.assertGreater(layer.active_count(.064), 0)

    def test_known_wall_hit_still_not_dynamic(self):
        grid = self.grid()
        layer = self.conservative_layer()
        robot = Pose2D(2.0, 1.0, 0.)
        for now in [0.0, .032, .064, .096]:
            layer.observe([(1.0, 0.)], robot, grid, now)
        self.assertEqual(layer.active_count(.096), 0)


if __name__ == '__main__':
    unittest.main()
