"""T5 tests for information-seeking lookahead and global pose refresh.

No ground truth is passed to StudentLocalizer or the motion planner.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from active_exploration import ActiveExplorationPlanner
from localization import Particle, RecoveryHypothesis, StudentLocalizer
from occupancy_grid import OccupancyGrid
from odometry import Pose2D


class MapIndependentRecoveryTests(unittest.TestCase):
    @staticmethod
    def open_map_with_one_distant_landmark():
        size = 100
        cells = [[0 for _ in range(size)] for _ in range(size)]
        for index in range(size):
            cells[0][index] = cells[-1][index] = 100
            cells[index][0] = cells[index][-1] = 100
        # In one of two distant open areas, a pillar only becomes visible
        # after translating toward it. Nothing encodes 'center' or corners.
        grid = OccupancyGrid(cells, .10, -5.0, -5.0)
        r, c = grid.world_to_cell(-1.4, 0.0)
        cells[r][c] = 100
        return OccupancyGrid(cells, .10, -5.0, -5.0)

    def test_lookahead_selects_safe_initial_move_when_immediate_gain_is_zero(self):
        grid = self.open_map_with_one_distant_landmark()
        modes = [(.5, Pose2D(-2, 0, 0)), (.5, Pose2D(2, 0, 0))]
        # With only 30 cm LiDAR range, the pillar ~60 cm away is initially
        # outside every view after a 12 cm step, but reachable by 36 cm lookahead.
        short = ActiveExplorationPlanner(lidar_max_range_m=.30, distance_m=.12,
                                         minimum_gain=.015, lookahead_steps=1)
        long = ActiveExplorationPlanner(lidar_max_range_m=.30, distance_m=.12,
                                        minimum_gain=.015, lookahead_steps=3)
        self.assertIsNone(short.choose(modes, grid))
        action = long.choose(modes, grid)
        self.assertIsNotNone(action)
        self.assertGreater(action.lookahead_distance_m, action.distance_m)
        self.assertAlmostEqual(action.distance_m, .12)
        for _, pose in modes:
            self.assertTrue(long._segment_safe(pose, action.turn_rad, grid,
                                                distance_m=action.lookahead_distance_m))

    def test_global_refresh_restores_missing_mode_without_deleting_old_modes(self):
        grid = self.open_map_with_one_distant_landmark()
        localizer = StudentLocalizer(initial_pose=(0, 0, 0), particle_count=50)
        localizer.initialize(grid)
        old = RecoveryHypothesis(Pose2D(2.0, 0.0, 0.0), -4.0, .99, .99, 1)
        localizer._recovery_hypotheses = [old]
        localizer._recovery_active = True
        localizer._recovery_translation_m = 1.0
        localizer._recovery_observation_count = 25
        candidate = Particle(-2.0, 0.0, math.pi/2, 0.0)
        with patch.object(localizer, "_scan_match_candidates", return_value=[(.99, candidate)]):
            added = localizer._maybe_refresh_global_modes([(1.0, 0.0)], grid)
        self.assertEqual(added, 1)
        self.assertEqual(localizer._recovery_refresh_count, 1)
        self.assertEqual(len(localizer.get_recovery_hypotheses()), 2)
        self.assertEqual(localizer.get_state(), "LOCALIZING")
        self.assertEqual(localizer._recovery_observation_count, 25)
        self.assertTrue(any(abs(mode.pose.x - 2.0) < 1e-5
                            for mode in localizer._recovery_hypotheses))
        # Repeated calls at the same viewpoint must not keep reseeding.
        self.assertEqual(localizer._maybe_refresh_global_modes([(1.0, 0.0)], grid), 0)

    def test_refresh_rejects_invalid_and_low_likelihood_candidates(self):
        grid = self.open_map_with_one_distant_landmark()
        localizer = StudentLocalizer(initial_pose=(0, 0, 0), particle_count=50)
        localizer.initialize(grid)
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(2.0, 0.0, 0.0), -4.0, .99, .99, 1)
        ]
        localizer._recovery_translation_m = 1.0
        localizer._recovery_observation_count = 25
        pillar_row, pillar_col = grid.world_to_cell(-1.4, 0.0)
        bad_x, bad_y = grid.cell_to_world(pillar_row, pillar_col)
        invalid = Particle(bad_x, bad_y, 0.0, 0.0)  # occupies pillar
        low = Particle(-2.0, 0.0, 0.0, 0.0)
        with patch.object(localizer, "_scan_match_candidates",
                          return_value=[(.99, invalid), (.30, low)]):
            added = localizer._maybe_refresh_global_modes([(1.0, 0.0)], grid)
        self.assertEqual(added, 0)
        self.assertEqual(len(localizer._recovery_hypotheses), 1)


if __name__ == "__main__":
    unittest.main()
