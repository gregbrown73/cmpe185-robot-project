"""Regress the user-uploaded seed 4 all-modes-boundary failure.

The current MCL hypotheses are from run_20261130_114122... at 103.616s.
They are valid grid positions, but a 1.14mm encoder step swept across
occupied cell boundaries and previously destroyed the entire belief.
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from localization import RecoveryHypothesis, StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402
from cautious_navigation import student_goal_tolerance  # noqa: E402


class Seed4BoundaryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map.yaml')

    def make_hypotheses(self):
        localizer = StudentLocalizer((-3.2, -2.2, 0), particle_count=20,
                                    random_seed=4)
        localizer.initialize(self.grid, initialization_mode='global_free_space')
        xy = [(-1.416613, .466919, -.079014),
              (1.416613, -.466919, 3.062578)]
        localizer._recovery_active = True
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(*pose), 0.0, .80, .8, 1)
            for pose in xy
        ]
        return localizer

    def test_tiny_wall_boundary_crossing_preserves_both_valid_modes(self):
        loc = self.make_hypotheses()
        for p in loc._recovery_hypotheses:
            self.assertTrue(self.grid.footprint_clear(p.pose.x, p.pose.y,
                                                       loc.robot_radius_m))
            moved = loc._propagate_pose(p.pose, (.00114, 0.0))
            self.assertFalse(self.grid.footprint_path_clear(
                p.pose.x, p.pose.y, moved.x, moved.y, loc.robot_radius_m))
        with patch.object(loc, '_start_global_search') as search:
            loc._update_recovery_hypotheses((.00114, 0.0), [], self.grid)
            search.assert_not_called()
        self.assertEqual(len(loc._recovery_hypotheses), 2)
        self.assertEqual(loc._recovery_count, 0)
        self.assertAlmostEqual(loc._recovery_boundary_hold_distance_m, .00114)
        self.assertAlmostEqual(loc._recovery_hypotheses[0].pose.x, -1.416613)

    def test_repeated_blocked_motion_exhausts_boundary_hold_limit(self):
        loc = self.make_hypotheses()
        with patch.object(loc, '_start_global_search') as search:
            for _ in range(8):
                loc._update_recovery_hypotheses((.01, 0.0), [], self.grid)
            search.assert_not_called()
            loc._update_recovery_hypotheses((.01, 0.0), [], self.grid)
            search.assert_called_once()

    def test_large_invalid_step_preserves_existing_global_recovery_behavior(self):
        loc = self.make_hypotheses()
        with patch.object(loc, '_start_global_search') as search:
            loc._update_recovery_hypotheses((.10, 0.0), [], self.grid)
            search.assert_called_once()

    def test_nominal_tracking_goal_tolerance_unchanged(self):
        self.assertEqual(student_goal_tolerance(.1, mcl_state='TRACKING',
             cautious_active=False, diagnostics={}), .1)
        self.assertEqual(student_goal_tolerance(.1, mcl_state='LOCALIZING',
             cautious_active=True, diagnostics={'recovery_initial_global_start':False}), .1)

    def test_global_provisional_goal_radius_is_stricter(self):
        self.assertEqual(student_goal_tolerance(.1, mcl_state='LOCALIZING',
            cautious_active=True, diagnostics={'recovery_initial_global_start':True}), .06)


if __name__ == '__main__':
    unittest.main()
