"""Regressions from Nov 29 Webots: broad blocker and repeated invalid-start plans."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import StudentLocalizer, RecoveryHypothesis, Particle
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from planning import SUCCESS, plan_world_path, remaining_route_is_clear
from temporary_obstacles import TemporaryObstacleLayer


class LiveBlockerGeometry(unittest.TestCase):
    def setUp(self):
        self.grid = OccupancyGrid([[0] * 45 for _ in range(45)], 0.1, 0.0, 0.0)
        self.layer = TemporaryObstacleLayer(confirmation_count=3, ttl_s=5.0)

    def test_large_blocker_keeps_multiple_surface_cells(self):
        # Five LiDAR returns from a 0.5-m-wide blocker face. The old
        # implementation merged these into one point, inviting A* to cut
        # through the physical obstacle.
        face = [(1.0, y - 1.5) for y in (1.3, 1.4, 1.5, 1.6, 1.7)]
        pose = Pose2D(1.0, 1.5, 0.0)
        for i in range(3):
            self.layer.observe(face, pose, self.grid, i * 0.1)
        self.assertGreaterEqual(self.layer.active_count(0.2), 4)
        planning = self.layer.build_planning_grid(self.grid, 0.20, 0.2, start_xy=(1.0, 1.5))
        for _, y_left in face:
            self.assertTrue(planning.world_occupied(2.0, 1.5 + y_left))

    def test_new_dynamic_surface_invalidates_stale_route_before_contact(self):
        start, goal = (1.0, 1.5), (3.0, 1.5)
        original, status = plan_world_path(self.grid.inflated(0.20), start, goal)
        self.assertEqual(status, SUCCESS)
        self.assertTrue(remaining_route_is_clear(self.grid.inflated(0.20), start, original))
        face = [(1.0, y - 1.5) for y in (1.3, 1.4, 1.5, 1.6, 1.7)]
        for i in range(3):
            self.layer.observe(face, Pose2D(*start, 0.0), self.grid, i * 0.1)
        planning = self.layer.build_planning_grid(self.grid, .20, .2, start_xy=start)
        self.assertFalse(remaining_route_is_clear(planning, start, original))
        detour, status = plan_world_path(planning, start, goal)
        self.assertEqual(status, SUCCESS)
        self.assertTrue(remaining_route_is_clear(planning, start, detour))
        self.assertGreater(max(abs(y-1.5) for _, y in detour), 0.15)
        # The temporary observation expires, restoring a straight path.
        cleared = self.layer.build_planning_grid(self.grid, .20, 5.3, start_xy=start)
        self.assertTrue(remaining_route_is_clear(cleared, start, original))


class OptionalGlobalRefresh(unittest.TestCase):
    def test_disabling_refresh_keeps_original_global_search_available(self):
        grid = OccupancyGrid([[0] * 30 for _ in range(30)], 0.1, 0, 0)
        loc = StudentLocalizer(initial_pose=(1.5,1.5,0), particle_count=40,
                               recovery_global_refresh_enabled=False)
        loc.initialize(grid)
        loc._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(1.5, 1.5, 0), 0.0, 0.99)
        ]
        loc._recovery_translation_m = 1.0
        loc._recovery_observation_count = 25
        with patch.object(loc, '_scan_match_candidates') as scan:
            self.assertEqual(loc._maybe_refresh_global_modes([(0.5,0)], grid), 0)
            scan.assert_not_called()
        self.assertEqual(len(loc._recovery_hypotheses), 1)
        # This setting affects subsequent refreshes, not initial scan matching.
        with patch.object(loc, '_scan_match_candidates', return_value=[
            (0.99, Particle(1.5, 1.5, 0.0, 0.0))
        ]) as scan:
            loc._start_global_search(grid, [(0.5,0.0)], started_from_loss=True)
            scan.assert_called_once()
        self.assertEqual(loc.get_state(), 'LOST')
        self.assertEqual(len(loc._recovery_hypotheses), 1)

if __name__ == '__main__':
    unittest.main()
