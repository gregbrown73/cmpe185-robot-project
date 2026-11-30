"""Regression checks for Nov 29 final-leg detour and kidnapped route stalls."""
from __future__ import annotations

import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from cautious_navigation import CautiousNavigationGate
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from planning import SUCCESS, plan_world_path, remaining_route_length
from route_manager import RouteManager, SHORTER_ROUTE
from temporary_obstacles import TemporaryObstacleLayer


class ClearingTemporaryObstacles(unittest.TestCase):
    @staticmethod
    def grid_with_far_wall():
        grid = OccupancyGrid([[0]*80 for _ in range(80)], .1, -4, -4)
        wall_col = grid.world_to_cell(2.0, 0)[1]
        for row in grid.cells:
            row[wall_col] = 100
        return grid

    def test_three_clear_views_remove_stale_obstacle_before_expiry(self):
        grid = self.grid_with_far_wall()
        layer = TemporaryObstacleLayer(confirmation_count=1, ttl_s=9)
        pose = Pose2D(0, 0, 0)
        self.assertTrue(layer.observe([(1.0, 0)], pose, grid, 0))
        self.assertEqual(layer.active_count(.1), 1)
        for t in (.1, .2):
            layer.observe([(2.0, 0)], pose, grid, t)
            self.assertEqual(layer.active_count(t), 1)
        layer.observe([(2.0, 0)], pose, grid, .3)
        self.assertEqual(layer.active_count(.3), 0)
        self.assertEqual(layer.version, 2)

    def test_confirmed_live_obstacle_is_not_cleared_by_other_rays(self):
        grid = self.grid_with_far_wall()
        layer = TemporaryObstacleLayer(confirmation_count=1, ttl_s=9)
        pose = Pose2D(0, 0, 0)
        layer.observe([(1.0, 0)], pose, grid, 0)
        for i in range(1, 8):
            layer.observe([(1.0, 0), (2.0, .2)], pose, grid, i*.1)
        self.assertEqual(layer.active_count(.9), 1)

    def test_provisional_kidnapped_pose_cannot_stamp_false_obstacles(self):
        grid = self.grid_with_far_wall()
        layer = TemporaryObstacleLayer(confirmation_count=1, ttl_s=.5)
        guessed = Pose2D(0, 0, 0)
        self.assertFalse(layer.observe([(1.0, 0)], guessed, grid, 0,
                                       localization_state='LOCALIZING'))
        self.assertEqual(layer.active_count(0), 0)
        self.assertTrue(layer.observe([(1.0, 0)], guessed, grid, .1,
                                      localization_state='TRACKING'))
        self.assertEqual(layer.active_count(.1), 1)
        # An untrusted pose still permits old cells to expire safely.
        layer.observe([(1.0, 0)], guessed, grid, .7,
                      localization_state='LOCALIZING')
        self.assertEqual(layer.active_count(.7), 0)


class RouteOptimization(unittest.TestCase):
    def test_shorter_route_reason_is_supported_without_a_fixed_waypoint(self):
        manager = RouteManager([{'position': (-1, 0)}])
        manager.advance_route((1, 0))
        manager.install_route([(1, 0), (1, 2), (-1, 2), (-1, 0)])
        previous_len = remaining_route_length((1, 0), manager.route)
        candidate = [(1, 0), (-1, 0)]
        self.assertGreater(previous_len, remaining_route_length((1, 0), candidate) + .6)
        manager.request_replan(SHORTER_ROUTE)
        self.assertTrue(manager.needs_plan())
        manager.install_route(candidate)
        self.assertLess(remaining_route_length((1, 0), manager.route), previous_len)


class CautiousContinuation(unittest.TestCase):
    @staticmethod
    def diagnostics(observation):
        return dict(recovery_active=True, recovery_count=1,
                    recovery_translation_m=1.2, recovery_observation_count=observation,
                    measurement_score=.96, dominant_position_spread_m=.09,
                    dominant_heading_spread_rad=.13,
                    dominant_particle_fraction=.98)

    @staticmethod
    def modes(a=.998, b=.002, x=0.):
        return [(a, Pose2D(x, 1, 0)), (b, Pose2D(2, 3, 0))]

    def test_marginal_probability_jitter_does_not_reset_stable_route(self):
        gate = CautiousNavigationGate(stable_views=3)
        for obs in (15, 16, 17):
            gate.update('LOCALIZING', self.diagnostics(obs), self.modes())
        self.assertTrue(gate.active)
        self.assertTrue(gate.update('LOCALIZING', self.diagnostics(18),
                                    self.modes(.982, .018)))
        self.assertFalse(gate.transition)
        self.assertFalse(gate.update('LOCALIZING', self.diagnostics(19),
                                     self.modes(.60, .40)))
        self.assertEqual(gate.transition, 'demoted')

if __name__ == '__main__':
    unittest.main()
