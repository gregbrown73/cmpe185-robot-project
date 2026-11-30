"""Regressions reproduced from the Nov 30 Webots trial without goal-specific routes.

This suite never gives ground-truth poses to the controller. The obstacle is
synthetic LiDAR occupancy and the ambiguous modes are recorded MCL hypotheses.
"""
from __future__ import annotations
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from active_exploration import ActiveExplorationPlanner
from cautious_navigation import CautiousNavigationGate
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from planning import SUCCESS, remaining_route_is_clear, remaining_route_length
from temporary_obstacles import TemporaryObstacleLayer


class CostBasedRouteChoice(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Reuse the existing Webots-controller import stub used in other tests.
        from test_task67_merge_integration import ModeWiringSmokeTests
        cls.controller = ModeWiringSmokeTests.load_controller()
        cls.grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map_fine.yaml')

    def blocker(self):
        # A sampled rectangular object with unequal observed surfaces, not a
        # preprogrammed detour. Planning must work for either travel direction.
        layer = TemporaryObstacleLayer(confirmation_count=3, ttl_s=50)
        layer._observation_grid = self.grid
        for i in range(-5, 6):
            for j in range(-5, 6):
                layer._active[self.grid.world_to_cell(i*.05, j*.05+.10)] = 50.
        return layer

    def choose(self, start, goal, layer):
        return self.controller.plan_adaptive_route(
            self.grid, layer, start, goal,
            nominal_clearance_m=.20, narrow_clearance_m=.10,
            dynamic_clearance_m=.08, time_s=0., minimum_saving_m=.40,
        )

    def test_upper_passage_when_verified_shorter_for_a_to_b(self):
        start, goal = (-3.2, 2.2), (1.3, 2.2)
        route, status, clearance, grid = self.choose(start, goal, self.blocker())
        self.assertEqual(status, SUCCESS)
        self.assertEqual(clearance, .10)
        self.assertTrue(remaining_route_is_clear(grid, start, route))
        self.assertTrue(all(y > .15 for x, y in route if -.5 <= x <= .5))
        self.assertLess(remaining_route_length(start, route), 7.4)

    def test_lower_passage_remains_best_for_c_to_home(self):
        start, goal = (3.2, -2.2), (-3.2, -2.2)
        route, status, clearance, grid = self.choose(start, goal, self.blocker())
        self.assertEqual(status, SUCCESS)
        self.assertEqual(clearance, .20)
        self.assertTrue(remaining_route_is_clear(grid, start, route))
        self.assertTrue(all(y < -.15 for x, y in route if -.5 <= x <= .5))

    def test_no_dynamic_obstacle_does_not_reduce_clearance_needlessly(self):
        start, goal = (-3.2, 2.2), (1.3, 2.2)
        route, status, clearance, grid = self.choose(start, goal, TemporaryObstacleLayer())
        self.assertEqual(status, SUCCESS)
        self.assertEqual(clearance, .20)
        self.assertTrue(remaining_route_is_clear(grid, start, route))


class AmbiguousRecovery(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map.yaml')
        cls.safety = cls.grid.inflated(.075)

    def test_restored_cautious_gate_can_enter_despite_low_competitor_margin(self):
        gate = CautiousNavigationGate(stable_views=2, min_views=2,
                                     min_translation_m=.5)
        modes = [(.999978, Pose2D(1.865, -2.224, .913)),
                 (.000011, Pose2D(2.035, 2.224, -2.229))]
        diag = dict(recovery_active=True, recovery_count=1,
                    recovery_translation_m=1.4, recovery_observation_count=40,
                    measurement_score=.96, dominant_position_spread_m=.05,
                    dominant_heading_spread_rad=.04,
                    dominant_particle_fraction=.99,
                    recovery_competitor_score_margin=.011)
        self.assertFalse(gate.update('LOCALIZING', diag, modes))
        diag['recovery_observation_count'] = 41
        self.assertTrue(gate.update('LOCALIZING', diag, modes))
        self.assertEqual(gate.reason, 'provisional_compact_mode')
        # Cautious is not TRACKING. The Supervisor must still evaluate correctness.

    def test_distinct_scan_evidence_allows_later_cautious_reentry(self):
        gate = CautiousNavigationGate(stable_views=2, min_views=2,
                                     min_translation_m=.5)
        modes = [(.999, Pose2D(1.865, -2.224, .913)),
                 (.001, Pose2D(2.035, 2.224, -2.229))]
        diag = dict(recovery_active=True, recovery_count=1,
                    recovery_translation_m=1.4, recovery_observation_count=40,
                    measurement_score=.96, dominant_position_spread_m=.05,
                    dominant_heading_spread_rad=.04,
                    dominant_particle_fraction=.99,
                    recovery_competitor_score_margin=.07)
        self.assertFalse(gate.update('LOCALIZING', diag, modes))
        diag['recovery_observation_count'] = 41
        self.assertTrue(gate.update('LOCALIZING', diag, modes))

    def test_restored_exploration_does_not_overweight_nearly_eliminated_alternative(self):
        # Directly reproduces several saved MCL hypotheses at 60 simulated
        # seconds. The old posterior-only chooser returned None.
        modes = [(.9999784806, Pose2D(1.864958, -2.223682, .913019)),
                 (.0000107597, Pose2D(2.035042, 2.223682, -2.228574)),
                 (.0000107597, Pose2D(-2.035042, -2.223682, .913019))]
        planner = ActiveExplorationPlanner(distance_m=.12, lookahead_steps=3)
        self.assertIsNone(planner.choose(modes, self.grid, safety_grid=self.safety))
        # The original behavior falls back to bounded rotation/translation;
        # it does not promote a 0.001%-probability alias to 1/3 belief mass.

    def test_recovery_settings_keep_requested_200_particles_40_beams(self):
        import json
        cfg = json.loads((ROOT/'config'/'project_config.json').read_text())
        self.assertEqual(cfg['localization']['particle_count_recommendation'], 200)
        self.assertEqual(cfg['localization']['maximum_lidar_beams'], 40)
        self.assertTrue(cfg['localization']['recovery_global_refresh_enabled'])
        self.assertEqual(cfg['controller']['localization_active_lookahead_steps'], 3)

if __name__ == '__main__':
    unittest.main()
