"""Regression checks for Goal C -> HOME and bounded recovery continuation."""
from __future__ import annotations

import csv
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "controllers/project_starter"), str(ROOT / "tests"), str(ROOT / "tools")]

from active_exploration import ActiveExplorationPlanner, ActiveLocalizationRecoveryMotion
from occupancy_grid import OccupancyGrid
from planning import SUCCESS, NO_PATH, plan_world_path, remaining_route_is_clear
from temporary_obstacles import TemporaryObstacleLayer
from run_task67_scenarios import summarize_task67
from test_task67_merge_integration import FakeLocalizer, FakeRobot, ModeWiringSmokeTests
from odometry import Pose2D


class TestHomeLocalization(FakeLocalizer):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.position = Pose2D(*kwargs["initial_pose"])


class TargetedRouteTests(unittest.TestCase):
    def test_home_leg_goal_c_to_home_favors_lower_route_on_real_map(self):
        grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map_fine.yaml")
        # Known physical blocker is only in the test; it is NOT added to the
        # project's permanent map or provided as a ground-truth map to MCL.
        layer = TemporaryObstacleLayer(1, 100)
        layer._observation_grid = grid
        for r in range(grid.height):
            for c in range(grid.width):
                x, y = grid.cell_to_world(r, c)
                if abs(x) <= .225 and abs(y) <= .225:
                    layer._active[(r, c)] = 100
        module = ModeWiringSmokeTests.load_controller()
        route, state, clearance, planning = module.plan_adaptive_route(
            grid, layer, (3.2, -2.2), (-3.2, -2.2),
            nominal_clearance_m=.20, narrow_clearance_m=.10,
            dynamic_clearance_m=.08, time_s=0)
        self.assertEqual(state, SUCCESS)
        self.assertGreaterEqual(clearance, .10)
        self.assertTrue(remaining_route_is_clear(planning, (3.2, -2.2), route))
        # Crossing the central x=0 region occurs SOUTH of the red box,
        # without passing through the box or prescribing hardcoded via-points.
        central = [(x, y) for x, y in route if abs(x) <= 1.6]
        self.assertTrue(central)
        self.assertTrue(all(y < -.25 for x, y in central), central)

    def test_tight_door_can_use_configured_minimum_margin(self):
        grid = OccupancyGrid([[0] * 40 for _ in range(40)], .05, 0, 0)
        for r in range(40):
            if not 16 <= r <= 23:
                grid.cells[r][20] = 100
        layer = TemporaryObstacleLayer(1, 10)
        module = ModeWiringSmokeTests.load_controller()
        start, goal = (.55, 1.0), (1.45, 1.0)
        self.assertEqual(plan_world_path(grid.inflated(.20), start, goal)[1], NO_PATH)
        route, state, clearance, planning = module.plan_adaptive_route(
            grid, layer, start, goal, nominal_clearance_m=.20,
            narrow_clearance_m=.10, dynamic_clearance_m=.08, time_s=0)
        self.assertEqual(state, SUCCESS)
        self.assertAlmostEqual(clearance, .10)
        self.assertTrue(remaining_route_is_clear(planning, start, route))
        for a, b in zip([start] + route, route):
            self.assertTrue(grid.footprint_path_clear(*a, *b, .075))

    def test_dynamic_padding_not_obstacle_footprint_can_escape(self):
        grid = OccupancyGrid([[0] * 80 for _ in range(80)], .05, 0, 0)
        layer = TemporaryObstacleLayer(1, 20)
        layer._observation_grid = grid
        hit = grid.world_to_cell(1., 1.)
        layer._active[hit] = 20.0
        hit_x, hit_y = grid.cell_to_world(*hit)
        start = (hit_x + .05, hit_y)
        planning = layer.build_planning_grid(
            grid, .2, 0., start_xy=start, dynamic_inflation_radius_m=.08)
        self.assertFalse(planning.world_occupied(*start))
        self.assertEqual(plan_world_path(planning, start, (2.2, 1.0))[1], SUCCESS)
        # Actually occupying a hit cell must still be rejected.
        collision = layer.build_planning_grid(
            grid, .2, 0., start_xy=(hit_x, hit_y), dynamic_inflation_radius_m=.08)
        self.assertTrue(collision.world_occupied(hit_x, hit_y))

    def test_runtime_home_leg_uses_home_as_goal(self):
        module = ModeWiringSmokeTests.load_controller()
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / 'run_home_leg'
            out_dir.mkdir()
            with patch.dict(os.environ, {'CMPE185_TEST_HOME_LEG': '1', 'CMPE185_AUTO_SCENARIO': 'home_leg', 'CMPE185_MAPPING_MODE': 'off'}), \
                 patch.object(module, 'create_run_directory', return_value=out_dir), \
                 patch.object(module, 'StudentLocalizer', TestHomeLocalization), \
                 patch.object(module, 'Robot', FakeRobot):
                module.main()
            with (out_dir / 'student.csv').open(newline='', encoding='utf-8') as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[-1]['active_goal'], 'HOME')
            self.assertEqual(rows[-1]['scenario_name'], 'home_leg')
            self.assertEqual(int(rows[-1]['route_version']), 1)
            self.assertAlmostEqual(float(rows[-1]['estimated_x_m']), 3.2, delta=.001)

    def test_home_leg_summary_requires_actual_home_completion(self):
        evalrows = [dict(time_s='100', goals_reached_ground_truth='3',
                         collision_episodes='0', auto_blocker_state='placed')]
        student = [dict(scenario_name='home_leg', experiment_method='full_student_method',
                        mcl_state='TRACKING', event='REPLAN_REQUEST',
                        temporary_obstacle_count='2', avoidance_state='inactive')]
        console = '[TASK67-AUTO] HOME LEG: robot at Goal C'
        checks = {r['check']:r['pass'] for r in summarize_task67('home_leg', evalrows, student, console)}
        self.assertEqual(checks['goal_c_to_home_completed'], 'false')
        evalrows.append(dict(time_s='145', goals_reached_ground_truth='4',
                             collision_episodes='0', auto_blocker_state='placed'))
        checks = {r['check']:r['pass'] for r in summarize_task67('home_leg', evalrows, student, console)}
        self.assertEqual(checks['goal_c_to_home_completed'], 'true')


class TestRecoveryBudgetExtension(unittest.TestCase):
    def test_extends_only_exhausted_paused_recovery_with_caller_cap(self):
        class Fixed:
            def stop(self): pass
        action = ActiveLocalizationRecoveryMotion(Fixed(), ActiveExplorationPlanner(),
                                                  time_step_s=.032, maximum_actions=24)
        action.phase = 'paused'
        action.decision_count = 24
        self.assertTrue(action.extend_after_cautious_progress(8))
        self.assertEqual(action.max_actions, 32)
        self.assertTrue(action.resume())
        self.assertTrue(action.active)
        self.assertFalse(action.stop_reason)

    def test_no_extension_before_budget_exhausted(self):
        class Fixed:
            def stop(self): pass
        action = ActiveLocalizationRecoveryMotion(Fixed(), ActiveExplorationPlanner(),
                                                  time_step_s=.032, maximum_actions=24)
        action.phase = 'paused'
        action.decision_count = 14
        self.assertFalse(action.extend_after_cautious_progress(8))
        self.assertEqual(action.max_actions, 24)


if __name__ == '__main__':
    unittest.main()
