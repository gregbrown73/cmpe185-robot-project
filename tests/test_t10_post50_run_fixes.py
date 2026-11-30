"""Post-50-trial fixes grounded in the archived 2026-11-30 failure cases.

These tests isolate estimator/recovery behavior from the baseline and SLAM.
They do not claim Webots success without a subsequent live trial.
"""
from pathlib import Path
import json
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
sys.path.insert(0, str(ROOT / 'tools'))
from active_exploration import ActiveExplorationPlanner
from navigation import WaypointFollower
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from route_manager import RouteManager
from run_task10_matrix import build_plan, validate_plan
from scenario_variants import variant_for_seed


class TrialSeedsAndRecoveryTests(unittest.TestCase):
    def test_new_official_seeds_are_1_to_5_and_matched(self):
        cases = build_plan(methods=('odometry_baseline', 'full_student_method', 'slam'))
        self.assertEqual(len(cases), 50)
        self.assertEqual(sorted(set(x['seed'] for x in cases)), [1, 2, 3, 4, 5])
        self.assertEqual([variant_for_seed(i)['variant_index'] for i in range(1, 6)],
                         list(range(5)))
        self.assertTrue(validate_plan(cases, official=True))
        self.assertEqual({x['scenario'] for x in cases if x['method']=='slam'},
                         {'nominal', 'blocked_route'})
        for seed in range(1,6):
            for scenario in ('nominal', 'uncertain_start', 'blocked_route', 'kidnapped_robot'):
                pair = [x for x in cases if x['seed']==seed and x['scenario']==scenario
                        and x['method']!='slam']
                self.assertEqual(len(pair),2)
                self.assertEqual(pair[0]['blocker_pose'],pair[1]['blocker_pose'])
                self.assertEqual(pair[0]['uncertain_start_pose'],pair[1]['uncertain_start_pose'])
                self.assertEqual(pair[0]['kidnap_pose'],pair[1]['kidnap_pose'])

    def test_legacy_185_189_suite_remains_resumable(self):
        # Preserve old frozen physical perturbations for --resume on an
        # existing suite; never silently rewrite its experimental conditions.
        cases = build_plan(seed=185)
        for case in cases:
            old = variant_for_seed(case['seed'], anchor=185)
            case.update(old)
        self.assertTrue(validate_plan(cases, official=True))

    def test_student_goal_arrival_margin_avoids_false_success(self):
        config = json.loads((ROOT/'config/project_config.json').read_text())
        student_tolerance = config['controller']['student_goal_acceptance_tolerance_m']
        self.assertLessEqual(student_tolerance, 0.12)
        self.assertEqual(config['evaluation']['position_goal_tolerance_m'], 0.20)
        gate=RouteManager([(0.0,0.0)], goal_tolerance=student_tolerance)
        self.assertFalse(gate.advance_goal(Pose2D(0.15,0.0,0.0)))
        self.assertTrue(gate.advance_goal(Pose2D(0.08,0.0,0.0)))
        # Original baseline and offline evaluator are NOT edited.
        source=(ROOT/'controllers/project_starter/project_starter.py').read_text()
        self.assertIn('student_goal_acceptance_tolerance_m',source)
        self.assertIn('goal_tolerance=float(controller_config.get(',source)

    def test_stuck_rotation_can_exit_without_lowering_safety_enter_angle(self):
        config=json.loads((ROOT/'config/project_config.json').read_text())
        cfg=config['controller']
        self.assertEqual(cfg['rotate_exit_heading_error_rad'],0.055)
        self.assertEqual(cfg['student_rotate_exit_heading_error_rad'],0.12)
        follower=WaypointFollower(0.1256,0.2,0.025,0.24,0.12,1.45,0.55)
        # Facing away from a target triggers zero-linear-speed rotation.
        self.assertEqual(follower.command(Pose2D(0,0,0.45),(1,0))[0],0.0)
        # 0.10 rad error exits rotation safely; old 0.055 threshold did not.
        v,w=follower.command(Pose2D(0,0,0.10),(1,0))
        self.assertGreater(v,0.0)
        self.assertLessEqual(abs(w),0.55)

    def test_scan_tied_low_weight_alternatives_can_trigger_safe_view(self):
        # Recorded competing locations from earlier uncertain-start failures.
        candidates=[(.9999784806, Pose2D(1.864958,-2.223682,.913019)),
                    (.0000107597, Pose2D(2.035042,2.223682,-2.228574)),
                    (.0000107597, Pose2D(-2.035042,-2.223682,.913019))]
        grid=OccupancyGrid.from_files(ROOT/'maps/building_map.yaml')
        safe_grid=grid.inflated(.075)
        planner=ActiveExplorationPlanner(distance_m=.12,lookahead_steps=3)
        self.assertIsNone(planner.choose(candidates,grid,safety_grid=safe_grid))
        action=planner.choose(candidates,grid,safety_grid=safe_grid,
                              scan_tied_alternatives=True)
        self.assertIsNotNone(action)
        self.assertGreater(action.predicted_gain,planner.minimum_gain)
        for _,pose in candidates:
            self.assertTrue(planner._segment_safe(pose,action.turn_rad,safe_grid,
                                                 distance_m=action.lookahead_distance_m))
        cfg=json.loads((ROOT/'config/project_config.json').read_text())
        self.assertEqual(cfg['localization']['particle_count_recommendation'],200)
        self.assertEqual(cfg['localization']['maximum_lidar_beams'],40)
        self.assertTrue(cfg['localization']['recovery_global_refresh_enabled'])


if __name__ == '__main__':
    unittest.main()
