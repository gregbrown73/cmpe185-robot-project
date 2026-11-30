"""Preserve the rollback architecture while testing targeted recovery changes.

These checks are offline invariants, not live Webots outcome tests.
"""
from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from active_exploration import ActiveExplorationPlanner
from cautious_navigation import CautiousNavigationGate
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from planning import SUCCESS, remaining_route_is_clear
from temporary_obstacles import TemporaryObstacleLayer


class RestoredStableConfiguration(unittest.TestCase):
    def test_geometry_and_recovery_configuration(self):
        cfg=json.loads((ROOT / 'config/project_config.json').read_text())
        ctl=cfg['controller']
        self.assertEqual(ctl['narrow_passage_minimum_saving_m'], 0.20)
        self.assertEqual(ctl['localization_active_lookahead_steps'], 3)
        self.assertEqual(ctl['localization_active_max_actions'], 48)
        self.assertNotIn('dynamic_replan_minimum_interval_s',ctl)
        self.assertNotIn('localization_uncertain_cautious_min_margin', ctl)
        self.assertEqual(cfg['localization']['particle_count_recommendation'], 200)
        self.assertEqual(cfg['localization']['maximum_lidar_beams'], 40)
        self.assertEqual(cfg['controller']['narrow_passage_static_clearance_m'], .1)
        self.assertEqual(cfg['controller']['temporary_obstacle_inflation_m'], .08)

    def test_advanced_modes_and_max_speed_retained(self):
        cfg=json.loads((ROOT / 'config/project_config.json').read_text())
        self.assertEqual(cfg['experiment']['method'], 'full_student_method')
        self.assertEqual(cfg['mapping']['mode'], 'slam')
        self.assertEqual(cfg['robot']['cruise_speed_m_s'], .1256)
        self.assertEqual(cfg['mapping']['slam_max_speed_m_s'], .1256)

    def test_recovery_planner_does_not_fabricate_weight_for_tiny_modes(self):
        grid=OccupancyGrid.from_files(ROOT/'maps'/'building_map.yaml')
        # A nearly eliminated hypothesis should not be forced to contribute
        # significant exploration weight; the MCL filter remains responsible
        # for retaining/reweighting plausible global alternatives.
        modes=[(.99997848,Pose2D(1.865,-2.224,.913)),
               (.00001076,Pose2D(2.035,2.224,-2.229)),
               (.00001076,Pose2D(-2.035,-2.224,.913))]
        planner=ActiveExplorationPlanner(distance_m=.12, lookahead_steps=3)
        self.assertIsNone(planner.choose(modes,grid,safety_grid=grid.inflated(.075)))

    def test_cautious_navigation_preserves_stable_view_gate(self):
        gate=CautiousNavigationGate(stable_views=2, min_views=2, min_translation_m=.5)
        diagnostics=dict(recovery_active=True,recovery_count=1,
                         recovery_translation_m=.8,recovery_observation_count=3,
                         recovery_competitor_score_margin=.01,
                         measurement_score=.95,dominant_position_spread_m=.04,
                         dominant_heading_spread_rad=.04,
                         dominant_particle_fraction=.97)
        modes=[(.9999,Pose2D(0,0,0)),(.0001,Pose2D(3,0,0))]
        self.assertFalse(gate.update('LOCALIZING',diagnostics,modes))
        diagnostics['recovery_observation_count']=4
        self.assertTrue(gate.update('LOCALIZING',diagnostics,modes))

    def test_focused_quick_selection_only_schedules_requested_cases(self):
        import subprocess
        sys.path.insert(0,str(ROOT/"tools"))
        import run_task10_matrix as matrix
        filtered=matrix.quick_plan(scenarios=('nominal','uncertain_start','blocked_route'),
                                   methods=('full_student_method',))
        self.assertEqual(len(filtered),3)
        self.assertTrue(all(c['smoke_goal_target']==2 for c in filtered))
        output=subprocess.check_output([
            sys.executable, str(ROOT/'tools'/'run_task10_matrix.py'),
            '--quick','--scenarios','nominal','uncertain_start','blocked_route',
            '--methods','full_student_method'], cwd=ROOT, text=True)
        self.assertIn('Planned 3 trials',output)
        self.assertNotIn('odometry_baseline',output)
        self.assertNotIn(' #01 slam ',output)

    def test_route_selection_avoids_unnecessary_narrow_margin(self):
        # Use the real building grid with a synthetic LiDAR-confirmed block.
        # The original 0.6-m saving requirement protects the wall margin
        # when a narrower candidate buys only a marginal shortcut.
        from test_task67_merge_integration import ModeWiringSmokeTests
        controller=ModeWiringSmokeTests.load_controller()
        grid=OccupancyGrid.from_files(ROOT/'maps'/'building_map_fine.yaml')
        layer=TemporaryObstacleLayer(confirmation_count=3,ttl_s=50)
        layer._observation_grid=grid
        for i in range(-5,6):
            for j in range(-5,6):
                cell=grid.world_to_cell(i*.05,j*.05+.10)
                layer._active[cell]=50.0
        start,goal=(-3.2,2.2),(1.3,2.2)
        route,status,clearance,planning=controller.plan_adaptive_route(
            grid,layer,start,goal,nominal_clearance_m=.2,
            narrow_clearance_m=.1,dynamic_clearance_m=.08,time_s=0,
            minimum_saving_m=.6)
        self.assertEqual(status,SUCCESS)
        self.assertEqual(clearance,.2)
        self.assertTrue(remaining_route_is_clear(planning,start,route))

if __name__=='__main__':unittest.main()
