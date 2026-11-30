"""Regression coverage for restoring the original T5-T8 cautious-navigation and
obstacle-replan paths while retaining T9-T11 experiment tooling.

These tests check structural safety and bounded behavior; they do not assert
that a provisional pose is globally correct.
"""
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers'/'project_starter'))
sys.path.insert(0,str(ROOT/'tools'))
from cautious_navigation import CautiousNavigationGate
from odometry import Pose2D
from run_task10_matrix import quick_plan, build_plan

class RestoredControllerBehavior(unittest.TestCase):
    def diagnostics(self, **changes):
        d=dict(recovery_active=True, recovery_count=1,
               recovery_translation_m=1.4, recovery_observation_count=25,
               measurement_score=.95, dominant_position_spread_m=.05,
               dominant_heading_spread_rad=.04,
               dominant_particle_fraction=.99,
               recovery_competitor_score_margin=.01)
        d.update(changes)
        poses=[(.999,Pose2D(1,1,0)),(.001,Pose2D(-1,-1,3.14))]
        return d,poses

    def test_restored_cautious_navigation_before_full_tracking(self):
        gate=CautiousNavigationGate(stable_views=2)
        d,modes=self.diagnostics()
        self.assertFalse(gate.update('LOCALIZING',d,modes))
        self.assertTrue(gate.update('LOCALIZING',dict(d,recovery_observation_count=26),modes))
        self.assertTrue(gate.active)
        self.assertEqual(gate.reason,'provisional_compact_mode')
        self.assertFalse(gate.update('TRACKING',dict(d,recovery_observation_count=27),modes))
        self.assertFalse(gate.active)

    def test_no_cautious_motion_without_sufficient_sensor_evidence(self):
        for change in (dict(recovery_translation_m=.1),dict(recovery_observation_count=3),
                       dict(measurement_score=.4),dict(dominant_position_spread_m=.9)):
            gate=CautiousNavigationGate(stable_views=1)
            d,modes=self.diagnostics(**change)
            self.assertFalse(gate.update('LOCALIZING',d,modes))

    def test_student_route_replan_not_held_by_new_throttle(self):
        src=(ROOT/'controllers/project_starter/project_starter.py').read_text()
        self.assertIn('remaining_route_is_clear(',src)
        self.assertIn('route_manager.request_replan("BLOCKED")',src)
        self.assertNotIn('obstacle_replan_gate',src)
        self.assertNotIn('waiting_dynamic_replan',src)

    def test_uncertain_smoke_uses_extended_window_official_unchanged(self):
        cases=quick_plan(scenarios=('uncertain_start',),methods=('full_student_method',))
        self.assertEqual(len(cases),1)
        self.assertEqual(cases[0]['duration_s'],480.0)
        self.assertEqual(cases[0]['stall_s'],210.0)
        self.assertEqual(cases[0]['smoke_goal_target'],2)
        self.assertEqual(build_plan()[0]['duration_s'],900.0)
        explicit=quick_plan(scenarios=('uncertain_start',),methods=('full_student_method',),
                            uncertain_duration_s=330,uncertain_stall_s=160)
        self.assertEqual(explicit[0]['duration_s'],330.0)
        self.assertEqual(explicit[0]['stall_s'],160.0)

if __name__=='__main__': unittest.main()
