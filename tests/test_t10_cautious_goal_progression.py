"""Regression for uncertain-start route_waiting after the robot reached A.

Does not use Supervisor truth inside the robot. The guard is evaluated using
only MCL diagnostics and the same goal/route manager used by the controller.
"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from cautious_navigation import provisional_goal_advance_allowed, advance_intermediate_goal_if_ready, provisional_goal_blockers
from route_manager import RouteManager
from odometry import Pose2D


class ProvisionalGoalProgressionTests(unittest.TestCase):
    @staticmethod
    def evidence(**changes):
        # Conservative readings at Goal A from the user's seed-1 Webots run.
        diag = {
            'recovery_active': True,
            'recovery_evidence_ready': True,
            'recovery_translation_m': 7.8,
            'recovery_observation_count': 217,
            'measurement_score': 0.897,
            'top_hypothesis_probability': 1.0,
            'dominant_particle_fraction': 1.0,
            'dominant_position_spread_m': 0.11,
            'dominant_heading_spread_rad': 0.124,
            'recovery_competitor_score_margin': 0.028,
        }
        diag.update(changes)
        return diag

    @staticmethod
    def allowed(diag, **overrides):
        params = dict(mcl_state='LOCALIZING', cautious_active=True,
                      initialization_mode='global_free_space',
                      has_next_goal=True, diagnostics=diag)
        params.update(overrides)
        return provisional_goal_advance_allowed(**params)

    def test_reached_intermediate_goal_can_advance_without_declaring_tracking(self):
        diag = self.evidence()
        self.assertTrue(self.allowed(diag))
        goals = [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)]
        manager = RouteManager(goals, goal_tolerance=0.10)
        self.assertTrue(manager.advance_goal(Pose2D(0.05, 0.01, 0.0)))
        self.assertEqual(manager.active_goal_index, 1)
        self.assertFalse(manager.state == 'COMPLETE')
        self.assertTrue(self.allowed(diag))
        self.assertTrue(manager.advance_goal(Pose2D(2.02, 0.01, 0.0)))
        self.assertFalse(self.allowed(diag, has_next_goal=False))

    def test_never_allow_kidnapping_or_final_home_without_tracking(self):
        diag = self.evidence()
        self.assertFalse(self.allowed(diag, initialization_mode='nominal'))
        self.assertFalse(self.allowed(diag, mcl_state='LOST'))
        self.assertFalse(self.allowed(diag, cautious_active=False))
        self.assertFalse(self.allowed(diag, has_next_goal=False))

    def test_ambiguous_or_unreliable_evidence_stays_blocked(self):
        for change in (
            {'recovery_active': False},
            {'recovery_evidence_ready': False},
            {'recovery_translation_m': 0.1},
            {'recovery_observation_count': 5},
            {'measurement_score': 0.55},
            {'top_hypothesis_probability': 0.7},
            {'dominant_particle_fraction': 0.55},
            {'dominant_position_spread_m': 0.3},
            {'dominant_heading_spread_rad': 0.38},
        ):
            with self.subTest(change=change):
                self.assertFalse(self.allowed(self.evidence(**change)))

    def test_goal_distance_tolerance_is_still_enforced(self):
        manager = RouteManager([(1.0, 1.0), (2.0, 2.0)], goal_tolerance=0.10)
        self.assertTrue(self.allowed(self.evidence()))
        self.assertFalse(manager.advance_goal(Pose2D(1.16, 1.0, 0)))
        self.assertEqual(manager.active_goal_index, 0)
        self.assertTrue(manager.advance_goal(Pose2D(1.08, 1.0, 0)))

    def test_recorded_uncertain_start_A_handoff_advances_to_B(self):
        # Snapshot from the uploaded 2026-11-30 Webots trace at t=372.16s:
        # lidar-informed MCL estimate was 0.070 m from goal A; the robot
        # was CAUTIOUS/LOCALIZING, with 7.83 m of translated exploration.
        # The prior integration stayed in route_waiting on A in spite of
        # evidence that met the provisional goal gate.
        manager = RouteManager([
            (-3.2, 2.2), (1.3, 2.2), (3.2, -2.2), (-3.2, -2.2),
        ], goal_tolerance=0.10)
        manager.install_route([(-3.18, 2.13)])
        observed_pose = Pose2D(-3.182891, 2.132016, 1.850892)
        evidence = self.evidence(
            recovery_translation_m=7.832102,
            recovery_observation_count=218,
            measurement_score=0.890102,
            top_hypothesis_probability=1.0,
            dominant_particle_fraction=1.0,
            dominant_position_spread_m=0.104475,
            dominant_heading_spread_rad=0.113314,
            recovery_competitor_score_margin=0.028038,
        )
        manager.advance_route(observed_pose)
        self.assertTrue(advance_intermediate_goal_if_ready(
            manager, observed_pose, localization_ready=True,
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='global_free_space', diagnostics=evidence,
            number_of_goals=4,
        ))
        self.assertEqual(manager.active_goal_index, 1)
        self.assertEqual(manager.current_goal(), (1.3, 2.2))
        self.assertEqual(manager.replan_reason, 'GOAL_CHANGED')
        self.assertFalse(manager.state == 'COMPLETE')

    def test_provisional_handoff_is_never_kidnapped_or_untrusted(self):
        evidence = self.evidence()
        for state, mode, ready, cautious in (
            ('LOCALIZING', 'nominal', True, True),
            ('LOCALIZING', 'global_free_space', False, True),
            ('LOST', 'global_free_space', True, True),
            ('LOCALIZING', 'global_free_space', True, False),
        ):
            with self.subTest(state=state, mode=mode, ready=ready, cautious=cautious):
                manager = RouteManager([(0.0, 0.0), (1.0, 0.0)], goal_tolerance=0.10)
                self.assertFalse(advance_intermediate_goal_if_ready(
                    manager, Pose2D(0.02, 0.0, 0.0),
                    localization_ready=ready, mcl_state=state,
                    cautious_active=cautious, initialization_mode=mode,
                    diagnostics=evidence, number_of_goals=2,
                ))
                self.assertEqual(manager.active_goal_index, 0)
        # Last HOME goal is never provisionally accepted, even on a compact
        # recovered hypothesis. The main controller requires TRACKING.
        manager = RouteManager([(0, 0)], goal_tolerance=0.10)
        self.assertFalse(advance_intermediate_goal_if_ready(
            manager, Pose2D(0.0, 0.0, 0.0),
            localization_ready=True, mcl_state='LOCALIZING',
            cautious_active=True, initialization_mode='global_free_space',
            diagnostics=evidence, number_of_goals=1,
        ))
        self.assertFalse(manager.state == 'COMPLETE')

    def test_localizer_global_flag_is_authoritative_and_kidnap_stays_blocked(self):
        # If an external Webots launcher changes the controller's default mode,
        # do not ignore the localizer's actual recorded initialization mode.
        evidence = self.evidence(recovery_initial_global_start=True)
        self.assertTrue(self.allowed(evidence, initialization_mode='nominal'))
        self.assertFalse(self.allowed(self.evidence(recovery_initial_global_start=False),
                                      initialization_mode='global_free_space'))
        self.assertFalse(self.allowed(self.evidence(recovery_initial_global_start=False),
                                      initialization_mode='nominal'))

    def test_uploaded_20261130_094335_near_A_can_handoff_and_report_denials(self):
        evidence = self.evidence(
            recovery_initial_global_start=True,
            recovery_translation_m=7.832102,
            recovery_observation_count=218,
            measurement_score=0.890102318,
            top_hypothesis_probability=1.0,
            dominant_particle_fraction=1.0,
            dominant_position_spread_m=0.104475,
            dominant_heading_spread_rad=0.113314,
        )
        manager = RouteManager([(-3.2, 2.2), (1.3, 2.2), (3.2, -2.2), (-3.2, -2.2)],
                               goal_tolerance=0.10)
        # Reproduce the route-exhausted condition from the new uploaded run.
        manager.install_route([(-3.182891, 2.132016)])
        pose = Pose2D(-3.182891, 2.132016, 0.0)
        manager.advance_route(pose)
        self.assertEqual((), provisional_goal_blockers(
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='nominal', diagnostics=evidence, has_next_goal=True))
        self.assertTrue(advance_intermediate_goal_if_ready(
            manager, pose, localization_ready=True, mcl_state='LOCALIZING',
            cautious_active=True, initialization_mode='nominal',
            diagnostics=evidence, number_of_goals=4))
        self.assertEqual(manager.current_goal(), (1.3, 2.2))
        # A weak scan must still prevent the same handoff.
        denial = provisional_goal_blockers(
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='nominal',
            diagnostics=self.evidence(recovery_initial_global_start=True,
                                      measurement_score=0.50), has_next_goal=True)
        self.assertIn('poor_scan_match', denial)

    def test_live_controller_uses_guard_but_preserves_strict_completion(self):
        source = (ROOT / 'controllers' / 'project_starter' / 'project_starter.py').read_text()
        self.assertIn('advance_intermediate_goal_if_ready(', source)
        self.assertIn('has_next_goal=prior_goal < number_of_goals - 1', (ROOT / 'controllers' / 'project_starter' / 'cautious_navigation.py').read_text())
        self.assertIn('advance_intermediate_goal_if_ready(', source)
        self.assertNotIn('localization_state = "TRACKING"  # force', source)
        self.assertNotIn('\"PROVISIONAL_GOAL_ADVANCED\"', source)


if __name__ == '__main__':
    unittest.main()
