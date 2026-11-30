"""Replay the *controller-side* evidence from the Nov 30 seed-3/4 Webots runs.

Only student MCL values are supplied to the production logic under test.
Neither the Supervisor's pose nor its goal counter is used in the controller.
"""
from __future__ import annotations
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from cautious_navigation import (CautiousNavigationGate,
    provisional_goal_blockers, advance_intermediate_goal_if_ready,
    ExhaustedRouteGoalHandoff)
from route_manager import RouteManager
from odometry import Pose2D


def recorded_mcl(score, *, views=168, translated=6.061,
                 margin=.02755, top_prob=1., spread=.1062,
                 global_start=True):
    return {
        'recovery_count': 1,
        'recovery_active': True,
        'recovery_initial_global_start': global_start,
        'recovery_evidence_ready': True,
        'recovery_translation_m': translated,
        'recovery_observation_count': views,
        'recovery_competitor_score_margin': margin,
        'measurement_score': score,
        'top_hypothesis_probability': top_prob,
        'dominant_particle_fraction': .995,
        'dominant_position_spread_m': spread,
        'dominant_heading_spread_rad': .12,
    }


class Seed34LiveRepairTests(unittest.TestCase):
    @staticmethod
    def pose():
        return Pose2D(-2.126, 1.035, 0.5)

    def active_gate(self):
        g = CautiousNavigationGate(stable_views=1)
        p = self.pose()
        self.assertTrue(g.update('LOCALIZING', recorded_mcl(.95, views=166),
                                 [(1., p)], odometry_pose=p))
        return g, p

    def test_seed3_single_weak_scan_does_not_discard_established_track(self):
        gate, pose = self.active_gate()
        # Actual saved sequence: scan 167=.5687, scan 168=.5491, scan 169=.5915.
        for score, obs, grace in ((.56865755, 167, False),
                                  (.54908870, 168, True),
                                  (.59146299, 169, False)):
            self.assertTrue(gate.update('LOCALIZING',
                recorded_mcl(score, views=obs), [(1., pose)],
                odometry_pose=pose))
            self.assertEqual(gate.last_scan_grace, grace)
            if grace:
                self.assertEqual(gate.reason, 'provisional_compact_mode_scan_grace')
        self.assertTrue(gate.active)
        self.assertNotEqual(gate.transition, 'demoted')

    def test_seed3_consecutive_weak_scans_still_force_relocalization(self):
        g, pose = self.active_gate()
        for obs in (167, 168):
            self.assertTrue(g.update('LOCALIZING',
                recorded_mcl(.53, views=obs), [(1., pose)],
                odometry_pose=pose))
        self.assertFalse(g.update('LOCALIZING',
            recorded_mcl(.53, views=169), [(1., pose)],
            odometry_pose=pose))
        self.assertEqual(g.transition, 'demoted')

    def test_seed3_materially_bad_scan_still_demotes_immediately(self):
        g, pose = self.active_gate()
        self.assertFalse(g.update('LOCALIZING',
            recorded_mcl(.49, views=167), [(1., pose)],
            odometry_pose=pose))
        self.assertEqual(g.transition, 'demoted')

    def test_seed3_kidnap_or_immature_belief_no_score_grace(self):
        for evidence in (
            recorded_mcl(.549, views=167, global_start=False),
            recorded_mcl(.549, views=17, translated=.8),
            recorded_mcl(.549, views=167, margin=.004),
        ):
            with self.subTest(evidence=evidence):
                gate, pose = self.active_gate()
                self.assertFalse(gate.update('LOCALIZING', evidence,
                    [(1., pose)], odometry_pose=pose))

    def test_seed4_mature_provisional_goal_a_advances_to_b(self):
        mcl = recorded_mcl(.67253004, views=118,
                           translated=4.2881, margin=.030765)
        self.assertEqual((), provisional_goal_blockers(
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='global_free_space', diagnostics=mcl,
            has_next_goal=True))
        manager = RouteManager([(-3.2, 2.2), (1.3, 2.2),
                                (3.2, -2.2), (-3.2, -2.2)],
                               goal_tolerance=.10)
        pose = Pose2D(-3.188003, 2.12914, 0.)
        self.assertTrue(advance_intermediate_goal_if_ready(
            manager, pose, localization_ready=True, mcl_state='LOCALIZING',
            cautious_active=True, initialization_mode='global_free_space',
            diagnostics=mcl, number_of_goals=4))
        self.assertEqual(manager.active_goal_index, 1)
        self.assertFalse(manager.state == 'COMPLETE')

    def test_seed4_exhausted_route_latch_no_longer_waits_indefinitely(self):
        mcl = recorded_mcl(.67253004, views=118,
                           translated=4.2881, margin=.030765)
        manager = RouteManager([(-3.2, 2.2), (1.3, 2.2),
                                (3.2, -2.2), (-3.2, -2.2)],
                               goal_tolerance=.10)
        pose = Pose2D(-3.188003, 2.12914, 0.)
        latch = ExhaustedRouteGoalHandoff(hold_s=2.)
        kwargs = dict(mcl_state='LOCALIZING', cautious_active=True,
                      initialization_mode='global_free_space',
                      diagnostics=mcl, number_of_goals=4)
        self.assertFalse(latch.update(manager, pose, now_s=54., **kwargs))
        self.assertFalse(latch.update(manager, pose, now_s=55., **kwargs))
        self.assertTrue(latch.update(manager, pose, now_s=56.1, **kwargs))
        self.assertEqual(manager.active_goal_index, 1)

    def test_poor_scan_or_unresolved_competitor_still_blocks_handoff(self):
        for changes in (
            {'score': .62},
            {'margin': .01},
            {'views': 10},
            {'translated': .2},
            {'spread': .25},
            {'top_prob': .6},
            {'global_start': False},
        ):
            with self.subTest(changes=changes):
                options = dict(score=.67253004, views=118,
                               translated=4.2881, margin=.030765)
                options.update(changes)
                mcl = recorded_mcl(**options)
                self.assertTrue(provisional_goal_blockers(
                    mcl_state='LOCALIZING', cautious_active=True,
                    initialization_mode='global_free_space', diagnostics=mcl,
                    has_next_goal=True))

    def test_no_provisional_final_goal_or_nominal_kidnap(self):
        mcl = recorded_mcl(.67253004, views=118,
                           translated=4.2881, margin=.030765)
        for params in (
            {'initialization_mode': 'nominal',
             'diagnostics': recorded_mcl(.67253004, views=118, translated=4.2881,
                                         margin=.030765, global_start=False),
             'has_next_goal': True},
            {'initialization_mode': 'global_free_space',
             'diagnostics': mcl, 'has_next_goal': False},
        ):
            self.assertTrue(provisional_goal_blockers(
                mcl_state='LOCALIZING', cautious_active=True, **params))


if __name__ == '__main__':
    unittest.main()
