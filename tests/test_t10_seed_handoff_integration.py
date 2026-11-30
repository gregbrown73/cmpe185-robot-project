"""Regression for seed-1 vs seed-12 uncertain-start handoff telemetry.

The fix uses only localizer state and hypothesis probabilities, never Supervisor
pose or ground-truth goal counters.
"""
import sys
import unittest
from math import log
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from localization import StudentLocalizer, RecoveryHypothesis
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from cautious_navigation import provisional_goal_blockers


class InitialPriorAndHandoffTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map.yaml')

    def test_initialization_prior_remains_correct_after_reset(self):
        for mode, expected in [('global_free_space', True), ('nominal', False)]:
            with self.subTest(mode=mode):
                localizer = StudentLocalizer((-3.2, -2.2, 0), particle_count=30)
                localizer.initialize(self.grid, initialization_mode=mode)
                d = localizer.get_debug_diagnostics()
                self.assertEqual(d['recovery_initial_global_start'], expected)
                self.assertEqual(localizer._initialization_mode, mode)

    def test_top_probability_agrees_with_hypothesis_posterior(self):
        localizer = StudentLocalizer((-3.2, -2.2, 0), particle_count=30)
        localizer.initialize(self.grid, initialization_mode='global_free_space')
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(-3.2, 2.2, 0), log(999), 0.91),
            RecoveryHypothesis(Pose2D(2.0, 1.65, 0), log(1), 0.90),
        ]
        d = localizer.get_debug_diagnostics()
        self.assertAlmostEqual(d['top_hypothesis_probability'], 0.999, places=6)
        self.assertAlmostEqual(d['top_hypothesis_probability'],
                               max(prob for prob, _ in localizer.get_recovery_hypotheses()))

    def test_seed_one_recorded_evidence_no_longer_reports_false_blockers(self):
        localizer = StudentLocalizer((-3.2, -2.2, 0), particle_count=30)
        localizer.initialize(self.grid, initialization_mode='global_free_space')
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(-3.183, 2.132, 0), log(1000), 0.89)
        ]
        localizer._recovery_active = True
        localizer._recovery_translation_m = 7.83
        localizer._recovery_observation_count = 218
        localizer._measurement_score = 0.8901
        localizer._position_spread_m = 0.10
        localizer._heading_spread_rad = 0.11
        # The localizer's cluster statistics require actual clustered particles.
        d = localizer.get_debug_diagnostics()
        d.update(recovery_evidence_ready=True,
                 dominant_particle_fraction=1.0,
                 dominant_position_spread_m=0.10,
                 dominant_heading_spread_rad=0.11)
        blockers = provisional_goal_blockers(
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='global_free_space', diagnostics=d,
            has_next_goal=True)
        self.assertNotIn('not_global_start', blockers)
        self.assertNotIn('low_hypothesis_probability', blockers)
        self.assertEqual(blockers, ())

    def test_nominal_start_still_cannot_use_provisional_handoff(self):
        localizer = StudentLocalizer((-3.2, -2.2, 0), particle_count=30)
        localizer.initialize(self.grid, initialization_mode='nominal')
        d = localizer.get_debug_diagnostics()
        d.update(recovery_active=True, recovery_evidence_ready=True,
                 recovery_translation_m=7.83, recovery_observation_count=218,
                 measurement_score=0.90, top_hypothesis_probability=1.0,
                 dominant_particle_fraction=1.0,
                 dominant_position_spread_m=0.10,
                 dominant_heading_spread_rad=0.11)
        blockers = provisional_goal_blockers(
            mcl_state='LOCALIZING', cautious_active=True,
            initialization_mode='nominal', diagnostics=d,
            has_next_goal=True)
        self.assertIn('not_global_start', blockers)

if __name__ == '__main__':
    unittest.main()
