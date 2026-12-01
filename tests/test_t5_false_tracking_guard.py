"""Regression against premature false TRACKING in the Nov 29 kidnapped run.

The runtime is never given Supervisor truth. These tests exercise only the
loss-triggered MCL confirmation gate and preserve normal initialization.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "controllers" / "project_starter"))
from localization import RecoveryHypothesis, StudentLocalizer  # noqa: E402
from odometry import Pose2D  # noqa: E402


class KidnappedConfirmationRegression(unittest.TestCase):
    @staticmethod
    def candidate(*, kidnapped: bool, translation: float, views: int):
        mcl = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=100)
        mcl._recovery_active = True
        mcl._recovery_started_from_loss = kidnapped
        mcl._recovery_translation_m = translation
        mcl._recovery_observation_count = views
        mcl._recovery_hypotheses = [
            # The 2026-11-29 failure assigned ~97.7% of mass to a location
            # almost four meters from the robot after just 0.215 m / 6 views.
            RecoveryHypothesis(Pose2D(-2.9, -2.07, 0.0), math.log(0.977), 0.984),
            RecoveryHypothesis(Pose2D(1.1, -2.07, 0.0), math.log(0.023), 0.917),
        ]
        return mcl

    def test_six_views_do_not_irreversibly_confirm_wrong_corridor(self):
        mcl = self.candidate(kidnapped=True, translation=0.215, views=6)
        classification = mcl._classify_recovery(mcl._recovery_probabilities())
        self.assertNotEqual(classification, "resolved")
        self.assertTrue(mcl._recovery_active)
        self.assertEqual(len(mcl.get_recovery_hypotheses()), 2)

    def test_cautious_threshold_does_not_force_full_tracking(self):
        mcl = self.candidate(kidnapped=True, translation=0.65, views=14)
        self.assertNotEqual(mcl._classify_recovery(mcl._recovery_probabilities()), "resolved")
        mcl._recovery_observation_count = 15
        mcl._recovery_translation_m = 0.64
        self.assertNotEqual(mcl._classify_recovery(mcl._recovery_probabilities()), "resolved")

    def test_sustained_distinctive_evidence_can_still_confirm(self):
        mcl = self.candidate(kidnapped=True, translation=0.72, views=19)
        # Post-kidnap confirmation now requires at least some asymmetric
        # static-map evidence; model one multi-hit crate observation here.
        mcl._recovery_distinctive_observation_count = 1
        mcl._recovery_distinctive_total_hits = 2
        self.assertEqual(mcl._classify_recovery(mcl._recovery_probabilities()), "resolved")

    def test_initial_global_search_uses_previous_gate(self):
        mcl = self.candidate(kidnapped=False, translation=0.22, views=6)
        self.assertEqual(mcl._classify_recovery(mcl._recovery_probabilities()), "resolved")

    def test_tied_scan_fit_still_blocks_confirmation(self):
        mcl = self.candidate(kidnapped=True, translation=1.0, views=25)
        mcl._recovery_hypotheses[1].measurement_score = 0.98
        self.assertNotEqual(mcl._classify_recovery(mcl._recovery_probabilities()), "resolved")


if __name__ == "__main__":
    unittest.main()
