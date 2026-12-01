"""Task 5 safety regressions: trustworthy recovery or explicit ambiguity."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import RecoveryHypothesis, StudentLocalizer  # noqa: E402
from odometry import Pose2D  # noqa: E402


class Task5RecoveryTests(unittest.TestCase):
    def make_recovery(self):
        localizer = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=100)
        localizer._recovery_translation_m = 0.6
        localizer._recovery_observation_count = 17
        return localizer

    def test_low_posterior_competitor_with_tied_scan_fit_prevents_false_tracking(self):
        """A plausible third mode must not be ignored just because it has low weight."""
        localizer = self.make_recovery()
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(-2.0, 1.0, 0.0), math.log(0.91), 0.92),
            RecoveryHypothesis(Pose2D(1.0, 0.0, 0.0), math.log(0.08), 0.80),
            RecoveryHypothesis(Pose2D(2.0, 1.0, 0.0), math.log(0.01), 0.915),
        ]
        probs = localizer._recovery_probabilities()
        self.assertEqual(localizer._classify_recovery(probs), "ambiguous")
        self.assertTrue(localizer.get_debug_diagnostics()["recovery_ambiguous"])
        self.assertAlmostEqual(
            localizer.get_debug_diagnostics()["recovery_competitor_score_margin"],
            0.005,
        )

    def test_different_fit_competitors_allow_recovery(self):
        """The safety check must not prevent genuine observable recovery."""
        localizer = self.make_recovery()
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(-2.0, 1.0, 0.0), math.log(0.91), 0.92),
            RecoveryHypothesis(Pose2D(1.0, 0.0, 0.0), math.log(0.08), 0.80),
            RecoveryHypothesis(Pose2D(2.0, 1.0, 0.0), math.log(0.01), 0.75),
        ]
        self.assertEqual(
            localizer._classify_recovery(localizer._recovery_probabilities()),
            "resolved",
        )

    def test_ambiguous_state_reverts_if_all_modes_become_inconsistent(self):
        """LOCALIZING should describe live scan-consistent alternatives, not bad data."""
        localizer = self.make_recovery()
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(0.0, 0.0, 0.0), math.log(0.55), 0.92),
            RecoveryHypothesis(Pose2D(1.0, 0.0, 0.0), math.log(0.45), 0.915),
        ]
        self.assertEqual(
            localizer._classify_recovery(localizer._recovery_probabilities()),
            "ambiguous",
        )
        for candidate in localizer._recovery_hypotheses:
            candidate.measurement_score = 0.30
        self.assertEqual(
            localizer._classify_recovery(localizer._recovery_probabilities()),
            "searching",
        )
        self.assertFalse(localizer.get_debug_diagnostics()["recovery_ambiguous"])

    def test_evidence_ready_only_after_distance_and_observations(self):
        localizer = self.make_recovery()
        localizer._recovery_translation_m = 0.28
        localizer._recovery_observation_count = 7
        self.assertFalse(localizer.get_debug_diagnostics()["recovery_evidence_ready"])
        localizer._recovery_translation_m = 0.36
        localizer._recovery_observation_count = 10
        self.assertTrue(localizer.get_debug_diagnostics()["recovery_evidence_ready"])

    def test_fixed_public_diagnostics_unchanged(self):
        localizer = self.make_recovery()
        self.assertEqual(
            set(localizer.get_diagnostics()),
            {
                "ess", "position_spread_m", "heading_spread_rad",
                "measurement_score", "just_recovered",
            },
        )
        self.assertIn("recovery_competitor_score_margin", localizer.get_debug_diagnostics())


if __name__ == "__main__":
    unittest.main()
