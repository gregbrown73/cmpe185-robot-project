"""Final 50-run regressions for kidnapped recovery and blocked-route seed 5.

These tests encode robot-side evidence only. Supervisor truth was used offline to
identify the failure signatures, never as input to localization/navigation.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))
sys.path.insert(0, str(ROOT / "tools"))

from localization import RecoveryHypothesis, StudentLocalizer  # noqa: E402
from odometry import Pose2D  # noqa: E402
from scenario_variants import variant_for_seed  # noqa: E402


class FinalMatrixRecoveryGuardTests(unittest.TestCase):
    @staticmethod
    def _localizer(*, translation, observations, top_score, competitor_score,
                   distinctive_observations=0, distinctive_hits=0,
                   top_probability=0.9999):
        mcl = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=100)
        mcl._recovery_active = True
        mcl._recovery_started_from_loss = True
        mcl._recovery_translation_m = float(translation)
        mcl._recovery_observation_count = int(observations)
        mcl._recovery_distinctive_observation_count = int(distinctive_observations)
        mcl._recovery_distinctive_total_hits = int(distinctive_hits)
        second = max(1.0e-8, 1.0 - float(top_probability))
        mcl._recovery_hypotheses = [
            RecoveryHypothesis(
                Pose2D(-0.35, -0.11, 1.84), math.log(top_probability),
                top_score, score_sum=top_score * observations,
                score_count=observations,
            ),
            RecoveryHypothesis(
                Pose2D(0.35, 0.11, -1.30), math.log(second),
                competitor_score, score_sum=competitor_score * observations,
                score_count=observations,
            ),
        ]
        return mcl

    def test_kidnap_seed5_style_zero_distinctive_alias_cannot_promote(self):
        # Final matrix seed 5 promoted after ~0.98 m / 27 views with no
        # distinctive evidence. Even a strong scan fit must not resolve a
        # post-kidnap symmetric corridor alias anymore.
        mcl = self._localizer(
            translation=0.98, observations=27,
            top_score=0.956, competitor_score=0.89,
            distinctive_observations=0, distinctive_hits=0,
            top_probability=0.9999,
        )
        self.assertNotEqual(
            mcl._classify_recovery(mcl._recovery_probabilities()), "resolved"
        )

    def test_kidnap_seed4_style_cumulative_distinctive_hits_can_promote_late(self):
        # Final matrix seed 4 had 3.17 m / 88 views, 39 cumulative crate hits,
        # but zero scans with two crate hits in one frame. Late mature recovery
        # should accept the sustained asymmetric evidence.
        mcl = self._localizer(
            translation=3.17, observations=88,
            top_score=0.923, competitor_score=0.901,
            distinctive_observations=0, distinctive_hits=39,
            top_probability=0.9999,
        )
        self.assertEqual(
            mcl._classify_recovery(mcl._recovery_probabilities()), "resolved"
        )

    def test_blocked_route_seed5_places_blocker_before_overlap_time(self):
        case = variant_for_seed(5)
        self.assertEqual(case["blocker_pose"], [-2.23, -0.28])
        self.assertEqual(case["blocker_place_s"], 18.0)


if __name__ == "__main__":
    unittest.main()
