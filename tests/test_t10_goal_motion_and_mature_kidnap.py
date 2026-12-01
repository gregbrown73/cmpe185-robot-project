"""Regressions for max-speed route travel and mature kidnapped recovery."""
from __future__ import annotations

import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import RecoveryHypothesis, StudentLocalizer  # noqa: E402
from navigation import WaypointFollower  # noqa: E402
from odometry import Pose2D  # noqa: E402


class GoalMotionAndMatureKidnapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads((ROOT / "config" / "project_config.json").read_text())

    def test_runtime_policy_requests_max_cruise_even_near_waypoint(self):
        rc = self.cfg["robot"]
        cc = self.cfg["controller"]
        self.assertTrue(cc["max_speed_when_traveling"])
        follower = WaypointFollower(
            rc["cruise_speed_m_s"], cc["waypoint_slowdown_distance_m"],
            cc["minimum_drive_speed_m_s"], cc["rotate_enter_heading_error_rad"],
            cc["rotate_exit_heading_error_rad"], cc["heading_gain"],
            cc["maximum_angular_speed_rad_s"], True,
        )
        # Only 8 cm from the route point: the old follower slowed here.
        v, w = follower.command(Pose2D(0.0, 0.0, 0.0), (0.08, 0.0))
        self.assertAlmostEqual(v, rc["cruise_speed_m_s"], places=9)
        self.assertAlmostEqual(w, 0.0, places=9)

    def test_runtime_policy_requests_max_cruise_with_small_heading_correction(self):
        rc = self.cfg["robot"]
        cc = self.cfg["controller"]
        follower = WaypointFollower(
            rc["cruise_speed_m_s"], cc["waypoint_slowdown_distance_m"],
            cc["minimum_drive_speed_m_s"], cc["rotate_enter_heading_error_rad"],
            cc["rotate_exit_heading_error_rad"], cc["heading_gain"],
            cc["maximum_angular_speed_rad_s"], True,
        )
        v, w = follower.command(Pose2D(0.0, 0.0, 0.0), (1.0, 0.10))
        self.assertEqual(follower.state, "drive")
        self.assertAlmostEqual(v, rc["cruise_speed_m_s"], places=9)
        self.assertGreater(w, 0.0)

    @staticmethod
    def mature_kidnap_candidate(*, translation=3.88, observations=107,
                                top_mean=.938841, competitor_mean=.897066,
                                distinctive_observations=1):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200,
                               maximum_lidar_beams=40)
        loc._initialization_mode = "nominal"
        loc._recovery_active = True
        loc._recovery_started_from_loss = True
        loc._recovery_translation_m = translation
        loc._recovery_observation_count = observations
        loc._recovery_distinctive_observation_count = distinctive_observations
        # Reproduce the final evidence from the latest kidnapped smoke run:
        # overwhelming posterior, 0.041775 mean-score separation, and many
        # translated observations.  No Supervisor truth enters this gate.
        loc._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(0.385, -0.119, -2.636), math.log(1.0),
                               top_mean, score_sum=top_mean*observations,
                               score_count=observations),
            RecoveryHypothesis(Pose2D(-3.665, -0.119, -2.636), math.log(1e-12),
                               competitor_mean,
                               score_sum=competitor_mean*observations,
                               score_count=observations),
        ]
        return loc

    def test_mature_kidnapped_evidence_can_promote(self):
        loc = self.mature_kidnap_candidate()
        self.assertEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_strong_kidnapped_evidence_can_promote_before_mature_gate(self):
        # Reproduces results(10) around 43-44 s: the physical pose was already
        # within a few centimeters, with 0.438 m / 12 translated observations,
        # 0.937 mean scan fit, +0.0278 competitor margin and 99.992% posterior
        # mass on the dominant mode. The old 0.50 m / 15-view gate then left
        # the robot rotating beside a wall for far longer than necessary.
        loc = self.mature_kidnap_candidate(
            translation=0.438, observations=12,
            top_mean=.937448, competitor_mean=.909688,
        )
        self.assertEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )


    def test_strong_kidnapped_shortcut_requires_distinctive_static_evidence(self):
        # results(20261201-083021) seed 3 produced a 180-degree symmetric alias
        # with 0.434 m / 12 views, 0.924 mean scan score, +0.034 margin and
        # >99.9% posterior mass. Wall/corridor evidence alone must not trigger
        # the fast kidnapped shortcut.
        loc = self.mature_kidnap_candidate(
            translation=0.434, observations=12,
            top_mean=.924106, competitor_mean=.890545,
            distinctive_observations=0,
        )
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_strong_kidnapped_exception_does_not_apply_to_early_alias(self):
        # Preserve the historical false-convergence guard: ~0.22 m / 6 views
        # is still far too little evidence even if one hypothesis briefly wins.
        loc = self.mature_kidnap_candidate(translation=0.22, observations=6)
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_strong_kidnapped_exception_still_requires_full_new_evidence_floor(self):
        # Just below either the translation or view threshold must remain
        # provisional even when scan/posterior quality is otherwise excellent.
        loc = self.mature_kidnap_candidate(
            translation=0.399, observations=12,
            top_mean=.94, competitor_mean=.91,
        )
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )
        loc = self.mature_kidnap_candidate(
            translation=0.44, observations=11,
            top_mean=.94, competitor_mean=.91,
        )
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_late_distinctive_kidnap_can_promote_with_small_margin(self):
        # Reproduces results(20261201-084959) kidnapped seed 3 once the robot
        # had actually reached the correct asymmetric region: ~3.93 m / 109
        # translated observations, three distinctive-feature observations,
        # 0.831 mean map score, +0.0068 competitor margin and >99.99% posterior
        # mass on the top mode. The previous mature gate stranded this correct
        # pose in LOCALIZING until the exploration budget exhausted.
        loc = self.mature_kidnap_candidate(
            translation=3.93, observations=109,
            top_mean=.831, competitor_mean=.8242,
            distinctive_observations=3,
        )
        self.assertEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_late_distinctive_kidnap_still_rejects_symmetric_corridor_alias(self):
        # The same late gate must not accept a wall-only mirrored hypothesis.
        # This preserves the reason the distinctive-feature requirement was
        # added in the first place.
        loc = self.mature_kidnap_candidate(
            translation=3.93, observations=109,
            top_mean=.86, competitor_mean=.852,
            distinctive_observations=0,
        )
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_mature_kidnapped_exception_requires_good_average_scan_fit(self):
        loc = self.mature_kidnap_candidate(top_mean=.88, competitor_mean=.838)
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )


if __name__ == "__main__":
    unittest.main()
