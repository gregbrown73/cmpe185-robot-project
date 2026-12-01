"""Regression checks for bounded scan correction during global-start recovery.

The correction may improve heading / small x-y drift, but it cannot decide
whether an ambiguous global pose is trustworthy or bypass obstacle clearance.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import RecoveryHypothesis, StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D, wrap_angle  # noqa: E402


class RecoveryScanAlignmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")

    def make_localizer(self):
        loc = StudentLocalizer((-3.2, -2.2, 0), particle_count=200,
                               maximum_lidar_beams=40)
        loc.initialize(self.grid, initialization_mode="global_free_space")
        loc._ensure_distance_field(self.grid)
        return loc

    def synthetic_scan(self, loc, pose, *, add_red_block=False):
        x, y, heading = pose
        hits = []
        for i in range(180):
            angle = -math.pi + i * 2 * math.pi / 180
            distance = 0.05
            while distance < 4.0:
                px = x + distance * math.cos(heading + angle)
                py = y + distance * math.sin(heading + angle)
                if self.grid.world_occupied(px, py) or (
                    add_red_block and abs(px) < .23 and abs(py) < .23
                ):
                    break
                distance += 0.025
            if distance < 3.97:
                hits.append((distance * math.cos(angle), distance * math.sin(angle)))
        return loc._select_scan_points(hits)

    def setup_hypotheses(self, loc, estimated_pose):
        loc._recovery_hypotheses = [
            RecoveryHypothesis(estimated_pose, 0.0, 0.7, 0.7, 1),
            RecoveryHypothesis(Pose2D(2.0, -1.0, 0.0), -9.0, .5, .5, 1),
        ]

    def test_alignment_can_be_disabled_for_live_ab_diagnosis(self):
        loc = StudentLocalizer((-3.2, -2.2, 0), particle_count=200,
                               maximum_lidar_beams=40,
                               recovery_local_scan_alignment_enabled=False)
        loc.initialize(self.grid, initialization_mode="global_free_space")
        loc._ensure_distance_field(self.grid)
        true = (-2.4, 1.2, 0.7)
        scan = self.synthetic_scan(loc, true)
        self.setup_hypotheses(loc, Pose2D(-2.46, 1.24, 0.83))
        before = loc._recovery_hypotheses[0].pose
        loc._recovery_observation_count = 18
        self.assertFalse(loc._refine_dominant_recovery_pose(scan, self.grid))
        self.assertEqual(loc._recovery_hypotheses[0].pose, before)
        self.assertEqual(loc._recovery_scan_alignment_count, 0)

    def test_bounded_alignment_corrects_heading_in_known_building(self):
        loc = self.make_localizer()
        true = (-2.4, 1.2, 0.7)
        scan = self.synthetic_scan(loc, true)
        self.setup_hypotheses(loc, Pose2D(-2.46, 1.24, 0.83))
        before = loc._recovery_hypotheses[0].pose
        initial_score = loc._robust_recovery_alignment_score(before, scan, self.grid)
        loc._recovery_observation_count = 18
        self.assertTrue(loc._refine_dominant_recovery_pose(scan, self.grid))
        after = loc._recovery_hypotheses[0].pose
        self.assertLessEqual(math.hypot(after.x-before.x, after.y-before.y), .036)
        self.assertLessEqual(abs(wrap_angle(after.theta-before.theta)), .051)
        self.assertGreater(loc._robust_recovery_alignment_score(after, scan, self.grid),
                           initial_score + .02)
        self.assertEqual(loc.get_state(), "LOCALIZING")

    def test_red_block_returns_do_not_prevent_bounded_alignment(self):
        loc = self.make_localizer()
        true = (1.45, -.36, 3.02)
        scan = self.synthetic_scan(loc, true, add_red_block=True)
        self.setup_hypotheses(loc, Pose2D(1.39, -.32, 3.15))
        initial_heading_error = abs(wrap_angle(loc._recovery_hypotheses[0].pose.theta - true[2]))
        for evidence_count in (18, 21, 24):
            loc._recovery_observation_count = evidence_count
            loc._refine_dominant_recovery_pose(scan, self.grid)
        estimated = loc._recovery_hypotheses[0].pose
        self.assertLess(abs(wrap_angle(estimated.theta - true[2])), initial_heading_error)

    def test_no_correction_without_evidence_or_single_recovery_hypothesis(self):
        loc = self.make_localizer()
        scan = self.synthetic_scan(loc, (-2.4, 1.2, 0.7))
        start = Pose2D(-2.46, 1.24, 0.83)
        self.setup_hypotheses(loc, start)
        loc._recovery_observation_count = 9
        self.assertFalse(loc._refine_dominant_recovery_pose(scan, self.grid))
        self.assertEqual(loc._recovery_hypotheses[0].pose, start)
        loc._recovery_observation_count = 18
        loc._recovery_hypotheses[0].log_weight = -9.0
        self.assertFalse(loc._refine_dominant_recovery_pose(scan, self.grid))
        self.assertEqual(loc._recovery_hypotheses[0].pose, start)

    def test_invalid_footprint_cannot_be_used_as_recovery_anchor(self):
        loc = self.make_localizer()
        true = (-1.21, .43, -.13)
        scan = self.synthetic_scan(loc, true)
        bad = Pose2D(-1.27, .47, 0.0)
        self.assertFalse(self.grid.footprint_clear(bad.x, bad.y, loc.robot_radius_m))
        self.setup_hypotheses(loc, bad)
        loc._recovery_observation_count = 18
        self.assertFalse(loc._refine_dominant_recovery_pose(scan, self.grid))
        self.assertEqual(loc._recovery_hypotheses[0].pose, bad)


if __name__ == "__main__":
    unittest.main()
