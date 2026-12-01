"""Focused regressions for the Nov 30 uncertain-start localization failures.

The saved seed-3/4 Webots runs showed a correct dominant pose for many meters,
but the global-start recovery never graduated because a historical 0.05 mean
score-margin guard remained unsatisfied.  Seed 4 then approached the movable
red blocker and static-map scan agreement collapsed.  These tests keep the
kidnapped-robot guard intact while making already-confirmed tracking robust to
a minority of dynamic-object endpoints.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import Particle, RecoveryHypothesis, StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402


class RedBlockLocalizationStabilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")

    @staticmethod
    def mature_candidate(*, global_start: bool, started_from_loss: bool = False):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200,
                               maximum_lidar_beams=40)
        loc._initialization_mode = "global_free_space" if global_start else "nominal"
        loc._recovery_active = True
        loc._recovery_started_from_loss = started_from_loss
        loc._recovery_translation_m = 2.2
        loc._recovery_observation_count = 65
        # Intentionally below the historical 0.05 mean-score margin, matching
        # the ~0.03 margin seen in the new seed-3/4 Webots logs.
        loc._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(-1.0, 0.5, 0.2), math.log(0.9995),
                               0.82, score_sum=53.30, score_count=65),
            RecoveryHypothesis(Pose2D(2.7, -1.5, -2.9), math.log(0.0005),
                               0.79, score_sum=51.35, score_count=65),
        ]
        return loc

    def test_mature_global_start_can_resolve_with_overwhelming_posterior(self):
        loc = self.mature_candidate(global_start=True)
        self.assertAlmostEqual(
            loc._recovery_hypotheses[0].mean_measurement_score()
            - loc._recovery_hypotheses[1].mean_measurement_score(),
            0.03, places=6,
        )
        self.assertEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_mature_exception_does_not_apply_before_large_multiview_evidence(self):
        loc = self.mature_candidate(global_start=True)
        loc._recovery_translation_m = 1.99
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )
        loc._recovery_translation_m = 2.2
        loc._recovery_observation_count = 59
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def test_mature_exception_never_weakens_kidnapped_recovery(self):
        loc = self.mature_candidate(global_start=True, started_from_loss=True)
        self.assertNotEqual(
            loc._classify_recovery(loc._recovery_probabilities()), "resolved"
        )

    def synthetic_scan(self, pose, *, add_red_block: bool):
        x, y, heading = pose
        hits = []
        for i in range(240):
            angle = -math.pi + i * 2 * math.pi / 240
            distance = 0.05
            while distance < 4.0:
                px = x + distance * math.cos(heading + angle)
                py = y + distance * math.sin(heading + angle)
                if self.grid.world_occupied(px, py) or (
                    add_red_block and abs(px) < 0.28 and abs(py) < 0.28
                ):
                    break
                distance += 0.025
            if distance < 3.97:
                hits.append((distance * math.cos(angle), distance * math.sin(angle)))
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200,
                               maximum_lidar_beams=40)
        return loc._select_scan_points(hits)

    def test_trusted_tracking_masks_minority_red_block_endpoints(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200,
                               maximum_lidar_beams=40)
        loc._raw_grid = self.grid
        loc._ensure_distance_field(self.grid)
        # Central-corridor pose whose view includes the movable blocker.
        true_pose = Pose2D(0.07, -0.33, 3.10)
        scan = self.synthetic_scan((true_pose.x, true_pose.y, true_pose.theta),
                                   add_red_block=True)
        raw_score = loc._particle_measurement_score(
            Particle(true_pose.x, true_pose.y, true_pose.theta, 1.0),
            scan, self.grid,
        )
        # Production now supplies the confirmed dynamic surface locations,
        # so only beams geometrically tied to the red blocker are masked.
        c = math.cos(true_pose.theta)
        s = math.sin(true_pose.theta)
        dynamic_points = []
        for x_forward, y_left in scan:
            world_x = true_pose.x + c * x_forward - s * y_left
            world_y = true_pose.y + s * x_forward + c * y_left
            if abs(world_x) < 0.35 and abs(world_y) < 0.35:
                dynamic_points.append((world_x, world_y))
        filtered = loc._robust_tracking_scan(
            true_pose, scan, self.grid,
            dynamic_points_world=dynamic_points,
        )
        filtered_score = loc._particle_measurement_score(
            Particle(true_pose.x, true_pose.y, true_pose.theta, 1.0),
            filtered, self.grid,
        )
        self.assertEqual(len(scan), 40)
        self.assertEqual(len(filtered), 30)
        self.assertGreater(filtered_score, raw_score + 0.08)
        self.assertGreater(filtered_score, 0.70)

    def test_robust_mask_still_keeps_majority_of_scan(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200,
                               maximum_lidar_beams=40)
        loc._raw_grid = self.grid
        loc._ensure_distance_field(self.grid)
        pose = Pose2D(-2.4, 1.2, 0.7)
        scan = self.synthetic_scan((pose.x, pose.y, pose.theta), add_red_block=False)
        filtered = loc._robust_tracking_scan(pose, scan, self.grid)
        self.assertEqual(filtered, scan)


if __name__ == "__main__":
    unittest.main()
