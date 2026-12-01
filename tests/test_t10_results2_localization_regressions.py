"""Regressions extracted from the 16-run Nov 30 results(2) diagnostic batch.

These tests cover only failures observable from robot-allowed information:
- an absent recovery score margin must not crash cautious navigation;
- a millimetre-scale grid-boundary artifact must not destroy an otherwise
  confirmed TRACKING cloud; and
- the robust tracking beam mask is opt-in only when an independent dynamic
  obstacle layer has already confirmed an unexpected obstacle.
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from cautious_navigation import CautiousNavigationGate  # noqa: E402
from localization import Particle, StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402


class Results2LocalizationRegressions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")

    def test_none_competitor_margin_does_not_crash_cautious_continuation(self):
        gate = CautiousNavigationGate()
        gate.active = True
        gate._last_recovery_count = 1
        pose = Pose2D(-1.0, 0.5, 0.0)
        diagnostics = {
            "recovery_count": 1,
            "recovery_initial_global_start": True,
            "recovery_active": True,
            "recovery_translation_m": 2.2,
            "recovery_observation_count": 65,
            "recovery_competitor_score_margin": None,
            "measurement_score": 0.90,
            "dominant_position_spread_m": 0.05,
            "dominant_heading_spread_rad": 0.05,
            "dominant_particle_fraction": 0.99,
        }
        # The results(2) uncertain-start runs all died at this exact condition.
        result = gate.update(
            "LOCALIZING", diagnostics, [(1.0, pose)], odometry_pose=pose,
        )
        self.assertIsInstance(result, bool)

    def test_tracking_cloud_survives_tiny_all_particle_boundary_rejection(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=20, random_seed=4)
        # Exact map-valid boundary pose from the earlier seed-4 reproduction;
        # a 1.14 mm forward step is rejected by the discrete footprint sweep.
        p = Particle(-1.416613, 0.466919, -0.079014, 1.0 / 20.0)
        self.assertTrue(self.grid.footprint_clear(p.x, p.y, loc.robot_radius_m))
        proposal = loc._propagate_particle(p, (0.00114, 0.0))
        self.assertFalse(self.grid.footprint_path_clear(
            p.x, p.y, proposal.x, proposal.y, loc.robot_radius_m
        ))
        loc.particles = [Particle(p.x, p.y, p.theta, p.weight) for _ in range(20)]
        loc._state = "TRACKING"
        valid = loc._propagate_valid_particles((0.00114, 0.0), self.grid)
        self.assertEqual(valid, 20)
        self.assertEqual(loc._tracking_boundary_hold_count, 1)
        self.assertAlmostEqual(loc._tracking_boundary_hold_distance_m, 0.00114)
        self.assertAlmostEqual(loc.particles[0].x, p.x)

    def test_tracking_robust_mask_requires_confirmed_dynamic_context(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=20,
                               maximum_lidar_beams=20, random_seed=1)
        pose = Pose2D(-3.2, -2.2, 0.0)
        self.assertTrue(self.grid.footprint_clear(pose.x, pose.y, loc.robot_radius_m))
        loc.particles = [Particle(pose.x, pose.y, pose.theta, 1.0 / 20.0)
                         for _ in range(20)]
        loc._state = "TRACKING"
        loc._global_initialization_pending = False
        # A small synthetic scan is sufficient to exercise the branch; patch
        # the mask itself so this test checks gating rather than scan geometry.
        scan = [(0.5, 0.0), (0.4, 0.2), (0.4, -0.2)]
        with patch.object(loc, "_robust_tracking_scan", wraps=loc._robust_tracking_scan) as mask:
            loc.update(pose, (0.0, 0.0), scan, self.grid,
                       dynamic_obstacle_active=False)
            mask.assert_not_called()

        # A boolean by itself is no longer enough to let MCL cherry-pick a
        # generic 75% subset.  The confirmed dynamic surface locations must
        # also be supplied by the independent obstacle layer.
        loc.particles = [Particle(pose.x, pose.y, pose.theta, 1.0 / 20.0)
                         for _ in range(20)]
        loc._state = "TRACKING"
        loc._global_initialization_pending = False
        with patch.object(loc, "_robust_tracking_scan", wraps=loc._robust_tracking_scan) as mask:
            loc.update(pose, (0.0, 0.0), scan, self.grid,
                       dynamic_obstacle_active=True)
            mask.assert_not_called()

        loc.particles = [Particle(pose.x, pose.y, pose.theta, 1.0 / 20.0)
                         for _ in range(20)]
        loc._state = "TRACKING"
        loc._global_initialization_pending = False
        dynamic_point = (pose.x + 0.5, pose.y)
        with patch.object(loc, "_robust_tracking_scan", wraps=loc._robust_tracking_scan) as mask:
            loc.update(
                pose, (0.0, 0.0), scan, self.grid,
                dynamic_obstacle_active=True,
                dynamic_obstacle_points_world=[dynamic_point],
            )
            mask.assert_called_once()


if __name__ == "__main__":
    unittest.main()
