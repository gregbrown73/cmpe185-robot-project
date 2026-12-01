"""Regression: pose uncertainty must not turn mapped walls into T7 obstacles.

These tests use known simulated poses and synthetic scans as *offline fixtures*
only. The production controller still receives LiDAR and its estimated pose,
never Supervisor ground truth.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from temporary_obstacles import TemporaryObstacleLayer


class UncertainWallReturnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map_fine.yaml')

    def synthetic_scan(self, true_pose, red_blocker=False):
        """Ray trace the static grid from a fixture pose, optionally adding the movable box."""
        x, y, heading = true_pose
        scan = []
        for beam in range(180):
            angle = -math.pi + beam * 2 * math.pi / 180
            direction = angle + heading
            vx, vy = math.cos(direction), math.sin(direction)
            r = .06
            while r < 4.0:
                wx, wy = x + r * vx, y + r * vy
                if (self.grid.world_occupied(wx, wy)
                        or (red_blocker and abs(wx) < .225 and abs(wy) < .225)):
                    scan.append((r * math.cos(angle), r * math.sin(angle)))
                    break
                r += .025
        return scan

    def observe(self, true_pose, estimated_pose, red_blocker=False, provisional=False):
        layer = TemporaryObstacleLayer(
            confirmation_count=3, ttl_s=1.5,
            **({
                'wall_exclusion_base_m': .20,
                'wall_exclusion_range_fraction': .10,
                'extra_static_range_margin_m': .16,
            } if provisional else {}),
        )
        scan = self.synthetic_scan(true_pose, red_blocker)
        for i in range(4):
            layer.observe(scan, Pose2D(*estimated_pose), self.grid,
                          time_s=i*.032, localization_state='TRACKING')
        return layer.active_world_points(.128)

    def test_pose_error_can_explain_false_dynamic_walls_and_filter_removes_them(self):
        # Recorded values from seed 3 around 170s. True pose is used only to
        # generate a deterministic wall-only scan, not by the detector.
        true_pose = (-1.47, .39, -.602831)
        estimated_pose = (-1.42, .47, -.445110)
        raw = self.observe(true_pose, estimated_pose)
        robust = self.observe(true_pose, estimated_pose, provisional=True)
        self.assertGreaterEqual(len(raw), 15, 'fixture must reproduce false walls')
        self.assertLessEqual(len(robust), 4, 'provisional detector should exclude wall ghosts')

    def test_red_blocker_still_confirms_from_a_different_view(self):
        true_pose = (-1.48, .39, -.069494)
        estimated_pose = (-1.42, .47, -.114061)
        static_only = self.observe(true_pose, estimated_pose, provisional=True)
        blocked = self.observe(true_pose, estimated_pose,
                               red_blocker=True, provisional=True)
        dynamic_points = [(x,y) for x,y in blocked if abs(x) < .5 and abs(y) < .5]
        self.assertEqual(len(static_only), 0)
        self.assertGreaterEqual(len(dynamic_points), 5)

    def test_trusted_layer_uses_original_t7_parameters(self):
        trusted = TemporaryObstacleLayer(confirmation_count=3, ttl_s=5.)
        self.assertAlmostEqual(trusted.wall_exclusion_base_m, .15)
        self.assertEqual(trusted.wall_exclusion_range_fraction, 0.)
        self.assertEqual(trusted.extra_static_range_margin_m, 0.)
        self.assertRaises(ValueError, TemporaryObstacleLayer,
                          wall_exclusion_range_fraction=-.01)

    def test_provisional_layer_recreated_with_same_filter_after_demotion(self):
        source = (ROOT / 'controllers' / 'project_starter' / 'project_starter.py').read_text()
        self.assertGreaterEqual(source.count('provisional_obstacles = fresh_provisional_obstacles()'), 4)
        self.assertIn('"provisional_wall_exclusion_range_fraction"', source)
        self.assertNotIn('provisional_obstacles = TemporaryObstacleLayer(', source)


if __name__ == '__main__':
    unittest.main()
