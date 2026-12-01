"""Regression tests for the simplified single-blocker T7 mode."""
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from odometry import Pose2D
from occupancy_grid import OccupancyGrid
from temporary_obstacles import TemporaryObstacleLayer


class SingleClusterObstacleTests(unittest.TestCase):
    @staticmethod
    def grid():
        return OccupancyGrid([[0] * 140 for _ in range(120)], 0.05, -3.5, -3.0)

    def test_one_compact_cluster_confirms_once_and_freezes_shape(self):
        grid = self.grid()
        layer = TemporaryObstacleLayer(
            confirmation_count=3,
            ttl_s=5.0,
            single_cluster_mode=True,
            single_cluster_min_cells=3,
            single_cluster_max_span_m=0.75,
            single_cluster_max_cells=24,
        )
        pose = Pose2D(0.0, 0.0, 0.0)
        face = [(1.0, y) for y in (-0.10, -0.05, 0.0, 0.05, 0.10)]
        for i in range(3):
            layer.observe(face, pose, grid, i * 0.1, localization_state="TRACKING")
        self.assertGreaterEqual(layer.active_count(0.2), 3)
        first_count = layer.active_count(0.2)
        first_version = layer.version
        self.assertEqual(first_version, 1)

        # Seeing more of the same box must refresh its TTL without painting
        # more cells or forcing another A* map-version invalidation.
        wider_face = [(1.0, y) for y in (-0.20, -0.15, -0.10, -0.05, 0.0,
                                           0.05, 0.10, 0.15, 0.20)]
        for i in range(4, 10):
            layer.observe(wider_face, pose, grid, i * 0.1,
                          localization_state="TRACKING")
        self.assertEqual(layer.active_count(0.9), first_count)
        self.assertEqual(layer.version, first_version)

    def test_scattered_singletons_do_not_become_planning_obstacles(self):
        grid = self.grid()
        layer = TemporaryObstacleLayer(
            confirmation_count=3, ttl_s=5.0, single_cluster_mode=True,
        )
        pose = Pose2D(0.0, 0.0, 0.0)
        scattered = [(0.6, -0.6), (1.2, 0.1), (1.8, 0.7)]
        for i in range(6):
            layer.observe(scattered, pose, grid, i * 0.1,
                          localization_state="TRACKING")
        self.assertEqual(layer.active_count(0.6), 0)
        self.assertEqual(layer.version, 0)

    def test_default_config_selects_simple_production_mode(self):
        config = json.loads((ROOT / "config" / "project_config.json").read_text())
        self.assertTrue(config["controller"]["simple_dynamic_obstacle_mode"])
        self.assertNotIn("recovery_local_scan_alignment_enabled", config["localization"])
        self.assertNotIn("tracking_dynamic_beam_mask_enabled", config["localization"])
        self.assertNotIn("legacy_t7_obstacle_confirmation", config["controller"])


if __name__ == "__main__":
    unittest.main()
