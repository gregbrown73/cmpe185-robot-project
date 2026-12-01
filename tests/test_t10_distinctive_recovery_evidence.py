"""Regression tests for asymmetric static-feature evidence in kidnap recovery."""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402


class DistinctiveRecoveryEvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")

    @staticmethod
    def robot_point(pose: Pose2D, wx: float, wy: float):
        dx, dy = wx - pose.x, wy - pose.y
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        return (c * dx + s * dy, -s * dx + c * dy)

    def test_static_map_detects_two_small_isolated_components(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=50,
                               maximum_lidar_beams=40)
        loc._ensure_distinctive_static_cells(self.grid)
        self.assertEqual(len(loc._distinctive_static_cells), 18)

    def test_upper_left_crate_provides_multiple_distinctive_hits(self):
        # Approximate the successful kidnapped seed-2 recovery pose.  The
        # upper-left wooden crate is only ~0.7 m away and should contribute
        # several selected LiDAR endpoints.
        pose = Pose2D(-2.34, 2.07, 0.93)
        world_hits = [(-1.75, 2.25), (-1.65, 2.35), (-1.55, 2.45)]
        scan = [self.robot_point(pose, x, y) for x, y in world_hits]
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=50,
                               maximum_lidar_beams=40)
        self.assertGreaterEqual(
            loc._count_distinctive_static_hits(pose, scan, self.grid), 2
        )

    def test_endpoint_near_crate_is_rejected_when_range_does_not_match(self):
        # Endpoint-only evidence used to credit this beam: scaling the ray by
        # just 4% still leaves its projected endpoint beside the crate on the
        # coarse grid.  The measured range is now ~17 cm beyond the first
        # mapped crate surface, so it must not count as distinctive evidence.
        pose = Pose2D(-2.34, 2.07, 0.93)
        forward, left = self.robot_point(pose, -1.65, 2.35)
        stretched = [(forward * 1.04, left * 1.04)]
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=50,
                               maximum_lidar_beams=40)
        self.assertEqual(
            loc._count_distinctive_static_hits(pose, stretched, self.grid), 0
        )

    def test_mirrored_lower_corridor_pose_does_not_fake_crate_hits(self):
        # Approximate the false seed-3 hypothesis from results(20261201-083021).
        # The same local ray pattern must not be credited as distinctive static
        # evidence when transformed through this feature-poor mirrored pose.
        source_pose = Pose2D(-2.34, 2.07, 0.93)
        world_hits = [(-1.75, 2.25), (-1.65, 2.35), (-1.55, 2.45)]
        scan = [self.robot_point(source_pose, x, y) for x, y in world_hits]
        wrong_pose = Pose2D(1.56, -2.14, -1.745)
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=50,
                               maximum_lidar_beams=40)
        self.assertEqual(
            loc._count_distinctive_static_hits(wrong_pose, scan, self.grid), 0
        )


if __name__ == "__main__":
    unittest.main()
