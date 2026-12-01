"""Regressions extracted from the Nov 30 results(3) 16-run batch.

The batch showed two coupled problems around the movable red obstacle:
1. trusted TRACKING observations could still turn modest pose error into
   dozens of wall-ghost dynamic cells and hundreds of BLOCKED replans; and
2. once *any* such cell existed, MCL dropped the worst quarter of every scan,
   which could reinforce drift instead of masking only the actual object.

All fixtures are offline.  Production code still uses only encoder odometry,
LiDAR, the supplied static occupancy map, and its own estimator state.
"""
from __future__ import annotations

import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402
from temporary_obstacles import TemporaryObstacleLayer  # noqa: E402


class Results3DynamicFeedbackRegressions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map_fine.yaml")

    @staticmethod
    def trusted_layer():
        return TemporaryObstacleLayer(
            confirmation_count=3,
            ttl_s=5.0,
            wall_exclusion_base_m=0.18,
            wall_exclusion_range_fraction=0.04,
            extra_static_range_margin_m=0.02,
            independent_vote_interval_s=0.0,
            independent_vote_translation_m=0.03,
            maximum_observation_range_m=2.0,
        )

    def synthetic_scan(self, true_pose, red_blocker=False):
        x, y, heading = true_pose
        scan = []
        for beam in range(180):
            angle = -math.pi + beam * 2.0 * math.pi / 180.0
            direction = angle + heading
            vx, vy = math.cos(direction), math.sin(direction)
            distance = 0.06
            while distance < 4.0:
                wx, wy = x + distance * vx, y + distance * vy
                if (self.grid.world_occupied(wx, wy)
                        or (red_blocker and abs(wx) < 0.225 and abs(wy) < 0.225)):
                    scan.append((distance * math.cos(angle), distance * math.sin(angle)))
                    break
                distance += 0.025
        return scan

    def observe_moving_fixture(self, true_pose, estimated_pose, *, red_blocker=False):
        layer = self.trusted_layer()
        for index in range(5):
            dx = 0.04 * index
            true_view = (true_pose[0] + dx, true_pose[1], true_pose[2])
            estimated_view = (estimated_pose[0] + dx, estimated_pose[1], estimated_pose[2])
            layer.observe(
                self.synthetic_scan(true_view, red_blocker=red_blocker),
                Pose2D(*estimated_view),
                self.grid,
                time_s=0.32 * index,
                localization_state="TRACKING",
                motion_pose=Pose2D(dx, 0.0, 0.0),
            )
        return layer.active_world_points(1.60)

    def test_trusted_filter_reduces_wall_alias_and_keeps_real_blocker(self):
        # Same geometry used by the earlier seed-3 wall-return reproduction.
        wall_only = self.observe_moving_fixture(
            (-1.47, 0.39, -0.602831),
            (-1.42, 0.47, -0.445110),
            red_blocker=False,
        )
        blocked = self.observe_moving_fixture(
            (-1.48, 0.39, -0.069494),
            (-1.42, 0.47, -0.114061),
            red_blocker=True,
        )
        blocker_points = [
            point for point in blocked
            if abs(point[0]) < 0.5 and abs(point[1]) < 0.5
        ]
        self.assertLessEqual(len(wall_only), 6)
        self.assertGreaterEqual(len(blocker_points), 5)

    def test_trusted_confirmation_requires_small_encoder_translation(self):
        cells = [[0] * 70 for _ in range(35)]
        for row in range(35):
            cells[row][30] = 100
        grid = OccupancyGrid(cells, 0.1, 0.0, 0.0)
        layer = TemporaryObstacleLayer(
            confirmation_count=3,
            ttl_s=5.0,
            independent_vote_translation_m=0.03,
            maximum_observation_range_m=2.0,
        )
        estimate = Pose2D(0.5, 1.0, 0.0)
        for index in range(8):
            layer.observe(
                [(1.0, 0.0)], estimate, grid, index * 0.032,
                localization_state="TRACKING",
                motion_pose=Pose2D(0.0, 0.0, 0.0),
            )
        self.assertEqual(layer.active_count(0.3), 0)

        # Three views separated by >3 cm each may confirm the same real cell.
        for index, x in enumerate((0.04, 0.08, 0.12), start=9):
            layer.observe(
                [(1.0, 0.0)], estimate, grid, index * 0.032,
                localization_state="TRACKING",
                motion_pose=Pose2D(x, 0.0, 0.0),
            )
        self.assertGreater(layer.active_count(0.5), 0)

    def test_tracking_mask_removes_only_beams_near_confirmed_dynamic_points(self):
        grid = OccupancyGrid([[0] * 80 for _ in range(80)], 0.1, -4.0, -4.0)
        loc = StudentLocalizer((0.0, 0.0, 0.0), particle_count=20, random_seed=1)
        pose = Pose2D(0.0, 0.0, 0.0)
        loc._ensure_distance_field(grid)
        scan = []
        for index in range(20):
            angle = -0.6 + index * 1.2 / 19.0
            scan.append((1.0 * math.cos(angle), 1.0 * math.sin(angle)))

        target = scan[7]
        filtered = loc._robust_tracking_scan(
            pose, scan, grid,
            dynamic_points_world=[target],
        )
        removed = len(scan) - len(filtered)
        self.assertGreaterEqual(removed, 1)
        self.assertLessEqual(removed, 5)
        self.assertNotIn(target, filtered)

        unchanged = loc._robust_tracking_scan(
            pose, scan, grid,
            dynamic_points_world=[(3.0, 3.0)],
        )
        self.assertEqual(unchanged, scan)

    def test_project_config_adds_short_loss_grace_and_trusted_filters(self):
        config = json.loads((ROOT / "config" / "project_config.json").read_text())
        localization = config["localization"]
        controller = config["controller"]
        self.assertGreaterEqual(localization["lost_measurement_updates"], 8)
        self.assertAlmostEqual(controller["temporary_obstacle_wall_exclusion_base_m"], 0.18)
        self.assertAlmostEqual(controller["temporary_obstacle_wall_exclusion_range_fraction"], 0.04)
        self.assertAlmostEqual(controller["temporary_obstacle_vote_translation_m"], 0.03)
        self.assertLessEqual(controller["temporary_obstacle_max_range_m"], 2.0)


if __name__ == "__main__":
    unittest.main()
