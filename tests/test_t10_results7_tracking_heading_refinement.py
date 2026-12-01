from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "controllers" / "project_starter"))

from localization import Particle, StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402


class TrackingHeadingRefinementTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.grid = OccupancyGrid.from_files(PROJECT_ROOT / "maps" / "building_map.yaml")

    def synthetic_scan(self, pose, ray_count=180):
        x, y, theta = pose
        points = []
        step = max(0.02, 0.5 * self.grid.resolution)
        for index in range(ray_count):
            relative_angle = -math.pi + 2.0 * math.pi * index / ray_count
            world_angle = theta + relative_angle
            distance = 0.05
            while distance < 4.0:
                wx = x + distance * math.cos(world_angle)
                wy = y + distance * math.sin(world_angle)
                if self.grid.world_occupied(wx, wy):
                    break
                distance += step
            if distance < 3.96:
                points.append((
                    distance * math.cos(relative_angle),
                    distance * math.sin(relative_angle),
                ))
        return points

    def make_tracking_localizer(self, heading_bias=0.03):
        true_pose = (-3.2, -2.2, 0.0)
        loc = StudentLocalizer(
            true_pose,
            particle_count=20,
            maximum_lidar_beams=40,
            tracking_heading_refinement_enabled=True,
        )
        loc.particles = [
            Particle(true_pose[0], true_pose[1], heading_bias, 1.0 / 20.0)
            for _ in range(20)
        ]
        loc._state = "TRACKING"
        loc._confidence = 0.98
        loc._position_spread_m = 0.0
        loc._heading_spread_rad = 0.0
        loc._update_index = loc.TRACKING_HEADING_REFINE_PERIOD_UPDATES
        loc._ensure_distance_field(self.grid)
        scan = loc._select_scan_points(self.synthetic_scan(true_pose))
        return loc, scan

    def test_refinement_reduces_small_tracking_yaw_bias_without_moving_xy(self):
        loc, scan = self.make_tracking_localizer(0.03)
        before = [(p.x, p.y, p.theta) for p in loc.particles]
        correction = loc._maybe_refine_tracking_heading(
            scan, self.grid, dynamic_obstacle_active=False
        )
        self.assertLess(correction, 0.0)
        self.assertLessEqual(abs(correction), loc.TRACKING_HEADING_REFINE_MAX_STEP_RAD)
        self.assertGreaterEqual(abs(correction), 0.007)
        for old, new in zip(before, loc.particles):
            self.assertEqual((old[0], old[1]), (new.x, new.y))
            self.assertLess(abs(new.theta), abs(old[2]))
        self.assertEqual(loc._tracking_heading_refinement_count, 1)


    def test_real_run_scale_score_gain_is_not_rejected_by_threshold(self):
        # results(8) produced useful candidate gains around 0.007-0.014; the
        # previous 0.020 gate made the stabilizer unreachable in all four runs.
        self.assertLessEqual(loc_threshold := StudentLocalizer.TRACKING_HEADING_REFINE_MIN_IMPROVEMENT, 0.005)
        self.assertGreater(0.007, loc_threshold)

    def test_refinement_is_disabled_while_dynamic_obstacle_is_confirmed(self):
        loc, scan = self.make_tracking_localizer(0.03)
        correction = loc._maybe_refine_tracking_heading(
            scan, self.grid, dynamic_obstacle_active=True
        )
        self.assertEqual(correction, 0.0)
        self.assertTrue(all(abs(p.theta - 0.03) < 1e-12 for p in loc.particles))
        self.assertEqual(loc._tracking_heading_refinement_count, 0)

    def test_refinement_never_runs_outside_tracking(self):
        loc, scan = self.make_tracking_localizer(0.03)
        loc._state = "LOCALIZING"
        correction = loc._maybe_refine_tracking_heading(
            scan, self.grid, dynamic_obstacle_active=False
        )
        self.assertEqual(correction, 0.0)
        self.assertEqual(loc._tracking_heading_refinement_count, 0)


if __name__ == "__main__":
    unittest.main()
