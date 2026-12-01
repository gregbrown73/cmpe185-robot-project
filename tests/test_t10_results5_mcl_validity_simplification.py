"""Regression for results(5) near-wall MCL cloud destruction."""
from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import Particle, StudentLocalizer  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402


class Results5MclValiditySimplificationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")

    def test_config_separates_localization_clearance_from_planner_clearance(self):
        config = json.loads((ROOT / "config" / "project_config.json").read_text())
        loc = config["localization"]
        self.assertEqual(loc["validity_inflation_radius_m"], 0.0)
        self.assertLessEqual(loc["validity_robot_radius_m"], 0.01)
        self.assertGreaterEqual(loc["lost_measurement_updates"], 20)
        self.assertGreater(self.grid.inflation_radius_m, loc["validity_inflation_radius_m"])

    def test_saved_center_corridor_pose_survives_tiny_motion(self):
        # results(5) nominal/blocked runs were accurate here, but the full
        # 3.7 cm body footprint grazed the coarse 10 cm wall cell and all 200
        # particles were rejected.  MCL validity is now intentionally much
        # less conservative than navigation collision checking.
        loc = StudentLocalizer(
            (-3.2, -2.2, 0.0), particle_count=20, random_seed=1,
            robot_radius_m=0.01, inflation_radius_m=0.0,
        )
        loc.particles = [
            Particle(-1.416613, 0.466919, -0.079014, 1.0 / 20.0)
            for _ in range(20)
        ]
        loc._state = "TRACKING"
        valid = loc._propagate_valid_particles((0.00114, 0.0), self.grid)
        self.assertEqual(valid, 20)
        self.assertEqual(loc._wall_rejected_particles_step, 0)
        self.assertEqual(loc._tracking_boundary_hold_count, 0)

    def test_navigation_body_clearance_is_still_stricter(self):
        x, y = -1.416613, 0.466919
        theta = -0.079014
        distance = 0.00114
        end_x = x + distance * __import__("math").cos(theta)
        end_y = y + distance * __import__("math").sin(theta)
        self.assertTrue(self.grid.footprint_path_clear(x, y, end_x, end_y, 0.01))
        self.assertFalse(self.grid.footprint_path_clear(x, y, end_x, end_y, 0.037))


if __name__ == "__main__":
    unittest.main()
