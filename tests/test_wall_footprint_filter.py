"""T5: keep the robot's full circular body out of map walls."""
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


class WallFootprintTests(unittest.TestCase):
    @staticmethod
    def map():
        cells = [[0 for _ in range(6)] for _ in range(6)]
        cells[2][3] = 100  # square x=[3,4], y=[3,4]
        return OccupancyGrid(cells, 1.0, 0.0, 0.0)

    def new_localizer(self, count=10):
        localizer = StudentLocalizer(
            (1.5, 1.5, 0.0), particle_count=count,
            inflation_radius_m=0.0, robot_radius_m=0.1,
            motion_distance_noise_fraction=0.0,
            motion_heading_noise_fraction=0.0,
        )
        localizer.initialize(self.map())
        return localizer

    def test_near_wall_is_valid_but_body_overlap_is_not(self):
        grid = self.map()
        self.assertFalse(grid.world_occupied(2.95, 3.5))
        self.assertFalse(grid.footprint_clear(2.95, 3.5, 0.10))
        self.assertTrue(grid.footprint_clear(2.85, 3.5, 0.10))
        self.assertFalse(grid.footprint_clear(3.5, 3.5, 0.10))
        self.assertFalse(grid.footprint_clear(-0.01, 1.5, 0.10))
        self.assertTrue(grid.footprint_clear(2.90, 3.5, 0.10))
        with self.assertRaises(ValueError):
            grid.footprint_clear(0.5, 0.5, -0.10)

    def test_corner_intersection_is_checked_by_disk_geometry(self):
        grid = self.map()
        self.assertFalse(grid.footprint_clear(2.95, 2.95, 0.10))
        self.assertTrue(grid.footprint_clear(2.90, 2.90, 0.10))

    def test_motion_path_cannot_tunnel_through_wall(self):
        grid = self.map()
        self.assertTrue(grid.footprint_clear(2.5, 3.5, 0.10))
        self.assertTrue(grid.footprint_clear(4.5, 3.5, 0.10))
        self.assertFalse(grid.footprint_path_clear(2.5, 3.5, 4.5, 3.5, 0.10))
        self.assertTrue(grid.footprint_path_clear(1.5, 1.5, 2.5, 1.5, 0.10))

    def test_initial_samples_are_body_clear(self):
        grid = self.map()
        localizer = self.new_localizer(count=100)
        self.assertTrue(all(grid.footprint_clear(p.x, p.y, 0.10)
                            for p in localizer.particles))

    def test_particle_motion_rejects_wall_crossing_without_fake_translation(self):
        grid = self.map()
        localizer = self.new_localizer(count=2)
        localizer.particles = [
            Particle(2.8, 3.5, 0.0, 0.5),
            Particle(1.2, 1.5, 0.0, 0.5),
        ]
        valid = localizer._propagate_valid_particles((0.3, 0.0), grid)
        self.assertEqual(valid, 1)
        self.assertEqual(localizer._wall_rejected_particles_step, 1)
        self.assertAlmostEqual(localizer.particles[0].x, 2.8)
        self.assertEqual(localizer.particles[0].weight, 0.0)
        self.assertAlmostEqual(localizer.particles[1].x, 1.5)
        self.assertTrue(all(grid.footprint_clear(p.x, p.y, 0.10)
                            for p in localizer.particles))

    def test_recovery_eliminates_wall_mode_before_next_translated_view(self):
        grid = self.map()
        localizer = self.new_localizer()
        localizer._recovery_active = True
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(2.95, 3.5, 0.0), math.log(0.5), 0.9),
            RecoveryHypothesis(Pose2D(1.5, 1.5, 0.0), math.log(0.5), 0.9),
        ]
        status = localizer._update_recovery_hypotheses(
            (0.0, 0.0), [(0.5, 0.0)], grid,
        )
        self.assertEqual(status, "searching")
        self.assertEqual(len(localizer._recovery_hypotheses), 1)
        self.assertEqual(localizer._wall_rejected_modes_step, 1)
        self.assertTrue(all(grid.footprint_clear(p.x, p.y, 0.10)
                            for p in localizer.particles))
        self.assertEqual(localizer.get_state(), "LOCALIZING")

    def test_all_invalid_particle_trajectories_restart_global_search(self):
        grid = self.map()
        localizer = self.new_localizer(count=3)
        localizer.particles = [Particle(2.8, 3.5, 0.0, 1/3) for _ in range(3)]
        localizer._state = "TRACKING"
        localizer.update(Pose2D(2.8, 3.5, 0.0), (0.5, 0.0), [(1, 0)], grid)
        self.assertEqual(localizer.get_state(), "LOST")
        self.assertTrue(localizer.get_debug_diagnostics()["recovery_active"])
        self.assertEqual(localizer.get_debug_diagnostics()["wall_rejected_particles_step"], 3)
        self.assertTrue(all(grid.footprint_clear(p.x, p.y, 0.10)
                            for p in localizer.particles))


if __name__ == "__main__":
    unittest.main()
