"""Reject globally mirrored poses that imply nonexistent static cargo hits.

No Supervisor ground truth enters the localizer. Synthetic poses are used
only as test fixtures to validate static-map/LiDAR consistency.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from localization import StudentLocalizer, Particle, RecoveryHypothesis  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402


class CrateFreeRayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map.yaml')

    @staticmethod
    def synthetic_scan(grid, pose, rays=360):
        x, y, theta = pose
        points = []
        for i in range(rays):
            a = -math.pi + 2 * math.pi * i / rays
            world_angle = theta + a
            d = 0.05
            while d < 4.0:
                if grid.world_occupied(x+d*math.cos(world_angle), y+d*math.sin(world_angle)):
                    break
                d += 0.05
            if d < 3.96:
                points.append((d*math.cos(a), d*math.sin(a)))
        return points

    def test_static_crate_is_on_mcl_map(self):
        self.assertTrue(self.grid.world_occupied(-1.65, 2.375))
        self.assertTrue(self.grid.world_occupied(3.225, 0.25))

    def test_free_ray_penalizes_missing_crate_in_mirrored_room(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200, maximum_lidar_beams=40)
        loc.initialize(self.grid)
        loc._ensure_distance_field(self.grid)
        actual = (2.0, 1.65, -0.9)
        mirror = (-2.0, 1.65, -0.9)
        scan = loc._select_scan_points(self.synthetic_scan(self.grid, actual))
        # Old endpoint-only likelihood cannot distinguish these two positions.
        endpoint_true = loc._particle_measurement_score(Particle(*actual, 1), scan, self.grid)
        endpoint_wrong = loc._particle_measurement_score(Particle(*mirror, 1), scan, self.grid)
        self.assertAlmostEqual(endpoint_true, endpoint_wrong, delta=0.001)
        true_score, _ = loc._recovery_measurement(Particle(*actual, 1), scan, self.grid)
        wrong_score, _ = loc._recovery_measurement(Particle(*mirror, 1), scan, self.grid)
        self.assertGreater(true_score - wrong_score, 0.045)

    def test_global_search_keeps_correct_room_after_heading_refinement(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200, maximum_lidar_beams=40)
        loc.initialize(self.grid)
        loc._ensure_distance_field(self.grid)
        actual = (2.0, 1.65, -0.9)
        scan = loc._select_scan_points(self.synthetic_scan(self.grid, actual))
        free_grid, free_cells = loc._free_space_grid(self.grid)
        candidates = loc._scan_match_candidates(self.grid, free_grid, free_cells, scan)
        correct = [(score, p) for score, p in candidates
                   if math.hypot(p.x - actual[0], p.y - actual[1]) < 0.15]
        misleading_crate_room = [(score, p) for score, p in candidates
                                 if math.hypot(p.x + 2.0, p.y - 1.65) < 0.15]
        self.assertTrue(correct)
        self.assertTrue(misleading_crate_room)
        self.assertGreater(max(score for score, _ in correct),
                           max(score for score, _ in misleading_crate_room) + 0.04)

    def test_initial_unknown_start_requires_spatial_evidence(self):
        loc = StudentLocalizer((-3.2, -2.2, 0), particle_count=100)
        loc._initialization_mode = 'global_free_space'
        loc._recovery_translation_m = 0.22
        loc._recovery_observation_count = 6
        loc._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(2.0, 1.65, 0.0), math.log(.95), .96),
            RecoveryHypothesis(Pose2D(-2.0, 1.65, 0.0), math.log(.05), .80),
        ]
        probabilities = loc._recovery_probabilities()
        self.assertNotEqual(loc._classify_recovery(probabilities), 'resolved')
        loc._recovery_translation_m = 0.70
        loc._recovery_observation_count = 17
        self.assertEqual(loc._classify_recovery(probabilities), 'resolved')

    def test_nominal_mcl_endpoint_scoring_unchanged(self):
        loc = StudentLocalizer((-3.2, -2.2, 0.0), particle_count=200, maximum_lidar_beams=40)
        loc.initialize(self.grid)
        loc._ensure_distance_field(self.grid)
        p = Particle(2.0, 1.65, -0.9, 1.0)
        scan = loc._select_scan_points(self.synthetic_scan(self.grid, (p.x,p.y,p.theta)))
        self.assertAlmostEqual(loc._particle_measurement_score(p, scan, self.grid), 1.0)

if __name__ == '__main__':
    unittest.main()
