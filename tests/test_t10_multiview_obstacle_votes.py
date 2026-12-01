"""Optional multiview obstacle confirmation and the controlled rollback.

A repeated wall echo at one uncertain heading must not invalidate A*.
The original T7 detector remains unchanged and full SLAM is independent.
"""
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from temporary_obstacles import TemporaryObstacleLayer


class ProvisionalMultiviewTests(unittest.TestCase):
    @staticmethod
    def grid():
        return OccupancyGrid([[0] * 70 for _ in range(30)], .10, 0., 0.)

    def layer(self):
        return TemporaryObstacleLayer(
            confirmation_count=3, ttl_s=1.5,
            independent_vote_interval_s=.20,
            independent_vote_translation_m=.035,
            maximum_observation_range_m=1.60,
        )

    def test_same_viewpoint_repeated_does_not_confirm_ghost_wall(self):
        layer = self.layer()
        grid = self.grid()
        pose = Pose2D(.6, 1., 0.)
        for frame in range(50):
            layer.observe([(1.0, 0.0)], pose, grid, .1 * frame)
        self.assertEqual(layer.active_count(5.0), 0)

    def test_same_world_object_confirmed_from_three_translated_views(self):
        layer = self.layer()
        grid = self.grid()
        # All three scans see the same fixed surface at (1.60, 1.00).
        for t, px in ((0., .6), (.25, .64), (.50, .68)):
            layer.observe([(1.60 - px, 0.)], Pose2D(px, 1., 0.), grid, t)
        self.assertGreater(layer.active_count(.50), 0)

    def test_estimator_pose_drift_without_encoder_motion_cannot_confirm(self):
        layer = self.layer()
        grid = self.grid()
        odometry = Pose2D(.6, 1., 0.)
        for t, estimated_x in ((0., .6), (.25, .64), (.5, .68)):
            # Estimated projection always lands on the same hypothetical
            # obstacle, but physical odometry reports no translation.
            layer.observe([(1.60 - estimated_x, 0.)],
                          Pose2D(estimated_x, 1., 0.), grid, t,
                          motion_pose=odometry)
        self.assertEqual(layer.active_count(.5), 0)

    def test_cannot_vote_at_each_simulation_step(self):
        layer = self.layer()
        grid = self.grid()
        for t, x in ((0., .60), (.032, .64), (.064, .68)):
            layer.observe([(1.60-x, 0.)], Pose2D(x, 1., 0.), grid, t)
        self.assertEqual(layer.active_count(.064), 0)

    def test_distant_returns_ignored_only_for_provisional_layer(self):
        grid = self.grid()
        conservative = self.layer()
        ordinary = TemporaryObstacleLayer(confirmation_count=3, ttl_s=5.)
        pose = Pose2D(.5, 1., 0.)
        for t in (0., .1, .2):
            conservative.observe([(2.3, 0.)], pose, grid, t)
            ordinary.observe([(2.3, 0.)], pose, grid, t)
        self.assertEqual(conservative.active_count(.2), 0)
        self.assertGreater(ordinary.active_count(.2), 0)

    def test_controller_explicitly_restores_consecutive_scan_votes(self):
        # The class still supports independent-view voting, as exercised in
        # the other tests. Production cautious mode has deliberately rolled
        # that experimental restriction back because it prevented a robot
        # stopped near the red blocker from confirming the stationary box.
        config = json.loads((ROOT / 'config/project_config.json').read_text())
        control = config['controller']
        self.assertEqual(control['provisional_obstacle_vote_translation_m'], 0.)
        self.assertEqual(control['provisional_obstacle_vote_interval_s'], 0.)
        self.assertLess(control['provisional_obstacle_max_range_m'], 4.)
        source = (ROOT / 'controllers/project_starter/project_starter.py').read_text()
        self.assertIn('independent_vote_translation_m=0.0', source)
        self.assertIn('independent_vote_interval_s=0.0', source)
        self.assertIn('provisional_obstacle_max_range_m', source)


if __name__ == '__main__':
    unittest.main()
