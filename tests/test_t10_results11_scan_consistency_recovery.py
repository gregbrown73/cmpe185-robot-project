"""Regressions from the full seed-1 Task10 suite on 2026-12-01.

These tests use only robot-side MCL diagnostics/map hypotheses. Supervisor truth
was used offline to diagnose the failures, never as an input to the controller.
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from active_exploration import ActiveExplorationPlanner  # noqa: E402
from cautious_navigation import advance_intermediate_goal_if_ready  # noqa: E402
from localization import StudentLocalizer  # noqa: E402
from odometry import Pose2D  # noqa: E402
from route_manager import RouteManager  # noqa: E402


class _OpenGrid:
    resolution = 0.10
    origin_x = -5.0
    origin_y = -5.0
    width = 100
    height = 100

    def world_to_cell(self, x, y):
        return int((5.0-y)/0.1), int((x+5.0)/0.1)

    def occupied(self, row, col):
        return False

    def world_occupied(self, x, y):
        return False


class _OneAliasBlockedGrid(_OpenGrid):
    """Only the tiny-probability alias starts inside an occupied cell."""
    def occupied(self, row, col):
        # alias around (4,4); plausible modes are around origin
        x = self.origin_x + col * self.resolution
        y = self.origin_y + (self.height - 1 - row) * self.resolution
        return x > 3.5 and y > 3.5

    def world_occupied(self, x, y):
        return x > 3.5 and y > 3.5


class Results11ScanConsistencyRecoveryTests(unittest.TestCase):
    def test_dynamic_obstacle_does_not_hide_severe_kidnap_mismatch(self):
        loc = StudentLocalizer(
            (-3.2, -2.2, 0.0), particle_count=200,
            lost_measurement_updates=20,
            dynamic_obstacle_severe_mismatch_threshold=0.50,
        )
        loc._measurement_score = 0.35
        for _ in range(20):
            loc._update_loss_detection(dynamic_obstacle_active=True)
        self.assertEqual(loc._bad_measurement_count, 20)

    def test_dynamic_obstacle_still_explains_moderate_static_map_mismatch(self):
        loc = StudentLocalizer(
            (-3.2, -2.2, 0.0), particle_count=200,
            lost_measurement_updates=20,
            dynamic_obstacle_severe_mismatch_threshold=0.50,
        )
        loc._measurement_score = 0.60
        for _ in range(40):
            loc._update_loss_detection(dynamic_obstacle_active=True)
        self.assertEqual(loc._bad_measurement_count, 0)

    def test_tracking_goal_handoff_rejects_poor_map_alignment(self):
        mgr = RouteManager([(0.0, 0.0), (1.0, 0.0)], goal_tolerance=0.10)
        pose = Pose2D(0.02, 0.0, 0.0)
        self.assertFalse(advance_intermediate_goal_if_ready(
            mgr, pose, localization_ready=True,
            mcl_state="TRACKING", cautious_active=False,
            initialization_mode="global_free_space",
            diagnostics={"measurement_score": 0.45}, number_of_goals=2,
        ))
        self.assertEqual(mgr.active_goal_index, 0)
        self.assertTrue(advance_intermediate_goal_if_ready(
            mgr, pose, localization_ready=True,
            mcl_state="TRACKING", cautious_active=False,
            initialization_mode="global_free_space",
            diagnostics={"measurement_score": 0.95}, number_of_goals=2,
        ))

    def test_active_exploration_ignores_near_zero_alias_for_static_safety(self):
        planner = ActiveExplorationPlanner(
            distance_m=0.12, minimum_gain=0.0,
            minimum_hypothesis_probability=0.02,
        )
        # Two plausible modes remain safe. The 0.1% alias lies in an occupied
        # area and must not veto every physical translation.
        hypotheses = [
            (0.60, Pose2D(0.0, 0.0, 0.0)),
            (0.399, Pose2D(0.2, 0.0, 0.0)),
            (0.001, Pose2D(4.0, 4.0, 0.0)),
        ]
        action = planner.choose(
            hypotheses, _OpenGrid(), safety_grid=_OneAliasBlockedGrid()
        )
        self.assertIsNotNone(action)


if __name__ == "__main__":
    unittest.main()
