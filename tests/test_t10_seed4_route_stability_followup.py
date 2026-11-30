"""Regression checks for the seed-3/4 blocked-route feedback loop.

Route invalidation and motor stopping remain immediate. A* is paced *after*
invalidating a blocked route so volatile LiDAR cells cannot cause one plan
per sensor frame. No Supervisor information reaches controller planning.
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))
from route_manager import (BlockedRouteRetryPacer, RouteManager, BLOCKED,
                           GOAL_CHANGED, LOCALIZATION_RECOVERED, PATH_INVALID)
from cautious_navigation import occlusion_adjusted_lidar_score
from odometry import Pose2D


class BlockedRoutePacerTests(unittest.TestCase):
    def test_first_plan_and_genuine_new_goals_remain_immediate(self):
        pacer = BlockedRouteRetryPacer(interval_s=.75)
        self.assertTrue(pacer.ready(0., BLOCKED))
        pacer.note_attempt(4.)
        self.assertTrue(pacer.ready(4.01, GOAL_CHANGED))
        self.assertTrue(pacer.ready(4.01, LOCALIZATION_RECOVERED))
        self.assertTrue(pacer.ready(4.01, PATH_INVALID))
        self.assertFalse(pacer.ready(4.10, BLOCKED))

    def test_repeated_sensor_versions_do_not_starve_retry(self):
        pacer = BlockedRouteRetryPacer(interval_s=.75)
        pacer.note_attempt(1.)
        for i in range(2, 74):
            self.assertFalse(pacer.ready(1. + i*.01, BLOCKED))
        self.assertTrue(pacer.ready(1.76, BLOCKED))
        pacer.note_attempt(1.76)
        self.assertFalse(pacer.ready(1.80, BLOCKED))
        self.assertTrue(pacer.ready(2.52, BLOCKED))

    def test_invalid_route_is_removed_immediately_during_wait(self):
        mgr = RouteManager([{'name': 'A', 'position': [1., 1.]}])
        mgr.install_route([(0., 0.), (1., 1.)])
        mgr.request_replan(BLOCKED)
        pacer = BlockedRouteRetryPacer(interval_s=.75)
        pacer.note_attempt(5.)
        self.assertFalse(pacer.ready(5.1, mgr.replan_reason))
        self.assertIsNone(mgr.current_target())
        self.assertEqual(mgr.route, [])
        self.assertTrue(mgr.needs_plan())
        self.assertTrue(pacer.ready(5.8, mgr.replan_reason))

    def test_rejects_unbounded_or_negative_retry_intervals(self):
        for interval in (-1, 5.1):
            with self.assertRaises(ValueError):
                BlockedRouteRetryPacer(interval_s=interval)


class OcclusionStabilityTests(unittest.TestCase):
    class StubLocalizer:
        def _select_scan_points(self, scan):
            return scan
        def _particle_measurement(self, particle, scan, grid):
            return len(scan) / 20., 0.

    def test_confirmed_surface_small_endpoint_jitter_is_masked(self):
        # At least two endpoints must be excluded. Remaining clear rays must
        # still constitute a substantial share of the available measurements.
        scan = [(1., y*.7) for y in range(20)]
        markers = [(1.26, y*.7) for y in range(5)]
        score = occlusion_adjusted_lidar_score(
            self.StubLocalizer(), Pose2D(0., 0., 0.), scan, None, markers,
        )
        self.assertIsNotNone(score)
        self.assertAlmostEqual(score, 15/20)

    def test_no_confirmed_obstacle_cannot_raise_scan_score(self):
        self.assertIsNone(occlusion_adjusted_lidar_score(
            self.StubLocalizer(), Pose2D(0., 0., 0.),
            [(1., i*.2) for i in range(20)], None, []))

    def test_t10_controller_stops_while_route_retry_is_pending(self):
        source = (ROOT / 'controllers' / 'project_starter' /
                  'project_starter.py').read_text()
        self.assertIn('blocked_route_retry.ready(now_s, route_manager.replan_reason)', source)
        self.assertIn('waiting_for_blocked_route_retry', source)
        # Only the ordinary zero-velocity, no-route safety branch is used.
        self.assertIn('elif astar_enabled and not route:', source)


if __name__ == '__main__':
    unittest.main()
