"""Max physical wheel-speed configuration and console rate-limit regressions."""
from __future__ import annotations

import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from console_output import ConsoleRateLimiter
from navigation import WaypointFollower, unicycle_to_wheels
from odometry import Pose2D


class MaxSpeedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads((ROOT / 'config' / 'project_config.json').read_text())

    def test_both_navigation_modes_use_configured_physical_wheel_ceiling(self):
        robot = self.cfg['robot']
        maximum = robot['wheel_radius_m'] * robot['max_wheel_speed_rad_s']
        self.assertAlmostEqual(robot['cruise_speed_m_s'], maximum, places=6)
        self.assertAlmostEqual(self.cfg['mapping']['slam_max_speed_m_s'], maximum, places=6)
        self.assertAlmostEqual(maximum, 0.1256)

    def test_full_straight_cruise_reaches_max_wheel_speed(self):
        rc = self.cfg['robot']
        cc = self.cfg['controller']
        follower = WaypointFollower(
            rc['cruise_speed_m_s'], cc['waypoint_slowdown_distance_m'],
            cc['minimum_drive_speed_m_s'], cc['rotate_enter_heading_error_rad'],
            cc['rotate_exit_heading_error_rad'], cc['heading_gain'],
            cc['maximum_angular_speed_rad_s'],
        )
        v, w = follower.command(Pose2D(0., 0., 0.), (3., 0.))
        self.assertAlmostEqual(v, rc['cruise_speed_m_s'])
        self.assertAlmostEqual(w, 0.)
        left, right = unicycle_to_wheels(
            v, w, rc['wheel_radius_m'], rc['effective_track_width_m'],
            rc['max_wheel_speed_rad_s'])
        self.assertAlmostEqual(left, rc['max_wheel_speed_rad_s'])
        self.assertAlmostEqual(right, rc['max_wheel_speed_rad_s'])

    def test_acceleration_allows_stopping_before_emergency_threshold_in_simple_model(self):
        rc = self.cfg['robot']
        cc = self.cfg['controller']
        v = rc['cruise_speed_m_s']
        decel = rc['motor_acceleration_rad_s2'] * rc['wheel_radius_m']
        stopping_distance = v * v / (2. * decel)
        # Allow two 32ms controller steps of reaction margin.
        self.assertLess(stopping_distance + 2 * .032 * v,
                        cc['emergency_stop_distance_m'])


class ConsoleRateLimitTests(unittest.TestCase):
    def test_repeated_plan_is_throttled_but_kept_periodically(self):
        limiter = ConsoleRateLimiter()
        key = ('B', 'BLOCKED')
        self.assertTrue(limiter.should_print(key, 1., 20.))
        self.assertFalse(limiter.should_print(key, 7., 20.))
        self.assertFalse(limiter.should_print(key, 20.9, 20.))
        self.assertTrue(limiter.should_print(key, 21., 20.))

    def test_different_goal_or_reason_is_immediate(self):
        limiter = ConsoleRateLimiter()
        self.assertTrue(limiter.should_print(('A','BLOCKED'), 10.))
        self.assertTrue(limiter.should_print(('A','POSE_RECOVERED'), 10.))
        self.assertTrue(limiter.should_print(('B','BLOCKED'), 10.))

    def test_time_reset_allows_first_status_of_new_run(self):
        limiter = ConsoleRateLimiter()
        self.assertTrue(limiter.should_print('route', 300.))
        self.assertFalse(limiter.should_print('route', 310.))
        self.assertTrue(limiter.should_print('route', 0.))

    def test_invalid_time_rejected(self):
        with self.assertRaises(ValueError):
            ConsoleRateLimiter().should_print('route', math.nan)


if __name__ == '__main__':
    unittest.main()
