"""Webots seed-1 uncertain-start route-exhaustion handoff regression.

Uses controller-generated MCL readings, never Supervisor ground truth.
"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from cautious_navigation import ExhaustedRouteGoalHandoff
from route_manager import RouteManager
from odometry import Pose2D


def evidence(**overrides):
    recorded = dict(
        recovery_initial_global_start=True,
        recovery_active=True, recovery_evidence_ready=True,
        recovery_translation_m=7.832102, recovery_observation_count=218,
        measurement_score=0.890102318, top_hypothesis_probability=1.0,
        dominant_particle_fraction=1.0,
        dominant_position_spread_m=0.104475,
        dominant_heading_spread_rad=0.113314,
    )
    recorded.update(overrides)
    return recorded


def manager():
    return RouteManager([(-3.2, 2.2), (1.3, 2.2),
                         (3.2, -2.2), (-3.2, -2.2)], goal_tolerance=0.10)


class ExhaustedRouteGoalHandoffTests(unittest.TestCase):
    def run_step(self, monitor, mgr, pose, t, **kw):
        params = dict(now_s=t, mcl_state='LOCALIZING', cautious_active=True,
                      initialization_mode='global_free_space',
                      diagnostics=evidence(), number_of_goals=4)
        params.update(kw)
        return monitor.update(mgr, pose, **params)

    def test_uploaded_trace_handoff_after_two_seconds_with_pose_near_A(self):
        mgr = manager()
        mgr.install_route([(-3.182891, 2.132016)])
        pose = Pose2D(-3.182891, 2.132016, 1.850892)
        mgr.advance_route(pose)
        self.assertEqual(mgr.route_index, mgr.route_count)
        mon = ExhaustedRouteGoalHandoff(hold_s=2.0)
        self.assertFalse(self.run_step(mon, mgr, pose, 263.136))
        self.assertFalse(self.run_step(mon, mgr, pose, 264.6))
        self.assertTrue(self.run_step(mon, mgr, pose, 265.168))
        self.assertEqual(mgr.active_goal_index, 1)
        self.assertEqual(mgr.current_goal(), (1.3, 2.2))
        self.assertEqual(mgr.replan_reason, 'GOAL_CHANGED')
        self.assertFalse(self.run_step(mon, mgr, pose, 267.0))

    def test_never_for_nominal_kidnap_or_final_home(self):
        pose = Pose2D(-3.182891, 2.132016, 0.0)
        for changed in (
            {'initialization_mode': 'nominal'},
            {'mcl_state': 'LOST'},
            {'cautious_active': False},
            {'diagnostics': evidence(recovery_initial_global_start=False)},
            {'diagnostics': evidence(measurement_score=0.4)},
        ):
            with self.subTest(changed=changed):
                mgr = manager()
                mon = ExhaustedRouteGoalHandoff(hold_s=1.0)
                self.assertFalse(self.run_step(mon, mgr, pose, 12, **changed))
                self.assertFalse(self.run_step(mon, mgr, pose, 20, **changed))
                self.assertEqual(mgr.active_goal_index, 0)
        mgr = manager()
        mgr.active_goal_index = 3
        home = Pose2D(-3.2, -2.2, 0.0)
        mon = ExhaustedRouteGoalHandoff(hold_s=0.0)
        self.assertFalse(self.run_step(mon, mgr, home, 12))
        self.assertFalse(self.run_step(mon, mgr, home, 13))
        self.assertEqual(mgr.active_goal_index, 3)

    def test_arrival_must_be_continuous_and_inside_own_goal_radius(self):
        mgr = manager()
        mon = ExhaustedRouteGoalHandoff(hold_s=2.0)
        near = Pose2D(-3.18, 2.13, 0.0)
        far = Pose2D(-3.01, 2.2, 0.0)
        self.assertFalse(self.run_step(mon, mgr, near, 10))
        self.assertFalse(self.run_step(mon, mgr, far, 11))
        self.assertFalse(self.run_step(mon, mgr, near, 12))
        self.assertFalse(self.run_step(mon, mgr, near, 13))
        self.assertTrue(self.run_step(mon, mgr, near, 14))

    def test_source_handoff_is_in_real_route_waiting_branch(self):
        source = (ROOT / 'controllers' / 'project_starter' / 'project_starter.py').read_text()
        start = source.index('elif active_waypoint >= len(route):')
        end = source.index('else:\n            linear_speed, angular_speed = follower.command(', start)
        branch = source[start:end]
        self.assertIn('exhausted_goal_handoff.update(', branch)
        self.assertIn('mission_goal_index = route_manager.active_goal_index', branch)
        self.assertIn('logger.log_event(robot.getTime(), "GOAL_REACHED"', branch)
        self.assertIn('initialization_mode=initialization_mode', branch)


if __name__ == '__main__':
    unittest.main()
