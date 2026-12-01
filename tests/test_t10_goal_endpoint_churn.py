"""Regressions for path endpoint exhaustion and premature replan churn."""
import unittest

from controllers.project_starter.route_manager import RouteManager, FOLLOW, REPLAN


class GoalEndpointToleranceTests(unittest.TestCase):
    def test_tight_cautious_goal_does_not_exhaust_route_early(self):
        manager = RouteManager([{'name': 'A', 'position': (1.0, 0.0)},
                                {'name': 'B', 'position': (2.0, 0.0)}],
                               route_point_tolerance=.075, goal_tolerance=.06)
        manager.advance_route((.85, 0.0))
        manager.install_route([(1.0, 0.0)])
        self.assertFalse(manager.advance_route((.936, 0.0)))
        self.assertEqual(manager.state, FOLLOW)
        self.assertEqual(manager.current_target(), (1.0, 0.0))
        self.assertFalse(manager.advance_goal((.936, 0.0)))
        self.assertTrue(manager.advance_route((.945, 0.0)))
        self.assertTrue(manager.advance_goal((.945, 0.0)))
        self.assertEqual(manager.active_goal_index, 1)

    def test_intermediate_waypoints_keep_normal_tolerance(self):
        manager = RouteManager([{'name': 'A', 'position': (1.0, 0.0)},
                                {'name': 'B', 'position': (2.0, 0.0)}],
                               route_point_tolerance=.075, goal_tolerance=.06)
        manager.advance_route((0.0, 0.0))
        manager.install_route([(.5, 0.0), (1., 0.0)])
        self.assertTrue(manager.advance_route((.43, 0.0)))
        self.assertEqual(manager.current_target(), (1.0, 0.0))

    def test_non_goal_endpoint_original_replan_behavior_preserved(self):
        manager = RouteManager([{'name': 'A', 'position': (1.0, 0.0)}],
                               route_point_tolerance=.075, goal_tolerance=.06)
        manager.advance_route((0.0, 0.0))
        manager.install_route([(.5, 0.0)])
        self.assertTrue(manager.advance_route((.48, 0.0)))
        self.assertEqual(manager.state, REPLAN)


if __name__ == '__main__':
    unittest.main()
