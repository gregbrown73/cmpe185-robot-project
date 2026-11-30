"""Offline test assertions for Task 6/7 Webots scenario reporting.

The scenarios themselves run only when Webots is launched by the user.
"""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from run_task67_scenarios import summarize_task67


def student_row(**values):
    return {
        "scenario_name": "mission",
        "experiment_method": "full_student_method",
        "mcl_state": "TRACKING",
        "event": "",
        "temporary_obstacle_count": "0",
        "avoidance_state": "inactive",
        **values,
    }


def eval_row(**values):
    return {
        "time_s": "400", "goals_reached_ground_truth": "4",
        "collision_episodes": "0", "mission_complete_reported": "1",
        "auto_blocker_state": "parked", **values,
    }


def checkmap(rows):
    return {row["check"]: row["pass"] == "true" for row in rows}


class Task67ReportTests(unittest.TestCase):
    def test_complete_unobstructed_mission_passes(self):
        actual = checkmap(summarize_task67("mission", [eval_row()],
                                          [student_row()], ""))
        self.assertTrue(all(actual.values()), actual)

    def test_mission_with_no_goals_fails_even_if_localization_tracks(self):
        actual = checkmap(summarize_task67("mission", [eval_row(goals_reached_ground_truth="0")],
                                          [student_row()], ""))
        self.assertFalse(actual["ground_truth_progress"])
        self.assertFalse(actual["four_goal_mission"])

    def test_obstacle_detected_with_replan_and_goal_progress(self):
        evaluation = [eval_row(time_s="25", auto_blocker_state="placed"),
                      eval_row(time_s="200", goals_reached_ground_truth="2")]
        students = [student_row(scenario_name="obstacle", temporary_obstacle_count="1"),
                    student_row(scenario_name="obstacle", event="REPLAN_REQUEST",
                                event_details="BLOCKED", avoidance_state="blocked")]
        console = "[TASK67-AUTO] blocker PLACED\n[TASK67-AUTO] blocker RELEASED"
        actual = checkmap(summarize_task67("obstacle", evaluation, students, console))
        self.assertTrue(all(actual.values()), actual)

    def test_obstacle_no_detection_no_motion_response_is_not_marked_pass(self):
        evaluation = [eval_row(time_s="25", auto_blocker_state="placed"),
                      eval_row(time_s="200", goals_reached_ground_truth="2")]
        students = [student_row(scenario_name="obstacle", event="REPLAN_REQUEST",
                                event_details="initial_plan")]
        console = "[TASK67-AUTO] blocker PLACED\n[TASK67-AUTO] blocker RELEASED"
        actual = checkmap(summarize_task67("obstacle", evaluation, students, console))
        self.assertFalse(actual["temporary_obstacle_detection"])
        self.assertFalse(actual["obstacle_response"])

    def test_collision_fails_scenario_even_when_mission_completes(self):
        actual = checkmap(summarize_task67("mission",
                       [eval_row(collision_episodes="1")], [student_row()], ""))
        self.assertFalse(actual["collision_free"])

    def test_automated_blocker_intersects_the_initial_020_m_route(self):
        # This test fixture is intentionally map-specific, unlike the robot's
        # map-independent T5 recovery and T6/T7 planners.
        from occupancy_grid import OccupancyGrid
        from planning import SUCCESS, plan_world_path
        from temporary_obstacles import TemporaryObstacleLayer
        grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")
        start, goal = (-3.2, -2.2), (-3.2, 2.2)
        route, status = plan_world_path(grid.inflated(.2), start, goal)
        self.assertEqual(status, SUCCESS)
        target = (-2.35, 0.0)
        def segment_distance(pt, a, b):
            dx, dy = b[0] - a[0], b[1] - a[1]
            frac = max(0, min(1,
                ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy)
                / max(1e-12, dx*dx + dy*dy)))
            return math.hypot(pt[0] - (a[0] + frac*dx),
                              pt[1] - (a[1] + frac*dy))
        self.assertLess(min(segment_distance(target, a, b)
                            for a, b in zip(route, route[1:])), 0.10)
        blocker = TemporaryObstacleLayer(confirmation_count=1, ttl_s=100)
        blocker._active[grid.world_to_cell(*target)] = 100.0
        alternate, status = plan_world_path(
            blocker.build_planning_grid(grid, .20, 0.0, start_xy=start), start, goal
        )
        self.assertEqual(status, SUCCESS, "0.20 m must not be silently relaxed")
        self.assertTrue(alternate)

    def test_missing_logs_fail_closed(self):
        self.assertFalse(checkmap(summarize_task67("mission", [], [], ""))["logs_present"])


if __name__ == "__main__":
    unittest.main()
