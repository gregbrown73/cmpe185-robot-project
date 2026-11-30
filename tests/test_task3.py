# Tests for Person 2 Task 3 diagnostics and experiment tooling.
# Run with: python -m unittest tests.test_task3 -v

from __future__ import annotations

import ast
import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "tools"))

from analyze_run import read_rows, summarize, summarize_with_session_diagnostics  # noqa: E402
from check_run_health import evaluate  # noqa: E402
from controllers.project_starter.experiment_logging import (  # noqa: E402
    COMMON_FIELDS,
    EVENT_NAMES,
    StudentRunLogger,
)


class Task3Tests(unittest.TestCase):
    def test_student_health_profile_does_not_require_23_waypoints(self) -> None:
        # Student routes may contain any number of generated waypoints.
        rows = [
            {
                "time": str(time_s),
                "mission_complete": "1",
                "goals_reached": "4",
                "home_error_m": "0.05",
                "avoidance_state": "clear",
            }
            for time_s in (0, 20, 40, 60)
        ]
        passed, issues, metrics = evaluate(
            rows,
            minimum_duration_s=45.0,
            require_complete=True,
            profile="student",
        )
        self.assertTrue(passed, issues)
        self.assertEqual(metrics["profile"], "student")

    def test_logger_writes_required_fields_and_events(self) -> None:
        # Verify the CSV schema, event row, and reproducibility manifest.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "student.csv"
            with StudentRunLogger(
                path,
                experiment_method="astar",
                scenario_name="nominal",
                trial_number=2,
                random_seed=185,
                configuration={"mode": "student"},
            ) as logger:
                logger.write(1.0, {"active_goal": "A", "route_count": 5})
                logger.log_event(2.0, "GOAL_REACHED", details="A")

            manifest = json.loads(path.with_suffix(".manifest.json").read_text(encoding="utf-8"))
            self.assertEqual(manifest["scenario_name"], "nominal")
            self.assertEqual(manifest["trial_number"], 2)

            with path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertTrue(set(COMMON_FIELDS).issubset(rows[0]))
            self.assertEqual(rows[1]["event"], "GOAL_REACHED")
            self.assertEqual(rows[1]["event_details"], "A")
            self.assertEqual(rows[0]["random_seed"], "185")

    def test_logger_rejects_unknown_event_names(self) -> None:
        # Rejecting unknown events keeps experiment analysis consistent.
        with tempfile.TemporaryDirectory() as directory:
            with StudentRunLogger(Path(directory) / "student.csv") as logger:
                with self.assertRaises(ValueError):
                    logger.log_event(0.0, "CUSTOM_EVENT")

    def test_dynamic_route_invalidation_is_accepted_and_logged(self) -> None:
        # Regression: the T7 blocker path must not terminate the Webots controller
        # with ValueError('unsupported experiment event: ROUTE_INVALIDATED').
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "student.csv"
            with StudentRunLogger(path) as logger:
                logger.log_event(10.016, "ROUTE_INVALIDATED",
                                 details="confirmed dynamic obstacle intersects remaining route")
                logger.log_event(10.048, "REPLAN_REQUEST", details="BLOCKED")
            with path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual([row["event"] for row in rows],
                             ["ROUTE_INVALIDATED", "REPLAN_REQUEST"])
            self.assertIn("dynamic obstacle", rows[0]["event_details"])

    def test_controller_event_literals_are_registered(self) -> None:
        # Integration guard: future controller changes cannot add unrecognized
        # event names that only fail once a rare Webots path is exercised.
        controller_path = PROJECT_ROOT / "controllers" / "project_starter" / "project_starter.py"
        parsed = ast.parse(controller_path.read_text(encoding="utf-8"))
        controller_events = set()
        for node in ast.walk(parsed):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == "log_event" and len(node.args) >= 2
                    and isinstance(node.args[1], ast.Constant)
                    and isinstance(node.args[1].value, str)):
                controller_events.add(node.args[1].value)
        self.assertIn("ROUTE_INVALIDATED", controller_events)
        self.assertFalse(controller_events - EVENT_NAMES,
                         f"Controller emits unregistered events: {controller_events - EVENT_NAMES}")

    def test_analyzer_reads_student_time_and_event_fields(self) -> None:
        # Student logs use `time` and named events instead of ground truth fields.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "student.csv"
            with StudentRunLogger(path) as logger:
                logger.write(
                    0.0,
                    {
                        "route_count": 3,
                        "active_goal": "A",
                        "estimated_path_length_m": 2.0,
                        "mission_complete": 1,
                        "goals_reached": 4,
                        "home_error_m": 0.05,
                    },
                )
                logger.log_event(5.0, "GOAL_REACHED", details="A")
                logger.log_event(10.0, "MISSION_COMPLETE")
            rows = read_rows(path)
            summary = summarize(rows, path)
            self.assertEqual(summary["duration_s"], 10.0)
            self.assertEqual(summary["maximum_route_count"], 3)
            self.assertEqual(summary["path_length_source"], "student_estimate")
            self.assertEqual(summary["goal_completion_order"], ["A"])
            self.assertEqual(summary["mission_completion_time_s"], 10.0)
            self.assertEqual(summary["event_counts"]["MISSION_COMPLETE"], 1)

    def test_combined_report_uses_supervisor_truth_and_student_events(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            evaluation = root / "evaluation.csv"
            evaluation.write_text(
                "time_s,gt_x_m,gt_y_m,position_error_m,heading_error_rad,"
                "goals_reached_ground_truth,collision_episodes,mission_complete_reported\n"
                "0,-3.2,-2.2,0.1,0.05,0,0,0\n"
                "10,-3.2,-2.2,0.2,0.04,4,0,1\n",
                encoding="utf-8",
            )
            with StudentRunLogger(root / "student.csv", scenario_name="nominal",
                                  random_seed=185) as logger:
                logger.write(0.0, {"mcl_state": "TRACKING"})
                logger.log_event(5.0, "GOAL_REACHED", details="A")
                logger.log_event(10.0, "MISSION_COMPLETE")
            report = summarize_with_session_diagnostics(read_rows(evaluation), evaluation)
            self.assertTrue(report["success"])
            self.assertEqual(report["goals_reached"], 4)
            self.assertAlmostEqual(report["position_rmse_m"], (0.025) ** 0.5)
            self.assertEqual(report["goal_completion_order"], ["A"])
            self.assertEqual(report["event_counts"]["MISSION_COMPLETE"], 1)
            self.assertEqual(report["scenario_name"], "nominal")
            self.assertEqual(report["random_seed"], "185")
            self.assertEqual(report["matched_student_log"], str(root / "student.csv"))

    def test_required_event_names_are_fixed(self) -> None:
        # The event vocabulary is part of the Task 3 interface.
        self.assertEqual(
            EVENT_NAMES,
            {
                "GOAL_REACHED",
                "REPLAN_REQUEST",
                "ROUTE_INVALIDATED",
                "CAUTIOUS_NAVIGATION_STARTED",
                "CAUTIOUS_NAVIGATION_STOPPED",
                "LOCALIZATION_LOST",
                "LOCALIZATION_RECOVERED",
                "NO_PATH",
                "MISSION_COMPLETE",
            },
        )


if __name__ == "__main__":
    unittest.main()
