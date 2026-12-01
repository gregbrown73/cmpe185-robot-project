"""Regressions extracted from results(6): prioritize physical goal completion.

The failed nominal run started from a known HOME pose but a very broad nominal
particle prior immediately biased MCL by ~0.16 m.  Two other failures occurred
only after the independently confirmed red blocker degraded static-map scan
agreement enough to trigger a global localization reset.
"""
from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from localization import StudentLocalizer  # noqa: E402


class Results6GoalCompletionRegressions(unittest.TestCase):
    def test_known_start_prior_is_tight_but_uncertain_start_remains_global(self):
        config = json.loads((ROOT / "config" / "project_config.json").read_text())
        loc = config["localization"]
        self.assertLessEqual(float(loc["initial_position_std_m"]), 0.10)
        self.assertLessEqual(float(loc["initial_heading_std_rad"]), 0.15)
        # The matrix runner must still force uncertain_start to global MCL.
        runner = (ROOT / "tools" / "run_task10_matrix.py").read_text()
        self.assertIn("'global_free_space' if case['scenario'] == 'uncertain_start'", runner)

    def test_confirmed_dynamic_obstacle_only_suppresses_moderate_mismatch(self):
        loc = StudentLocalizer(
            (-3.2, -2.2, 0.0),
            particle_count=20,
            lost_measurement_updates=3,
            lost_measurement_threshold=0.45,
            dynamic_obstacle_severe_mismatch_threshold=0.50,
        )
        # A normal red-blocker mismatch is explainable and resets the counter.
        loc._measurement_score = 0.60
        loc._bad_measurement_count = 2
        loc._update_loss_detection(dynamic_obstacle_active=True)
        self.assertEqual(loc._bad_measurement_count, 0)

        # A whole-scan collapse cannot be explained away by one dynamic object;
        # it must still accumulate evidence of kidnapping / gross pose failure.
        loc._measurement_score = 0.10
        loc._update_loss_detection(dynamic_obstacle_active=True)
        self.assertEqual(loc._bad_measurement_count, 1)

        # The same severe score also counts when no dynamic obstacle is active.
        loc._update_loss_detection(dynamic_obstacle_active=False)
        self.assertEqual(loc._bad_measurement_count, 2)

    def test_full_scan_mode_still_passes_dynamic_context_to_loss_detector(self):
        source = (ROOT / "controllers" / "project_starter" / "project_starter.py").read_text()
        self.assertIn(
            "dynamic_obstacle_active=bool(dynamic_points_for_mcl)", source
        )
        self.assertIn("Final tracking behavior: use every selected LiDAR beam", source)
        self.assertNotIn("dynamic_obstacle_points_world=dynamic_points_for_mcl", source)

    def test_max_speed_policy_is_preserved(self):
        config = json.loads((ROOT / "config" / "project_config.json").read_text())
        self.assertTrue(bool(config["controller"].get("max_speed_when_traveling")))
        self.assertAlmostEqual(float(config["robot"]["cruise_speed_m_s"]), 0.1256, places=4)


if __name__ == "__main__":
    unittest.main()
