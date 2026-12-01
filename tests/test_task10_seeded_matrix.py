"""Preflight and trial matrix guarantees; no Webots required."""
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from scenario_variants import validate_variants, variant_for_seed
from run_task10_matrix import (build_plan, quick_plan, validate_plan,
                               SCENARIOS, REQUIRED_METHODS, SLAM_SCENARIOS)


class SeededMatrixTest(unittest.TestCase):
    def test_all_physical_placements_clear_of_walls(self):
        validate_variants()

    def test_five_seeds_produce_five_distinct_perturbations(self):
        cases = [variant_for_seed(185+i) for i in range(5)]
        for field in ('uncertain_start_pose', 'kidnap_pose', 'blocker_pose'):
            self.assertEqual(len({tuple(case[field]) for case in cases}), 5)
        self.assertEqual(variant_for_seed(185), variant_for_seed(190))

    def test_full_comparison_fifty_no_occupancy(self):
        plan = build_plan(methods=(*REQUIRED_METHODS, 'slam'))
        self.assertEqual(len(plan), 50)
        self.assertTrue(validate_plan(plan, official=True))
        self.assertEqual(sum(case['method'] == 'slam' for case in plan), 10)
        self.assertEqual({case['scenario'] for case in plan if case['method'] == 'slam'},
                         set(SLAM_SCENARIOS))
        self.assertNotIn('occupancy_mapping', {case['method'] for case in plan})

    def test_matched_physical_conditions_for_every_scenario(self):
        plan = build_plan()
        for scenario in SCENARIOS:
            for trial in range(1, 6):
                pair = [case for case in plan if case['scenario'] == scenario and case['trial'] == trial]
                self.assertEqual(len(pair), 2)
                for key in ('seed','uncertain_start_pose', 'kidnap_pose',
                            'blocker_pose', 'kidnap_time_s', 'blocker_place_s'):
                    self.assertEqual(pair[0][key], pair[1][key])

    def test_quick_is_only_seven_short_runs(self):
        cases = quick_plan()
        self.assertEqual(len(cases), 7)
        self.assertEqual(sum(case['method'] == 'slam' for case in cases), 2)
        self.assertTrue(all(case['duration_s'] <= 240 for case in cases
                            if case['scenario'] != 'uncertain_start'))
        uncertain = next(c for c in cases if c['scenario'] == 'uncertain_start')
        self.assertEqual(uncertain['duration_s'], 480.0)
        self.assertEqual(uncertain['stall_s'], 210.0)
        self.assertTrue(validate_plan(cases))

    def test_filtered_quick_matrix_can_repeat_across_five_seeds(self):
        cases = quick_plan(
            trials=5,
            scenarios=('nominal', 'uncertain_start', 'blocked_route'),
            methods=('full_student_method',),
        )
        self.assertEqual(len(cases), 15)
        self.assertEqual({case['seed'] for case in cases}, {1, 2, 3, 4, 5})
        self.assertTrue(all(case['smoke_goal_target'] == 2 for case in cases))
        self.assertTrue(validate_plan(cases))

    def test_bad_seed_or_unpaired_plan_rejected(self):
        cases = build_plan()
        cases[0]['blocker_pose'] = [1.0, 1.0]
        with self.assertRaisesRegex(ValueError, 'mismatched seeded'):
            validate_plan(cases)
        cases = build_plan()
        cases.pop()
        with self.assertRaisesRegex(ValueError, 'missing official matched pair'):
            validate_plan(cases, official=True)

    def test_excluded_slam_scenarios(self):
        cases = build_plan(methods=('slam',))
        self.assertEqual(len(cases), 10)
        self.assertNotIn('kidnapped_robot', {case['scenario'] for case in cases})
        self.assertNotIn('uncertain_start', {case['scenario'] for case in cases})


if __name__ == '__main__':
    unittest.main()
