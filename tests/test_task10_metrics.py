"""T10 quantitative scoring and matched-scenario matrix regression."""
from __future__ import annotations

import csv
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from task10_metrics import aggregate, evaluate_run, wrapped_difference
from run_task10_matrix import build_plan


class MatrixTests(unittest.TestCase):
    def test_fixed_40_trial_factorial(self):
        cases = build_plan()
        self.assertEqual(len(cases), 40)
        for scenario in ('nominal', 'uncertain_start', 'blocked_route', 'kidnapped_robot'):
            for trial in range(1, 6):
                pair = [c for c in cases if c['scenario'] == scenario and c['trial'] == trial]
                self.assertEqual({c['method'] for c in pair}, {'odometry_baseline', 'full_student_method'})
                self.assertEqual(pair[0]['seed'], pair[1]['seed'])
                self.assertEqual(pair[0]['kidnap_time_s'], pair[1]['kidnap_time_s'])

    def test_dry_run_does_not_require_webots(self):
        from run_task10_matrix import main
        self.assertEqual(main(['--trials', '1', '--scenarios', 'nominal']), 0)


class MetricsTests(unittest.TestCase):
    @staticmethod
    def write_csv(path, rows):
        with Path(path).open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)

    def test_wrap_heading_crosses_pi(self):
        self.assertAlmostEqual(wrapped_difference(-math.pi + 0.05, math.pi - 0.05), 0.1)

    def test_success_uses_exact_ground_truth_and_reported_gate(self):
        with tempfile.TemporaryDirectory() as temp:
            e = Path(temp) / 'evaluation.csv'
            s = Path(temp) / 'student.csv'
            self.write_csv(e, [
                dict(time_s=3., gt_x_m=0, gt_y_m=0, gt_theta_rad=math.pi - .1,
                     est_x_m=1., est_y_m=0, est_theta_rad=-math.pi + .1,
                     goals_reached_ground_truth=0, mission_complete_reported=0,
                     collision_episodes=0, ground_truth_path_length_m=0),
                dict(time_s=13., gt_x_m=0, gt_y_m=0, gt_theta_rad=0,
                     est_x_m=0, est_y_m=0, est_theta_rad=0,
                     goals_reached_ground_truth=4, mission_complete_reported=1,
                     collision_episodes=2, ground_truth_path_length_m=10),
            ])
            self.write_csv(s, [dict(time=10., event='LOCALIZATION_RECOVERED')])
            res = evaluate_run(e, s, scenario='kidnapped_robot', method='full_student_method',
                               trial=1, seed=185, kidnap_time_s=6.)
            self.assertEqual(res['success'], 1)  # collisions are a separate metric
            self.assertEqual(res['completion_time_s'], 10.)
            self.assertEqual(res['collision_episodes'], 2)
            self.assertEqual(res['recovery_time_s'], 4.)
            self.assertAlmostEqual(res['position_rmse_m'], math.sqrt(.5))
            self.assertAlmostEqual(res['heading_rmse_rad'], math.sqrt(.2 ** 2 / 2))

    def test_incomplete_failure_has_na_completion(self):
        with tempfile.TemporaryDirectory() as temp:
            e = Path(temp) / 'evaluation.csv'
            s = Path(temp) / 'student.csv'
            self.write_csv(e, [dict(time_s=1, goals_reached_ground_truth=3,
                                   mission_complete_reported=0, collision_episodes=0)])
            self.write_csv(s, [dict(time=1, event='NO_PATH', mcl_state='TRACKING')])
            res = evaluate_run(e, s, scenario='nominal', method='odometry_baseline', trial=1, seed=185)
            self.assertEqual(res['success'], 0)
            self.assertIsNone(res['completion_time_s'])
            self.assertIn('no_path', res['failure_reason'])

    def test_aggregate_includes_failures_and_missing(self):
        rows = [dict(scenario='nominal', method='full_student_method', success=1, position_rmse_m=.1,
                     heading_rmse_rad=None, completion_time_s=100, path_length_m=9,
                     collision_episodes=0, recovery_time_s=None, goals_reached=4),
                dict(scenario='nominal', method='full_student_method', success=0, position_rmse_m=None,
                     heading_rmse_rad=None, completion_time_s=None, path_length_m=None,
                     collision_episodes=1, recovery_time_s=None, goals_reached=0)]
        group = aggregate(rows)[0]
        self.assertEqual(group['success_rate'], .5)
        self.assertEqual(group['completion_time_s_n'], 1)
        self.assertEqual(group['position_rmse_m_n'], 1)
        self.assertEqual(group['collision_episodes_mean'], .5)


if __name__ == '__main__':
    unittest.main()
