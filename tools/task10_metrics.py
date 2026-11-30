"""Ground-truth evaluation metrics for T9/T10, offline only.

Nothing here is imported by the robot controller. Keep failed/incomplete
trials and missing values instead of silently treating them as successes.
"""
from __future__ import annotations

import csv
import math
import statistics
from pathlib import Path


METRICS = ('position_rmse_m', 'heading_rmse_rad', 'completion_time_s',
           'path_length_m', 'collision_episodes', 'recovery_time_s',
           'goals_reached')


def read_csv(path):
    path = Path(path)
    if not path.exists():
        return []
    with path.open('r', newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def number(row, key):
    try:
        result = float(row.get(key, ''))
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def wrapped_difference(a, b):
    return (float(a) - float(b) + math.pi) % (2 * math.pi) - math.pi


def rmse(values):
    return math.sqrt(sum(value**2 for value in values) / len(values)) if values else None


def evaluate_run(evaluation_csv, student_csv, *, scenario, method,
                 trial, seed, kidnap_time_s=None):
    eval_rows = read_csv(evaluation_csv)
    student_rows = read_csv(student_csv)
    out = dict(scenario=scenario, method=method, trial=int(trial), seed=int(seed),
               success=0, goals_reached=0, completion_time_s=None,
               position_rmse_m=None, heading_rmse_rad=None, path_length_m=None,
               collision_episodes=None, recovery_time_s=None,
               failure_reason='', mcl_final_state='', run_dir=str(Path(evaluation_csv).parent))
    if not eval_rows:
        out['failure_reason'] = 'missing_evaluation_csv'
        return out
    times = [number(row, 'time_s') for row in eval_rows]
    first_time = next((v for v in times if v is not None), None)
    last = eval_rows[-1]
    out['goals_reached'] = int(number(last, 'goals_reached_ground_truth') or 0)
    out['path_length_m'] = number(last, 'ground_truth_path_length_m')
    collisions = number(last, 'collision_episodes')
    out['collision_episodes'] = int(collisions) if collisions is not None else None
    pos_errors = []
    headings = []
    for row in eval_rows:
        gt_x, gt_y = number(row, 'gt_x_m'), number(row, 'gt_y_m')
        est_x, est_y = number(row, 'est_x_m'), number(row, 'est_y_m')
        if None not in (gt_x, gt_y, est_x, est_y):
            pos_errors.append(math.hypot(gt_x - est_x, gt_y - est_y))
        gt_theta, est_theta = number(row, 'gt_theta_rad'), number(row, 'est_theta_rad')
        if gt_theta is not None and est_theta is not None:
            headings.append(wrapped_difference(gt_theta, est_theta))
    out['position_rmse_m'] = rmse(pos_errors)
    out['heading_rmse_rad'] = rmse(headings)
    goal4_time = next((time for row, time in zip(eval_rows, times)
                       if time is not None and (number(row, 'goals_reached_ground_truth') or 0) >= 4), None)
    reported = any((number(row, 'mission_complete_reported') or 0) >= 1 for row in eval_rows)
    # Exact acceptance gate from TASK_LIST.md, not a collision-free requirement.
    out['success'] = int(out['goals_reached'] == 4 and reported)
    if out['success'] and goal4_time is not None and first_time is not None:
        out['completion_time_s'] = goal4_time - first_time
    if scenario == 'kidnapped_robot' and kidnap_time_s is not None:
        recovered = [number(row, 'time') for row in student_rows
                     if row.get('event', '') == 'LOCALIZATION_RECOVERED'
                     and number(row, 'time') is not None
                     and number(row, 'time') >= kidnap_time_s]
        if recovered:
            out['recovery_time_s'] = recovered[0] - kidnap_time_s
    status_rows = [row for row in student_rows if row.get('mcl_state')]
    if status_rows:
        out['mcl_final_state'] = status_rows[-1]['mcl_state']
    causes = []
    if not out['success']:
        if out['goals_reached'] < 4:
            causes.append(f'ground_truth_goals_{out["goals_reached"]}_of_4')
        if not reported:
            causes.append('controller_not_complete')
        if out['mcl_final_state'] == 'TRACKING' and (number(last, 'position_error_m') or 0) >= 1.0:
            causes.append('possible_false_tracking')
        if any(row.get('event') == 'NO_PATH' for row in student_rows):
            causes.append('no_path_observed')
    out['failure_reason'] = ';'.join(causes)
    return out


def aggregate(rows):
    groups = {}
    for row in rows:
        groups.setdefault((row['scenario'], row['method']), []).append(row)
    summaries = []
    for (scenario, method), cases in sorted(groups.items()):
        record = dict(scenario=scenario, method=method, trials=len(cases),
                      successes=sum(int(case.get('success', 0)) for case in cases),
                      failures=sum(not bool(case.get('success')) for case in cases))
        record['success_rate'] = record['successes'] / len(cases)
        for metric in METRICS:
            values = [float(case[metric]) for case in cases if case.get(metric) is not None]
            record[f'{metric}_n'] = len(values)
            record[f'{metric}_mean'] = statistics.mean(values) if values else None
            record[f'{metric}_std'] = statistics.stdev(values) if len(values) > 1 else (0.0 if values else None)
        summaries.append(record)
    return summaries
