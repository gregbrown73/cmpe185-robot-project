#!/usr/bin/env python3
"""Offline T9 safety/localization failure triage from matching run logs.

Supervisor truth is read here for diagnosis only. It is NEVER sent back to
MCL/SLAM, and no change to robot navigation depends on this output.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from task10_metrics import evaluate_run, number, read_csv


def diagnose(run_dir):
    root = Path(run_dir)
    evaluate = read_csv(root / 'evaluation.csv')
    student = read_csv(root / 'student.csv')
    if not evaluate:
        return {'error': 'no evaluation.csv', 'run_dir': str(root)}
    last = evaluate[-1]
    method = next((r.get('experiment_method') for r in student if r.get('experiment_method')), 'unknown')
    scenario = next((r.get('scenario_name') for r in student if r.get('scenario_name')), 'unknown')
    basics = evaluate_run(root / 'evaluation.csv', root / 'student.csv',
                          scenario=scenario, method=method, trial=1, seed=185)
    false_tracking = []
    for row in evaluate:
        t = number(row, 'time_s')
        err = number(row, 'position_error_m')
        if err is None or t is None or err < .75:
            continue
        if (row.get('controller_state', '').startswith('localization_') or
            'localizing' in row.get('controller_state', '')):
            continue
        if row.get('mode', '') != 'mcl':
            continue
        false_tracking.append((t, err))
    no_path = [row for row in student if row.get('event') == 'NO_PATH']
    blocked = [row for row in student if 'blocked' in row.get('avoidance_state', '').lower()]
    status = dict(scenario=scenario, method=method,
                  goals_reached=basics['goals_reached'], success=basics['success'],
                  position_rmse_m=basics['position_rmse_m'],
                  collision_episodes=basics['collision_episodes'],
                  false_tracking_suspect_samples=len(false_tracking),
                  maximum_suspect_position_error_m=max((err for _, err in false_tracking), default=None),
                  first_suspect_time_s=(false_tracking[0][0] if false_tracking else None),
                  no_path_events=len(no_path), blocked_samples=len(blocked),
                  last_controller_state=last.get('controller_state'),
                  last_mission_complete_reported=last.get('mission_complete_reported'))
    (root / 'task9_diagnostics.json').write_text(json.dumps(status, indent=2) + '\n', encoding='utf-8')
    return status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path)
    args = parser.parse_args()
    print(json.dumps(diagnose(args.run_dir), indent=2))


if __name__ == '__main__':
    main()
