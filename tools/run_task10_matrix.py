#!/usr/bin/env python3
r"""Reproducible T9/T10 headless Webots trials with automatic exit and recovery.

  py tools\run_task10_matrix.py --quick --execute
  py tools\run_task10_matrix.py --execute --include-slam
  py tools\run_task10_matrix.py --resume results\task10_suites\SUITE_NAME
  py tools\run_task10_matrix.py --analyze results\task10_suites\SUITE_NAME

Without --execute, print a plan only. Quick suite = seven two-goal smoke cases:
one baseline nominal, four MCL+A* scenarios, and SLAM nominal/blocked.
Full official matrix = 40 required cases; --include-slam adds 10 extension
cases (five nominal + five blocked). All are independent Webots processes.
The test-only Supervisor is installed temporarily and ALWAYS restored.
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys

from run_task1_scenarios import (PROJECT_ROOT, WORLD, find_webots,
                                  installed_task1_test_supervisor, newest_new_file)
from scenario_variants import validate_variants, variant_for_seed
from task10_metrics import aggregate, evaluate_run, read_csv

SCENARIOS = ('nominal', 'uncertain_start', 'blocked_route', 'kidnapped_robot')
METHODS = ('odometry_baseline', 'full_student_method', 'slam')
REQUIRED_METHODS = ('odometry_baseline', 'full_student_method')
SLAM_SCENARIOS = ('nominal', 'blocked_route')
SCENARIO_TO_FIXTURE = dict(nominal='nominal', uncertain_start='uncertain_start',
                           blocked_route='obstacle', kidnapped_robot='kidnap')
STOP_PATTERN = re.compile(r'\[T10-STOP\] reason=([\w]+) time_s=([\d.]+)')
KIDNAP_PATTERN = re.compile(r'official K perturbation at t=([0-9.]+)')


def build_plan(*, scenarios=SCENARIOS, methods=REQUIRED_METHODS, trials=5,
               seed=1, duration_s=900.0, stall_s=180.0):
    if any(m not in METHODS for m in methods):
        raise ValueError('unknown method; occupancy mapping is not an experiment method')
    if any(s not in SCENARIOS for s in scenarios):
        raise ValueError('unknown scenario')
    if trials <= 0 or duration_s <= 0 or stall_s < 0:
        raise ValueError('trials/duration must be positive; stall_s must not be negative')
    plan = []
    for scenario in scenarios:
        for trial in range(1, trials + 1):
            sim_seed = seed + trial - 1
            variant = variant_for_seed(sim_seed)
            schedule = dict(scenario=scenario, trial=trial, seed=sim_seed,
                            duration_s=float(duration_s), stall_s=float(stall_s), **variant)
            for method in methods:
                if method == 'slam' and scenario not in SLAM_SCENARIOS:
                    # SLAM uses a known HOME anchor; it doesn't have global
                    # uncertain-start or kidnapped-robot relocalization.
                    continue
                plan.append(dict(schedule, method=method))
    return plan


def validate_plan(plan, *, official=False):
    """Fail before launching Webots if a suite is malformed or unpaired.

    The full official comparison requires both methods under identical
    physical conditions. SLAM is extension-only (nominal/blocked_route).
    """
    ids = set()
    for case in plan:
        identifier = (case['scenario'], case['trial'], case['method'])
        if identifier in ids:
            raise ValueError(f'duplicate trial: {identifier}')
        ids.add(identifier)
        goal_target = case.get('smoke_goal_target', 4)
        if goal_target not in (2, 4) or (official and goal_target != 4):
            raise ValueError(f'{identifier} invalid goal target: {goal_target}')
        if case['method'] == 'slam' and case['scenario'] not in SLAM_SCENARIOS:
            raise ValueError('SLAM must only be run for nominal and blocked_route')
        # The current suite uses seeds 1..5 (variant indices 0..4).
        # Old saved 185..189 suites remain resumable with their original
        # frozen 185-anchored perturbations. NEVER reassign a saved trial's
        # physical conditions while resuming or analyzing existing results.
        expected = variant_for_seed(case['seed'])
        legacy = variant_for_seed(case['seed'], anchor=185)
        keys = ('variant_index', 'uncertain_start_pose', 'kidnap_pose',
                'blocker_pose', 'kidnap_time_s', 'blocker_place_s', 'blocker_release_s')
        if any(case[key] != expected[key] for key in keys):
            if int(case['seed']) < 185 or any(case[key] != legacy[key] for key in keys):
                raise ValueError(f'{identifier} mismatched seeded perturbation')
    if official:
        for scenario in SCENARIOS:
            for trial in range(1, 6):
                pair = [c for c in plan if c['scenario'] == scenario
                        and c['trial'] == trial and c['method'] in REQUIRED_METHODS]
                if len(pair) != 2 or {c['method'] for c in pair} != set(REQUIRED_METHODS):
                    raise ValueError(f'missing official matched pair: {scenario} trial {trial}')
                common = ('seed', 'variant_index', 'uncertain_start_pose',
                          'kidnap_pose', 'blocker_pose', 'kidnap_time_s',
                          'blocker_place_s', 'blocker_release_s')
                if any(pair[0][name] != pair[1][name] for name in common):
                    raise ValueError(f'unmatched official conditions: {scenario} trial {trial}')
    return True


def quick_plan(*, seed=1, trials=1, duration_s=240.0, stall_s=95.0,
               scenarios=None, methods=None,
               uncertain_duration_s=None, uncertain_stall_s=None):
    # Short, deliberately incomplete smoke sessions: exercise startup,
    # perturbation, watchdog and exit paths, NOT full mission acceptance.
    # One nominal baseline, one student trial per required scenario, and
    # exactly the two SLAM extension scenarios. No occupancy-mapping method.
    cases = build_plan(seed=seed, trials=trials, duration_s=duration_s, stall_s=stall_s,
                       scenarios=SCENARIOS, methods=('full_student_method',))
    cases += build_plan(seed=seed, trials=trials, duration_s=duration_s, stall_s=stall_s,
                        scenarios=('nominal',), methods=('odometry_baseline',))
    cases += build_plan(seed=seed, trials=trials, duration_s=duration_s, stall_s=stall_s,
                        scenarios=SLAM_SCENARIOS, methods=('slam',))
    # Full T10 always requires four goals; only the smoke supervisor exits
    # after the first TWO ordered ground-truth goals A and B.
    for case in cases:
        case['smoke_goal_target'] = 2
        if case['scenario'] == 'uncertain_start':
            # Initial global localization needs more viewpoints than a normal
            # two-goal navigation smoke. This changes only smoke duration;
            # official 50-trial definitions and success scoring are unchanged.
            case['duration_s'] = float(uncertain_duration_s if uncertain_duration_s is not None
                                        else max(duration_s, 480.0))
            case['stall_s'] = float(uncertain_stall_s if uncertain_stall_s is not None
                                     else max(stall_s, 210.0))
    if scenarios is not None:
        selected_scenarios = set(scenarios)
        cases = [case for case in cases if case['scenario'] in selected_scenarios]
    if methods is not None:
        selected_methods = set(methods)
        cases = [case for case in cases if case['method'] in selected_methods]
    return cases


def file_sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def snapshot_info():
    names = ('controllers/project_starter/project_starter.py',
             'controllers/project_starter/active_exploration.py',
             'controllers/project_starter/cautious_navigation.py',
             'controllers/project_starter/route_manager.py',
             'controllers/project_starter/temporary_obstacles.py',
             'controllers/project_starter/localization.py',
             'controllers/project_starter/navigation.py',
             'controllers/project_starter/planning.py',
             'controllers/project_starter/slam.py',
             'controllers/project_starter/slam_runtime.py',
             'tests/webots/evaluation_supervisor_task1.py',
             'tools/run_task10_matrix.py', 'tools/scenario_variants.py',
             'config/project_config.json', 'maps/building_map.csv',
             'maps/building_map_fine.csv')
    return {name: file_sha256(PROJECT_ROOT / name) for name in names}


def write_csv(path, rows):
    if not rows:
        return
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(key for row in rows for key in row))
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)


def smoke_outcome(metric, case, record, evaluation_rows):
    """Score a smoke run separately from the official four-goal metric.

    Perturbations must actually happen, not merely be scheduled. Do not
    mislabel interrupted trials as confirmed success. Ground truth is used
    only by this offline trial-analysis script.
    """
    scenario = case['scenario']
    event_ok = True
    if scenario == 'blocked_route':
        event_ok = any(row.get('auto_blocker_state') == 'placed' for row in evaluation_rows)
    elif scenario == 'kidnapped_robot':
        event_ok = record.get('actual_kidnap_time_s') is not None or record.get('action_applied', False) or any(
            row.get('event') == 'KIDNAPPED' for row in read_csv(Path(metric['run_dir']) / 'student.csv'))
    elif scenario == 'uncertain_start':
        event_ok = any(row.get('auto_scenario') == 'uncertain_start' for row in evaluation_rows)
    # A/B must be physically reached in order. Four-goal mission_complete
    # is intentionally NOT required for this smoke check.
    reached = int(metric.get('goals_reached') or 0)
    target = case.get('smoke_goal_target', 2)
    passed = reached >= target and event_ok
    return dict(case_id=metric['case_id'], scenario=scenario, method=case['method'],
                reached_goals=reached, target_goals=target,
                required_perturbation_seen=int(event_ok), passed=int(passed),
                stop_reason=record.get('stop_reason', 'not_run'),
                note='A and B reached' if passed else
                    ('scenario event not observed' if not event_ok else f'only {reached}/{target} goals reached'))


def analyze_suite(folder):
    folder = Path(folder)
    plan = json.loads((folder / 'matrix.json').read_text(encoding='utf-8'))
    results = []
    smoke_results = []
    for case in plan['trials']:
        slot = folder / f"{case['scenario']}_t{case['trial']:02d}_{case['method']}"
        record_path = slot / 'record.json'
        record = json.loads(record_path.read_text(encoding='utf-8')) if record_path.exists() else {}
        run_folder = Path(record['run_dir']) if record.get('run_dir') else slot / 'missing'
        if not run_folder.exists() and record.get('run_dir_relative'):
            run_folder = PROJECT_ROOT / record['run_dir_relative']
        metric = evaluate_run(run_folder / 'evaluation.csv', run_folder / 'student.csv',
                              scenario=case['scenario'], method=case['method'],
                              trial=case['trial'], seed=case['seed'],
                              kidnap_time_s=record.get('actual_kidnap_time_s',
                                                       case['kidnap_time_s']))
        metric['webots_exit_code'] = record.get('webots_exit_code')
        metric['stop_reason'] = record.get('stop_reason', 'not_run')
        metric['variant_index'] = case['variant_index']
        metric['case_id'] = slot.name
        if record.get('launch_error'):
            metric['failure_reason'] = ';'.join(filter(None, (metric['failure_reason'], record['launch_error'])))
        results.append(metric)
        if plan.get('smoke_only', False):
            smoke_results.append(smoke_outcome(metric, case, record,
                read_csv(run_folder / 'evaluation.csv')))
    if smoke_results:
        write_csv(folder / 'smoke_results.csv', smoke_results)
        summary = dict(total=len(smoke_results), passed=sum(row['passed'] for row in smoke_results),
                       failed=sum(1-row['passed'] for row in smoke_results),
                       criteria='First two ordered ground-truth goals A,B and applicable perturbation')
        (folder / 'smoke_summary.json').write_text(json.dumps(summary, indent=2)+'\n', encoding='utf-8')
        print(f"[SMOKE] {summary['passed']}/{summary['total']} reached A+B with required scenario actions")
        for row in smoke_results:
            print(f"[SMOKE] {'PASS' if row['passed'] else 'INCOMPLETE'} {row['case_id']}: "
                  f"goals={row['reached_goals']}/{row['target_goals']}, "
                  f"event={row['required_perturbation_seen']}, stop={row['stop_reason']}")
    write_csv(folder / 'trial_metrics.csv', results)
    summaries = aggregate(results)
    write_csv(folder / 'aggregate_metrics.csv', summaries)
    (folder / 'aggregate_metrics.json').write_text(json.dumps(summaries, indent=2) + '\n', encoding='utf-8')
    for summary in summaries:
        print(f"[T10] {summary['scenario']}/{summary['method']}: "
              f"{summary['successes']}/{summary['trials']} successful; "
              f"position RMSE mean={summary['position_rmse_m_mean']}")
    return summaries


def stop_process_tree(process: subprocess.Popen):
    """Stop Webots *and its spawned controller children* after a hard timeout."""
    if process.poll() is not None:
        return
    if os.name == 'nt':
        # Webots starts project_starter + evaluation_supervisor as child
        # Python processes; killing only Webots risks stranded controllers.
        subprocess.run(['taskkill', '/PID', str(process.pid), '/T', '/F'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                       check=False, timeout=20)
    else:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def run_one(webots, case, suite_folder, *, rendering=False, wallclock_limit_s=None,
            disable_recovery_scan_alignment=False):
    slot = suite_folder / f"{case['scenario']}_t{case['trial']:02d}_{case['method']}"
    slot.mkdir(parents=True, exist_ok=True)
    results_folder = PROJECT_ROOT / 'results'
    before = {p.resolve() for p in results_folder.glob('run_*/student.manifest.json')}
    env = os.environ.copy()
    env.update({
        'CMPE185_AUTO_SCENARIO': SCENARIO_TO_FIXTURE[case['scenario']],
        'CMPE185_AUTO_DURATION_S': str(case['duration_s']),
        'CMPE185_AUTO_STALL_S': str(case['stall_s']),
        'CMPE185_AUTO_GOAL_TARGET': str(case.get('smoke_goal_target', 4)),
        'CMPE185_EXPERIMENT_METHOD': (
            'full_student_method' if case['method'] == 'slam' else case['method']),
        'CMPE185_RANDOM_SEED': str(case['seed']),
        'CMPE185_TRIAL_NUMBER': str(case['trial']),
        'CMPE185_MAPPING_MODE': 'slam' if case['method'] == 'slam' else 'off',
        # Rendered runs are interactive: allow SLAM's separate Tk popup.
        # Keep it disabled for headless runs so batch experiments stay isolated.
        'CMPE185_MAPPING_WINDOW': '1' if rendering else '0',
        'CMPE185_MCL_INITIALIZATION_MODE': (
            'global_free_space' if case['scenario'] == 'uncertain_start' else 'nominal'),
        'CMPE185_AUTO_KIDNAP_TIME_S': str(case['kidnap_time_s']),
        'CMPE185_AUTO_KIDNAP_POSE': ','.join(map(str, case['kidnap_pose'])),
        'CMPE185_AUTO_BLOCKER_PLACE_S': str(case['blocker_place_s']),
        'CMPE185_AUTO_BLOCKER_RELEASE_S': str(case['blocker_release_s']),
        'CMPE185_AUTO_BLOCKER_POSE': ','.join(map(str, case['blocker_pose'])),
        'CMPE185_AUTO_UNCERTAIN_POSE': ','.join(map(str, case['uncertain_start_pose'])),
        'CMPE185_DISABLE_RECOVERY_SCAN_ALIGNMENT': ('1' if disable_recovery_scan_alignment else '0'),
    })
    command = [str(webots), '--stdout', '--stderr', '--batch', '--mode=fast']
    if not rendering:
        command.append('--no-rendering')
    command.append(str(WORLD))
    record = dict(case, command=command, webots_exit_code=None,
                  run_dir=None, launch_error=None, actual_kidnap_time_s=None,
                  stop_reason='missing_stop_marker')
    print(f"[T10] Starting {slot.name} seed={case['seed']} variant={case['variant_index']}", flush=True)
    console_path = slot / 'console.txt'
    process = None
    try:
        with console_path.open('w', encoding='utf-8', errors='replace') as console:
            kwargs = dict(cwd=PROJECT_ROOT, env=env, stdout=console,
                          stderr=subprocess.STDOUT)
            if os.name == 'nt':
                kwargs['creationflags'] = getattr(subprocess, 'CREATE_NEW_PROCESS_GROUP', 0)
            else:
                kwargs['start_new_session'] = True
            process = subprocess.Popen(command, **kwargs)
            try:
                record['webots_exit_code'] = process.wait(
                    timeout=wallclock_limit_s or max(300.0, case['duration_s'] * 5.0))
            except subprocess.TimeoutExpired:
                record['webots_exit_code'] = 124
                record['stop_reason'] = 'wall_clock_timeout'
                record['launch_error'] = 'wall_clock_timeout'
                stop_process_tree(process)
    except OSError as exc:
        record['stop_reason'] = 'launch_error'
        record['launch_error'] = f'webots_launch: {exc}'
    except BaseException:
        if process is not None:
            stop_process_tree(process)
        raise
    if not console_path.exists():
        console_path.write_text('', encoding='utf-8')
    console = console_path.read_text(encoding='utf-8', errors='replace')
    stop = STOP_PATTERN.search(console)
    if stop:
        record['stop_reason'] = stop.group(1)
        record['stop_time_s'] = float(stop.group(2))
    match = KIDNAP_PATTERN.search(console)
    if match:
        record['actual_kidnap_time_s'] = float(match.group(1))
    newest = newest_new_file(results_folder, 'run_*/student.manifest.json', before)
    if newest:
        run_dir = newest.parent
        record['run_dir_relative'] = str(run_dir.relative_to(PROJECT_ROOT))
        record['run_dir'] = str(run_dir.resolve())
        # Webots sometimes terminates controller stdout before the final
        # [T10-STOP] line reaches its --stdout stream on Windows. The
        # Supervisor writes a durable stop JSON *before* simulationQuit.
        # Prefer it over any incomplete console stream.
        stop_file = run_dir / 'task10_stop.json'
        if stop_file.exists():
            try:
                stop_info = json.loads(stop_file.read_text(encoding='utf-8'))
                record['stop_reason'] = stop_info['reason']
                record['stop_time_s'] = float(stop_info['time_s'])
                record['stop_goals_reached'] = int(stop_info['goals_reached'])
                record['stop_source'] = 'supervisor_json'
                record['action_applied'] = bool(stop_info.get('action_applied', False))
                record['blocker_placed'] = bool(stop_info.get('blocker_placed', False))
                if stop_info.get('actual_kidnap_time_s') is not None:
                    record['actual_kidnap_time_s'] = float(stop_info['actual_kidnap_time_s'])
            except (ValueError, KeyError, OSError) as exc:
                record['stop_marker_error'] = str(exc)
        if record['stop_reason'] == 'missing_stop_marker':
            rows = read_csv(run_dir / 'evaluation.csv')
            if rows and record['webots_exit_code'] == 0:
                try:
                    last_time = float(rows[-1]['time_s'])
                    if last_time >= case['duration_s'] - 0.5:
                        record['stop_reason'] = 'simulation_timeout_inferred'
                        record['stop_time_s'] = last_time
                        record['stop_source'] = 'evaluation_csv_inference'
                except (ValueError, KeyError):
                    pass
        (run_dir / 'task10_trial.json').write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
    else:
        record['launch_error'] = ';'.join(filter(None,
                              (record['launch_error'], 'no_controller_output')))
    (slot / 'record.json').write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
    print(f"[T10] Finished {slot.name}: {record['stop_reason']} "
          f"exit={record['webots_exit_code']}", flush=True)
    return record


def progress_file(suite, total):
    completed = [slot / 'record.json' for slot in suite.iterdir() if slot.is_dir()]
    completed = [p for p in completed if p.exists()]
    (suite / 'progress.json').write_text(json.dumps(dict(total=total, completed=len(completed),
                 remaining=max(0, total-len(completed))), indent=2) + '\n', encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--execute', action='store_true', help='launch Webots; omitted = safe dry-run')
    parser.add_argument('--quick', action='store_true', help='seven-case smoke suite (auto-stop at A and B, not four goals)')
    parser.add_argument('--include-slam', action='store_true', help='include exactly 10 SLAM extension cases: nominal + blocked_route only')
    parser.add_argument('--resume', type=Path, help='continue incomplete suite without rerunning finished records')
    parser.add_argument('--analyze', type=Path, help='recalculate metrics without Webots')
    parser.add_argument('--webots', help='path to Webots executable')
    parser.add_argument('--rendering', action='store_true', help='show 3D Webots (off by default)')
    parser.add_argument('--scenarios', nargs='+', choices=SCENARIOS, default=list(SCENARIOS))
    parser.add_argument('--methods', nargs='+', choices=METHODS, default=list(REQUIRED_METHODS))
    parser.add_argument('--trials', type=int, default=5,
                        help=('trials per scenario (full default 5; quick default 1 unless '
                              '--trials is explicitly supplied)'))
    parser.add_argument('--seed', type=int, default=1,
                        help='first trial seed; default 1 produces trial seeds 1,2,3,4,5')
    parser.add_argument('--duration', type=float, default=None,
                        help='maximum simulated seconds per trial (full 900; quick 240, uncertain quick 480)')
    parser.add_argument('--stall-seconds', type=float, default=None,
                        help='auto stop if no 0.15m movement / goal progress (full 180; quick 95, uncertain quick 210)')
    parser.add_argument('--wallclock-timeout', type=float, default=None,
                        help='hard real-time limit per Webots process; kills child controller tree too')
    parser.add_argument('--disable-recovery-scan-alignment', action='store_true',
                        help='A/B diagnostic: disable only the new bounded recovery local scan refinement')
    args = parser.parse_args(argv)
    if args.analyze:
        analyze_suite(args.analyze)
        return 0
    smoke_suite = bool(args.quick)
    if not args.resume:
        validate_variants()
        duration = args.duration if args.duration is not None else (240. if args.quick else 900.)
        stall = args.stall_seconds if args.stall_seconds is not None else (95. if args.quick else 180.)
        if args.quick:
            # The default quick suite covers 7 cases. Explicit --scenarios
            # and/or --methods restrict that smoke suite instead of silently
            # running all 7 (previous bug). Official T10 is unaffected.
            requested = list(sys.argv[1:] if argv is None else argv)
            cases = quick_plan(
                seed=args.seed,
                trials=(args.trials if '--trials' in requested else 1),
                duration_s=duration, stall_s=stall,
                uncertain_duration_s=(duration if args.duration is not None else None),
                uncertain_stall_s=(stall if args.stall_seconds is not None else None),
                scenarios=(args.scenarios if '--scenarios' in requested else None),
                methods=(args.methods if '--methods' in requested else None),
            )
        else:
            methods = tuple(dict.fromkeys((*args.methods, *(['slam'] if args.include_slam else []))))
            cases = build_plan(scenarios=args.scenarios, methods=methods,
                               trials=args.trials, seed=args.seed,
                               duration_s=duration, stall_s=stall)
            if args.stall_seconds is None:
                # Global localization and kidnapping can require long stationary
                # scans/reorientation before a safe translation. Do not
                # prematurely label them as navigation stalls. The automatic
                # 900-s simulation deadline and terminal-exhaustion exit remain.
                # Both comparison methods receive IDENTICAL scenario limits.
                for case in cases:
                    if case['scenario'] in ('uncertain_start', 'kidnapped_robot'):
                        case['stall_s'] = max(case['stall_s'], 300.0)
    else:
        suite = args.resume.resolve()
        stored = json.loads((suite / 'matrix.json').read_text(encoding='utf-8'))
        cases = stored['trials']
        smoke_suite = bool(stored.get('smoke_only', False))
        validate_variants()
    validate_plan(cases, official=(not args.quick and not args.resume and
                   set(args.scenarios) == set(SCENARIOS) and
                   set(REQUIRED_METHODS).issubset(set(args.methods)) and
                   args.trials == 5))
    print(f'[T10] Planned {len(cases)} trials; Webots auto-stops on completion, stall, or simulation timeout.')
    if smoke_suite:
        print('[T10] QUICK SMOKE ONLY: stops after ground-truth goals A and B; '
              'not a full-mission evaluation or part of the final dataset.')
    for case in cases:
        print(f"  {case['scenario']:17} #{case['trial']:02d} {case['method']:20} "
              f"seed={case['seed']} variant={case['variant_index']}")
    if not args.execute:
        print('[T10] Dry run. Add --execute to collect real Webots data; --quick for smoke.')
        return 0
    webots = find_webots(args.webots)
    if not webots:
        parser.error('Webots not found; supply --webots path')
    if not args.resume:
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        suite = PROJECT_ROOT / 'results' / 'task10_suites' / stamp
        suite.mkdir(parents=True, exist_ok=False)
        plan = dict(trials=cases, smoke_only=smoke_suite, source_sha256=snapshot_info(),
                    created_at=stamp, rendering=args.rendering,
                    warning='Test-only Supervisor fixture. Original restored even on failure.')
        (suite / 'matrix.json').write_text(json.dumps(plan, indent=2) + '\n', encoding='utf-8')
    # No shared config/world edits; fixture swap is undone by finally.
    with installed_task1_test_supervisor():
        for index, case in enumerate(cases, 1):
            slot = suite / f"{case['scenario']}_t{case['trial']:02d}_{case['method']}"
            if (slot / 'record.json').exists():
                print(f'[T10] Skipping already recorded {slot.name} ({index}/{len(cases)})')
                continue
            try:
                run_one(webots, case, suite, rendering=args.rendering,
                        wallclock_limit_s=(args.wallclock_timeout if args.wallclock_timeout is not None
                                          else ((1800.0 if case['scenario'] == 'uncertain_start' else 480.0)
                                                if smoke_suite else None)),
                        disable_recovery_scan_alignment=args.disable_recovery_scan_alignment)
            except Exception as exc:
                # Even an unexpected single-trial problem cannot abort the rest.
                slot.mkdir(parents=True, exist_ok=True)
                (slot / 'record.json').write_text(json.dumps(dict(case,
                    stop_reason='runner_exception', launch_error=str(exc),
                    webots_exit_code=None), indent=2) + '\n', encoding='utf-8')
                print(f'[T10] {slot.name} failed unexpectedly: {exc}', flush=True)
            progress_file(suite, len(cases))
    print(f'[T10] Suite folder: {suite}')
    analyze_suite(suite)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
