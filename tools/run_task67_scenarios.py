"""Automated Task 6/7 Webots mission and movable-obstacle integration trials.

This script temporarily installs the test-only evaluation Supervisor, launches
Webots in batch, and restores the original instructor Supervisor afterward.
Ground truth is used only by this offline evaluator; it is never sent to MCL.

Example (Windows CMD):
    py tools\run_task67_scenarios.py --scenario obstacle --rendering --bundle-results \
        --webots "C:\\Users\\natch\\AppData\\Local\\Programs\\Webots\\msys64\\mingw64\\bin\\webots.exe"
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

# Reuse the proven supervisor swap and launcher utilities, but keep T6/T7's
# run selection, metrics, summaries and success criteria independent of Task 1.
from run_task1_scenarios import (
    PROJECT_ROOT, WORLD, as_float, find_webots,
    installed_task1_test_supervisor, newest_new_file, read_rows,
)


def summarize_task67(
    scenario: str,
    evaluation_rows: list[dict[str, str]],
    student_rows: list[dict[str, str]],
    console: str,
) -> list[dict[str, str]]:
    """Return independently evaluable assertions; no fake PASS on missing logs.

    `mission` is an unobstructed control run; `obstacle` moves an existing
    Webots blocker into the corridor and then parks it. These checks help
    diagnose integration defects, not only report an overall PASS/FAIL.
    """
    checks: list[dict[str, str]] = []

    def add(name: str, ok: bool, note: str) -> None:
        checks.append({
            "scenario": scenario, "check": name,
            "pass": "true" if ok else "false", "notes": note,
        })

    if not evaluation_rows or not student_rows:
        add("logs_present", False,
            f"evaluation_rows={len(evaluation_rows)}, student_rows={len(student_rows)}")
        return checks

    last_eval = evaluation_rows[-1]
    last_student = student_rows[-1]
    goals = max(int(as_float(r, "goals_reached_ground_truth")) for r in evaluation_rows)
    collisions = max(int(as_float(r, "collision_episodes")) for r in evaluation_rows)
    time_s = as_float(last_eval, "time_s")
    method = last_student.get("experiment_method", "")
    mcl_states = {r.get("mcl_state", "") for r in student_rows}
    max_temporary = max(int(as_float(r, "temporary_obstacle_count")) for r in student_rows)
    replans = [r for r in student_rows if r.get("event") == "REPLAN_REQUEST"]
    blocked_replans = [r for r in replans if (
        "BLOCKED" in str(r.get("event_details", "")).upper()
        or "BLOCKED" in str(r.get("replan_reason", "")).upper()
    )]
    avoided = any(
        "avoid" in str(r.get("avoidance_state", "")).lower()
        or "blocked" in str(r.get("avoidance_state", "")).lower()
        or "escape" in str(r.get("avoidance_state", "")).lower()
        for r in student_rows
    )
    no_paths = sum(r.get("event") == "NO_PATH" for r in student_rows)
    scenario_labels = {r.get("scenario_name", "") for r in student_rows}
    add("full_student_mode", method == "full_student_method" and "TRACKING" in mcl_states,
        f"method={method}, localization_states={','.join(sorted(mcl_states))}")
    add("scenario_manifest_label", scenario in scenario_labels,
        f"log_scenarios={','.join(sorted(scenario_labels))}")
    add("collision_free", collisions == 0,
        f"collisions={collisions}, elapsed={time_s:.1f}s")
    add("ground_truth_progress", goals >= 1,
        f"goals={goals}/4, replan_events={len(replans)}, no_path_events={no_paths}")
    if scenario == "mission":
        add("four_goal_mission", goals == 4,
            f"ground_truth_goals={goals}/4, mission_reported={last_eval.get('mission_complete_reported', '')}")
    elif scenario == "home_leg":
        add("goal_c_to_home_completed", goals == 4,
            f"reached={goals}/4, final_controller_goal={last_student.get('active_goal')}")
        add("home_leg_launch", "[TASK67-AUTO] HOME LEG" in console,
            "test Supervisor initialized Goal C and placed center blocker")
        add("route_planning_used", bool(replans),
            f"replans={len(replans)}, NO_PATH={no_paths}")
        # Scenario-specific *evaluation* only: verify which side of the center
        # blocker the robot actually traversed. This is not a planner via-point.
        crossing = [as_float(r, "estimated_y_m", float("nan")) for r in student_rows
                    if r.get("active_goal") == "HOME"
                    and abs(as_float(r, "estimated_x_m", 999.)) <= 0.5
                    and r.get("mcl_state") == "TRACKING"]
        crossing = sorted(y for y in crossing if y == y)
        midpoint_y = crossing[len(crossing) // 2] if crossing else float("nan")
        add("lower_center_crossing", bool(crossing) and midpoint_y < 0.0,
            f"center crossing y={midpoint_y:.3f}m, samples={len(crossing)} "
            "(diagnostic specific to the HOME-leg test geometry)")
    elif scenario == "obstacle":
        placed = any(r.get("auto_blocker_state") == "placed" for r in evaluation_rows)
        released = any(r.get("auto_blocker_state") == "parked" for r in evaluation_rows if
                       as_float(r, "time_s") > as_float(evaluation_rows[0], "time_s") + 10)
        add("blocker_schedule", placed and released and
            "[TASK67-AUTO] blocker PLACED" in console and
            "[TASK67-AUTO] blocker RELEASED" in console,
            f"placed={placed}, released={released}")
        add("temporary_obstacle_detection", max_temporary > 0,
            f"max_confirmed_dynamic_cells={max_temporary}")
        add("obstacle_response", avoided or bool(blocked_replans),
            f"avoidance={avoided}, blocked_replans={len(blocked_replans)}, "
            f"all_replans={len(replans)}")
        add("post_obstacle_progress", goals >= 1,
            f"ground_truth_goals={goals}/4 (obstacle test may require waiting for release)")
    else:
        raise ValueError(f"unsupported T6/T7 scenario: {scenario}")
    return checks


def run_one(
    webots: Path, scenario: str, duration_s: float,
    place_s: float, release_s: float, rendering: bool,
    bundle_dir: Path | None, stamp: str,
) -> list[dict[str, str]]:
    root_results = PROJECT_ROOT / "results"
    before = {p.resolve() for p in root_results.glob("run_*/mcl.csv")}
    env = os.environ.copy()
    env.update({
        "CMPE185_AUTO_SCENARIO": scenario,
        "CMPE185_AUTO_DURATION_S": f"{duration_s:g}",
        "CMPE185_AUTO_BLOCKER_PLACE_S": f"{place_s:g}",
        "CMPE185_AUTO_BLOCKER_RELEASE_S": f"{release_s:g}",
        "CMPE185_MCL_INITIALIZATION_MODE": "nominal",
        "CMPE185_TEST_HOME_LEG": "1" if scenario == "home_leg" else "0",
    })
    command = [str(webots), "--stdout", "--stderr", "--batch", "--mode=fast"]
    if not rendering:
        command.append("--no-rendering")
    command.append(str(WORLD))
    print(f"[TASK67] Running {scenario} (maximum simulation time: {duration_s:.0f}s)", flush=True)
    with installed_task1_test_supervisor():
        try:
            completed = subprocess.run(
                command, cwd=PROJECT_ROOT, env=env, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True,
                timeout=max(240.0, duration_s * 3.0),
            )
            output, exit_code = completed.stdout or "", completed.returncode
        except subprocess.TimeoutExpired as exc:
            output = (exc.stdout or b"")
            if isinstance(output, bytes):
                output = output.decode("utf-8", errors="replace")
            output += "\n[TASK67] Webots wall-clock timeout; stopped by runner\n"
            exit_code = 124
    mcl_path = newest_new_file(root_results, "run_*/mcl.csv", before)
    run_dir = mcl_path.parent if mcl_path else None
    if run_dir is None:
        failure_dir = root_results / "scenario_launch_failures"
        failure_dir.mkdir(parents=True, exist_ok=True)
        stdout_path = failure_dir / f"task67_{scenario}_{stamp}.txt"
    else:
        stdout_path = run_dir / "console.txt"
    stdout_path.write_text(output, encoding="utf-8", errors="replace")

    evaluation_path = run_dir / "evaluation.csv" if run_dir else None
    student_path = run_dir / "student.csv" if run_dir else None
    eval_rows = read_rows(evaluation_path)
    student_rows = read_rows(student_path)
    rows = summarize_task67(scenario, eval_rows, student_rows, output)
    if exit_code:
        rows.append({"scenario": scenario, "check": "webots_exit",
                     "pass": "false", "notes": f"Webots exit code={exit_code}; {stdout_path}"})
    if bundle_dir is not None:
        for path in (stdout_path, evaluation_path, student_path, mcl_path,
                     run_dir / "student.manifest.json" if run_dir else None,
                     run_dir / "last_no_path.json" if run_dir else None,
                     run_dir / "last_no_path_grid.csv" if run_dir else None):
            if path is not None and path.exists():
                name = "console.txt" if path == stdout_path else path.name
                shutil.copy2(path, bundle_dir / f"{scenario}_{name}")
    for row in rows:
        print(f"[TASK67] {scenario}/{row['check']}: "
              f"{'PASS' if row['pass'] == 'true' else 'FAIL'} ({row['notes']})")
    if run_dir:
        print(f"[TASK67] Run folder: {run_dir}")
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--webots", help="Webots executable; required unless WEBOTS_HOME/PATH resolves")
    parser.add_argument("--rendering", action="store_true", help="Keep graphics enabled")
    parser.add_argument("--scenario", choices=("all", "mission", "obstacle", "home_leg"), default="obstacle")
    parser.add_argument("--duration", type=float, default=720.0,
                        help="Maximum simulation seconds per trial; default 720")
    parser.add_argument("--blocker-place", type=float, default=10.0,
                        help="Time to insert blocker on the planned left-corridor route")
    parser.add_argument("--blocker-release", type=float, default=140.0,
                        help="Time to park blocker again")
    parser.add_argument("--bundle-results", action="store_true",
                        help="Copy each trial's CSVs and stdout into one ZIP bundle")
    parser.add_argument("--skip-unit-tests", action="store_true")
    parser.add_argument("--skip-webots", action="store_true")
    args = parser.parse_args(argv)
    if args.duration <= 0 or not 0 <= args.blocker_place < args.blocker_release < args.duration:
        parser.error("Require duration > blocker-release > blocker-place >= 0")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bundle_dir = (PROJECT_ROOT / "results" / "task67_bundles" / stamp) if args.bundle_results else None
    if bundle_dir:
        bundle_dir.mkdir(parents=True, exist_ok=True)
    rows: list[dict[str, str]] = []
    if not args.skip_unit_tests:
        completed = subprocess.run(
            [sys.executable, "-m", "unittest", "discover", "-s", "tests", "-v"],
            cwd=PROJECT_ROOT,
        )
        rows.append({"scenario": "offline", "check": "unit_tests",
                     "pass": str(completed.returncode == 0).lower(), "notes": "unittest discover"})
    if not args.skip_webots:
        webots = find_webots(args.webots)
        if not webots:
            rows.append({"scenario": "launcher", "check": "find_webots", "pass": "false",
                         "notes": "Webots not found; pass --webots PATH"})
            print("[TASK67] Webots not found; pass --webots PATH")
        else:
            print(f"[TASK67] Webots binary: {webots}")
            scenarios = ("mission", "obstacle") if args.scenario == "all" else (args.scenario,)
            for scenario in scenarios:
                rows.extend(run_one(
                    webots, scenario, args.duration, args.blocker_place,
                    args.blocker_release, args.rendering, bundle_dir, stamp,
                ))
    summary_dir = bundle_dir or (PROJECT_ROOT / "results" / "task67_suites" / stamp)
    summary_dir.mkdir(parents=True, exist_ok=True)
    summary_path = summary_dir / "task67_summary.csv"
    with summary_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=("scenario", "check", "pass", "notes"))
        writer.writeheader()
        writer.writerows(rows)
    print(f"[TASK67] Summary: {summary_path}")
    if bundle_dir:
        zip_path = Path(shutil.make_archive(str(bundle_dir), "zip", root_dir=bundle_dir))
        print(f"[TASK67] Share this ZIP: {zip_path}")
    return 0 if rows and all(row["pass"] == "true" for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
