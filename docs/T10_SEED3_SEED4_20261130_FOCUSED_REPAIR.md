# T10 uncertain-start seeds 3 and 4: focused live-log repair

This revision starts from `T10-seed3-seed4-cautious-continuity-fix` and changes only `controllers/project_starter/cautious_navigation.py`, test coverage, and this note. The required baseline, original A*, controller motor speed, SLAM, 200-particle/40-beam MCL, static occupancy map, scenario seeds, and 50-trial matrix remain unchanged.

## Actual Webots observations

The uploaded `results(20261130-191553).zip` contains two uncertain-start runs:

- **Seed 3** (`run_20261130_111300_681807_p39920`): stopped at simulated time **218.176 s** because localization recovery exhausted. Reached **0 goals**, no recorded collisions. While traveling toward A, provisional tracking was dropped at **74.496 s** when a single new measurement scored **0.54909**, compared with the mature continuation floor of **0.55000**. Its subsequent measurement recovered above the floor, but reentry required a much stricter 0.85 scan score. MCL remained spatially compact, and the final ground-truth position error was ~0.148 m; those Supervisor measurements are used here for diagnosis ONLY.
- **Seed 4** (`run_20261130_111442_487727_p19896`): reached A according to evaluation, with final position error ~0.078 m and no collisions. The run ended at **104.704 s**, with no stop marker (treat as interrupted, not a clean unattended completion). The controller stayed on A (`route_waiting`) because `goal_handoff_debug.jsonl` repeatedly reported `insufficient_evidence:poor_scan_match`: MCL's raw scan score was **0.67253** while provisional goal handoff required **0.80**, even though the mature cautious-navigation gate continued to accept that pose.

## Changes and safeguards

1. **Seed 3:** A pre-established, mature, global-start cautious track can ignore up to **two consecutive distinct** LiDAR measurements within **0.035** below its existing scan-continuation floor. This is counted per actual new observation, not per 32 ms controller step. Any materially poorer scan, a third weak observation, a different recovery epoch, a strong competing mode, or unexplained pose jump still revokes provisional movement. A weak scan cannot **enter** cautious mode. The distinct state `provisional_compact_mode_scan_grace` appears in MCL debug logs.
2. **Seed 4:** Intermediate-goal provisional handoff can accept raw score **0.65 or higher** only when there are at least **2 m** of translated evidence, **60** recorded observations, recovery evidence marked ready, a competing-pose margin of at least **0.025**, and all existing compactness, high-probability, global-initialization, recovery-active, goal-radius, and cautious-mode gates. Other provisional handoffs still require **0.80**. This never promotes MCL to `TRACKING`, never permits a provisional final HOME completion, and never provides the shortcut to nominal-start kidnapping recovery. The route-exhausted handoff still requires a sustained arrival hold.

No Supervisor coordinates, evaluation goal counter, or ground-truth pose are accessed by the student controller.

## Verification and limits

Offline tests replay the actual controller-side score, hypothesis, pose-cluster, and goal-distance values. They also test multiple weak scans, strongly inconsistent scans, kidnapping, premature handoff, and final HOME exclusions. The full test suite, static validator, and deterministic baseline must pass before release.

**Webots remains unverified for this revision.** Retest seeds 3 and 4 first; do not merge these results into the frozen 50-run dataset, and do not assume the new guards guarantee successful global localization. If seed 3 still gets stuck after reaching the upper-left room, inspect new MCL state transitions and `student.csv` replan/avoidance columns before changing route geometry.

## Windows smoke tests

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

Official full-length collection (after live checks):

```cmd
py tools\run_task10_matrix.py --include-slam --execute
```
