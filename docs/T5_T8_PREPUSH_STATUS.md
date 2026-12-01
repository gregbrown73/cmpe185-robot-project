# T5-T8 implementation snapshot and pre-push checklist

**Snapshot:** November 29, 2026. This document describes the current code,
not the historical task-by-task decisions in `TASK_LIST.md`.

## Implemented in this milestone

| Task | Implementation | Evidence and remaining qualification |
|---|---|---|
| **T5: MCL runtime and kidnapped recovery** | Particle filter state/diagnostics, global scan matching, multiple recovery hypotheses, wall-footprint filtering, active information-seeking, cautious navigation, and bounded confirmation of a recovered pose | Unit and controller regressions pass. *Known issue:* after some teleportations a geometrically aliased but incorrect pose may be confirmed; other runs recover correctly. Do not characterize kidnapped recovery as reliable across all trials. |
| **T6: Dynamic route management** | A* route manager for A -> B -> C -> HOME; event-based replanning from estimated pose, path-progress display, blocked/unreachable handling, optional shorter-route replacement | Static and dynamic route tests pass; focused C-to-HOME Webots observations demonstrated the lower passage. |
| **T7: Dynamic obstacles** | LiDAR-confirmed temporary occupancy, local safety, limited escape when the start lies inside inflation, replan on newly obstructed route, stale-obstacle clearing | Tests check static-vs-dynamic occupancy, physical clearance, invalid starts, and obstacle detections. Some manual red-blocker placements can still produce `waiting_for_path`, and a live test is needed for each geometry. |
| **T8: Integration** | One combined student display, `full_student_method` default, `mcl_only` and `odometry_baseline` alternatives, per-run logging and Supervisor evaluation, localization-to-route handoff | Simulated-controller tests cover all three modes. T9/T10 repeatable experiments are not yet complete. |

The red crate/movable obstacle is *not* in the static map. The two small
wooden crates are static. A* uses `maps/building_map_fine.yaml` (5 cm cells)
with 0.20 m nominal wall clearance, 0.10 m optional narrow-passage wall
clearance and 0.08 m dynamic obstacle clearance. MCL uses the tested 10 cm
map. The original baseline results are retained under `results/archive/`.

## Deliberately deferred

- **False recovered `TRACKING` pose:** In at least one uploaded Webots run,
  the robot declared `TRACKING` in the wrong corridor (about 4 m position
  error). We tightened the kidnapped-recovery evidence gate, but subsequent
  tests have shown both correct and incorrect outcomes. Do not weaken the
  localization threshold or claim that the issue is resolved without a
  repeated ground-truth comparison.
- **T9/T10:** Multiple seeded Webots runs with ground-truth RMSE, collision
  counts, mission success, route length and recovery time. The user-stopped
  experiments are exploratory evidence, not completion of the trial matrix.
- **Simulation speed:** Webots `--mode=fast` is already used for automated
  runs; its actual wall-clock speed is limited by host computation. Robot
  linear/angular speeds and safety thresholds are not multiplied to emulate
  a faster simulation.

## Regression cleanup

Eight overlapping or obsolete cases were removed (207 -> **199** complete
unit/integration tests). Examples: the unused second MCL display, repeated
HOME lower-route checks, duplicate cautious pose-jump checks, and duplicate
inflated-start escape checks. The distinct safety and recovery cases remain.

For quick local checks (currently **39 tests**, plus static validation):

```cmd
py tools\run_checks.py
```

For a **pre-push release check** (all 199 tests, static validation, and
baseline controller-in-loop simulation):

```cmd
py tools\run_checks.py --full --baseline
```

For a focused Webots HOME/obstacle check, reuse the existing runner rather
than running the full mission every time:

```cmd
py tools\run_task67_scenarios.py --scenario home_leg --skip-unit-tests --duration 180 --bundle-results --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Do not interpret the focused Python tests or deterministic simulation as
proof of successful kidnapped recovery in Webots. Finish with at least one
new real Webots normal/dynamic-obstacle run, verify logs go into
`results/run_.../`, and review `git status` / `git diff --cached --stat`
before committing. Generated new run folders are gitignored. Historical
archived baselines are intentionally preserved.
