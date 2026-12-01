# T10 route and localization selective reversion - November 30, 2026

## Source comparison

This release starts with the last pre-regression **T10 two-goal smoke/auto-stop**
project, compares the recently failed T10 route/recovery changes, and uses
`cmpe185-robot-project-task5678.zip` as a reference for original T5-T8
behavior. It does **not** replace the whole project with T5-T8: the newer T9
scenario runner, seeded 50-trial matrix, mapping popup, persistent occupancy,
SLAM navigation, and two-goal smoke stopping are retained.

## Reviewed Webots runs

The user-supplied `run_20261130_015321_072353_p16920.zip` contains two
rendered smoke cases with seed 185:

- **Uncertain start** (initial physical pose 2.0,1.65,-0.9): ran to 207.584
  simulated seconds, 0 goals reached, 0 collision episodes, 4.736 m path,
  and final position error ~1.26 m. MCL remained `LOCALIZING` and exhausted
  its movement budget. The newly enlarged exploration/competitor weighting
  did *not* resolve the ambiguous pose.
- **Blocked route** (blocker at -2.2,0 placed at 12 seconds): user interrupted
  after ~94.9 simulated seconds, with 0 goals, 0 collisions, and ~0.116 m
  final localization error. At about 18 seconds the controller began
  repeatedly installing/invalidation of paths, reaching 77 replans and
  periodically displaying `planner_success` with no route. That indicates
  a planning-progress problem, *not* a localization failure. This was an
  interrupted run and not a completed 240-second acceptance trial.

`missing_stop_marker` is expected when Webots was manually interrupted
without allowing the test Supervisor to write a terminal stop record.

## Selectively reverted

- Removed the experimental **0.45 m** narrow-passage route advantage and
  restored the earlier **0.60 m** threshold. Static/dynamic safety margins
  themselves stay at 0.10 m minimum static and 0.08 m dynamic.
- Removed the experimental **1.0 s BLOCKED replan cooldown** that introduced
  repeated `planner_success`/no-route intervals. Original event-driven
  A* behavior is restored. This does not guarantee that all repeated
  invalidations are gone: live confirmation is still required.
- Restored **3-step exploration lookahead** and **24-action bounded budget**.
- Reverted exploration-only posterior floors and additional uncertain-start
  cautious-gating threshold. Original trusted MCL recovery criteria remain.
- Restored the reference T5-T8 **300 MCL particles / 60 LiDAR beams** for
  stronger hypothesis diversity and scan evidence, at a potential CPU cost.
  The user's maximum-speed robot controls are not changed.

- Fixed the focused smoke selector: explicit `--scenarios` / `--methods`
  now filter the seven-case quick suite, rather than being ignored.

## What this does NOT claim

- Earlier versions also had uncertain-start/kidnapped-recovery failures.
  The rollback is a lower-risk baseline, **not a proven fix** for symmetry.
- No complete real Webots mission was possible in this environment. The
  provided run data is evidence only for the failing version.
- Increasing particle and beam counts does not make the world distinguishable
  if two poses generate genuinely identical observations.

## Suggested fast live check

From the extracted project root, with Webots installed on Windows:

```cmd
py tools\run_checks.py --full --baseline && py tools\run_task10_matrix.py --quick --execute --rendering --scenarios nominal uncertain_start blocked_route --methods full_student_method
```

All quick cases stop at ordered goals A and B or on a trial stop condition.
The official 50-trial data collection remains unchanged and still uses
four-goal completion criteria. Do not freeze T10 data until the quick checks
have been inspected and the production settings are stable.
