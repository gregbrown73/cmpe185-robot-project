# T10 uncertain-start live result: blocker proximity and cautious-localization demotion

Review date: 2026-11-30. Source: uploaded `results(2).zip`, most recent `T10-crate-ray-localization-fix` project code.

## What the CSVs establish

- `run_20261130_091056_715532_p32028`, scenario `uncertain_start`, seed 1:
  - Started at `(2.0, 1.65, -0.9)`. No ordered goals reached. Zero recorded collision episodes.
  - Ground-truth path length: about 3.77 m. Final pose error about 0.042 m.
  - Entered provisional `CAUTIOUS` navigation at about 81 s. Pose error remained small while traversing toward the central corridor.
  - Near 143-144 s the robot was around `(0.01, 0.37)`; minimum LiDAR distance was about 0.14-0.15 m.
  - The localization scan score dropped from ~0.70 to ~0.648. Previously the cautious-mode continuation floor was 0.65, including while a transient obstacle was confirmed.
  - MCL still reported `LOCALIZING` and competitor score margin around 0.023 (below the 0.05 recovery margin), so the robot did NOT have sufficient evidence for full `TRACKING`.
  - The controller demoted from cautious mode, entered fallback turn, and then `localization_active_exhausted`; it ended with no commanded forward speed. There was no scored collision.
  - Numerous `BLOCKED`/`ROUTE_INVALIDATED` events during 98-106 s show provisional obstacle-map churn; this remains a follow-up risk.
  - The run exited without a stop marker (`missing_stop_marker`), so do not count it as a clean full-duration outcome.

- `run_20261130_091357_770272_p33836`, scenario `kidnapped_robot`, seed 1:
  - Official kidnapping triggered at 25.024 s; localization later recovered `TRACKING`.
  - Recorded goal progress was 1/4 by the 240 s smoke timeout, with zero collision episodes and approximately 0.08 m final pose error.
  - This does not demonstrate a successful two-goal smoke test or completed kidnapped mission, but it does document a recovery case.

## Isolated controller change

In `controllers/project_starter/cautious_navigation.py`, change only the *continuation* LiDAR score floor for an already-active provisional hypothesis in the presence of a confirmed LiDAR unexpected obstacle from 0.65 to 0.60. The unchanged initial admission score floor remains 0.85, regular continuation without a confirmed occluder remains 0.80, and very weak scans or competing modes still revoke cautious permission. This does **not** turn unconfirmed localization into trusted TRACKING and does not modify the baseline, SLAM, MCL update weights, temporary obstacle confirmation counts, or wheel safety logic.

The intent is to avoid losing an otherwise stable mode merely because a confirmed, non-map obstruction occludes static landmarks. It does not fix route-map churn; repeated route invalidation should be profiled if it persists after this retest.

## Verification

- `python tools/run_checks.py --full --baseline`: 294 regression tests passed; static validator passed; deterministic baseline reached all four goals without collisions.
- GUI/Webots live behavior remains **unverified** for this adjustment. Preserve the pre-fix logs for comparison.

## Suggested one-scenario retest

From the updated project root:

`py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method`

Watch for the robot reaching a safe detour around the red blocker while remaining in cautious mode, and eventual trusted localization. Do not regard `CAUTIOUS` or 0.04 m offline/ground-truth error as sufficient proof of trusted global localization. If the robot continues to circle or repeatedly invalidate paths, inspect `student.csv` replan events alongside MCL scores and live clearance; avoid lowering additional thresholds blindly.
