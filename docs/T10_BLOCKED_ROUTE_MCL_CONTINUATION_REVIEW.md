# T10 seed 3/4: blocked-route churn + cautious localization follow-up

## Status

This is a **candidate engineering fix**, not a verified live-Webots success. It builds on
`cmpe185-robot-project-default-SLAM-popup-seed4-review.zip`. It keeps the SLAM
startup default, interactive learned-map popup, experiment modes and seeds 1-5.

## What the uploaded results show

The provided `results(20261130-220115).zip` has two shortened
`uncertain_start/full_student_method` tests:

- Seed 4: Supervisor reached A (1/4), then localization recovery exhausted at
  266.368 simulated seconds. The student log contains **256** A* route-planning
  attempts, many marked `BLOCKED`. The last position error is about 0.235 m.
- Seed 3: Supervisor reached A (1/4), then localization recovery exhausted at
  296.384 simulated seconds. The student log contains **124** route-planning
  attempts, with the same route churn and cautious-state loss. Last position
  error is about 0.265 m.
- No recorded collision episode in either run. Neither test passed its A+B
  smoke target. Do not label a manual early stop or one reached goal as a pass.

During the seed-4 path toward B, temporary obstacle cells increased rapidly;
the raw LiDAR map-agreement score fell from ~0.86 near 100 s to ~0.40 near
120 s and ~0.31 near 140 s. This supports interacting blocked-route map
churn and localization-evidence loss, but does **not** prove which individual
LiDAR returns caused the bad score. We have no full raw scan recording to
replay the exact sensor geometry offline.

## Code changes

1. `route_manager.py`: `BlockedRouteRetryPacer` bounds the frequency of
   repeated **BLOCKED** A* replacement attempts (0.75 simulated seconds).
   It **does not delay safety invalidation or permit a stale route to drive**.
   The route remains empty and motors receive zero velocity while waiting.
   It automatically retries even if new LiDAR cells continue arriving. Initial
   plans, GOAL_CHANGED, PATH_INVALID and localization-recovery replans remain
   immediate. This is not the earlier abandoned throttle that left blocked
   driving targets active.
2. `project_starter.py`: calls this pacer only on a blocked-route replan;
   records the explicit `waiting_for_blocked_route_retry` state while the
   route is empty. Student CSV metrics and route version counting remain
   intact; do not mistake fewer replans for completed navigation.
3. `cautious_navigation.py`: increase the radius for excluding confirmed
   temporary-occluder LiDAR endpoints from 0.22 to 0.30 m. The existing
   requirements for at least ten unoccluded beams, a substantial unmasked
   fraction, and a confirmed surface remain. Raw MCL particle weighting,
   original global-recovery score, and strict TRACKING thresholds are
   unchanged. Demotion diagnostics now distinguish a weak LiDAR match from
   increased position spread or particle fragmentation.
4. `tests/test_t10_seed4_route_stability_followup.py`: seven checks covering
   safe zero-route waiting, automatic retry without starvation, immediate
   goal and recovery replanning, and bounded occlusion scoring.

The source continues to use only encoder/LiDAR/student map and configured
mission goals for navigation. Supervisor truth is evaluation-only.

## Offline verification

`python tools/run_checks.py --full --baseline`:
- 352 tests passed.
- Static validator passed.
- Original 23-waypoint deterministic four-goal baseline passed with no
  recorded collisions in that simulation.

The simulation runs above are **not** a Webots validation of these changes.

## Live validation: first run seed 4 and seed 3 with rendering

From the extracted project root in Windows CMD:

```
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
```

Each quick test requires A and B according to the Supervisor. In the new
student CSV, watch `replan_count`, `temporary_obstacle_count` and `mcl_state`;
look for `waiting_for_blocked_route_retry`. A 0.75-second pause is intentional;
a prolonged stall is not.

Keep full 50-trial data collection on hold until live tests confirm the
behavior. If they still fail, send the newest `results/task10_suites` folder,
and the per-run `mcl.csv`/`student.csv`/`evaluation.csv`. Do not loosen
localization confidence thresholds or hardcode route corridors based only on
these offline checks.

## Unchanged

- The world opened directly in Webots defaults to SLAM with its separate popup.
- SLAM plans using its learned grid, not the static occupancy grid.
- MCL continues at 200 particles and 40 LiDAR beams.
- Dynamic route clearance and emergency stopping are unchanged.
- T10: seeds 1,2,3,4,5; 40 baseline/MCL experiments + 10 SLAM-only nominal
  and blocked-route experiments. The occupancy-mapping extension is excluded
  from the T10 comparison.
