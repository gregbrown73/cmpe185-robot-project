# T10 seed 3/4 follow-up: held goal handoff and heading-sensitive wall echoes

This revision builds on `T10_SELECTIVE_REVERSION_REVIEW.md` and the
selective-rollback project. It is a focused candidate fix, not a verified
live Webots result.

## Observed results from the Nov 30, 2026 uploaded runs

- Seed 3: the Supervisor recorded arrival at A, and the student estimate was
  approximately 0.054 m from A. MCL remained `LOCALIZING` with 210 recovery
  observations, 7.606 m of accumulated translated evidence, a compact position
  cluster (~0.106 m), and a measurement score of 0.573. The 0.65 minimum
  score in provisional goal handoff prevented advancing to B. It subsequently
  stayed in `route_waiting`. This is not evidence of a physical collision.
- Seed 4: A was reached, then A* requested 61 route invalidations and 62
  replans while heading toward B. Its position error rose to ~0.14 m and
  heading error to ~0.22 rad. The provisional obstacle layer contained
  scattered map cells inconsistent with the single red blocker, and the
  route repeatedly disappeared while waiting for blocked-route retry.

## Changes

1. **Bounded goal arrival exception:** Once the route is exhausted, a global
   uncertain-start robot that has sustained independent multi-view evidence,
   a compact dominant cluster, a positive competitor score margin, and an
   estimated distance <= 0.075 m may use a *0.55* measurement score for the
   existing two-second goal latch. Ordinary goal handoff, initial cautious
   entry, confirmed TRACKING, kidnapped recovery, and final HOME completion
   do **not** receive this exception.
2. **Pose-heading uncertainty wall filter:** Only the unconfirmed/provisional
   LiDAR obstacle layer checks whether a recorded hit would align with a
   known wall after a modest plus/minus 0.22-radian change in estimated yaw.
   An explainable wall hit is not inserted as a dynamic A* obstacle. The
   original trusted T7 obstacle layer is unchanged, and the normal near-wall
   exclusion and static range checks still apply. A synthetic Webots-map
   fixture verifies that the red movable block remains detectable.
3. All experiments and nominal navigation settings remain unchanged:
   200 particles, 40 MCL LiDAR beams, maximum normal cruise, known-map MCL/A*,
   SLAM with its separate learned grid, and seed-based 50-trial comparison.

## Why the cyan LiDAR dots may be displaced

The display plots robot-frame LiDAR hits through the **estimated** robot pose.
At a 2-m return, a 0.22-radian heading error alone can shift the projected
endpoint by about 0.44 m. Thus a misaligned cyan wall does not prove that the
static map cells or the LiDAR coordinate convention are wrong. The uploaded
logs directly show MCL heading disagreement near the seed-4 stall. This
revision reduces the resulting false obstacle classifications; it does not
claim to solve all MCL heading drift.

`evaluation.csv` records Supervisor pose **for scoring and debugging only**.
The controller does not receive this ground truth.

## Verification and next steps

- 371 Python unit/regression tests passed; static validation passed;
  deterministic baseline completed all 4 goals without collisions.
- The 50-trial dry-run still uses seeds 1-5, four required scenarios for the
  odometry baseline and student MCL+A*, plus nominal and blocked-route only
  for the separate SLAM extension. No occupancy-mapping method is included.
- Webots acceptance is **not yet confirmed**. Retest with:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

On a failure, preserve the run's `evaluation.csv`, `mcl.csv`, `student.csv`,
`goal_handoff_debug.jsonl`, and `provisional_obstacle_debug.jsonl`.

Once satisfied with live behavior, collect the full, nonrendered matrix:

```cmd
py tools\run_task10_matrix.py --include-slam --execute
```
