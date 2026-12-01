# T10 uncertain-start localization: crate/free-ray consistency fix

## Evidence (November 30, 2026)

Source: user-provided `results(1).zip`, especially
`run_20261130_085139_729550_p8304` (seed 1, `uncertain_start`).

- Supervisor start was approximately `(2.00, 1.65, -0.90)` (upper-right room).
- MCL's initially ranked hypotheses included approximately `(-1.95, +1.60, -0.98)` and `(+1.95, +1.60, -0.98)`.
- After around 77.4 simulated seconds MCL entered `TRACKING` in the wrong left room.
- At the end of the interrupted run, the estimated pose was about 4.0 m from ground truth and the controller was waiting for a path.
- The two static wooden crates **are** represented in `maps/building_map.csv` and `maps/building_map_fine.csv`; the red movable blocker is not.

## Root cause addressed

The previous LiDAR likelihood rewarded observed scan **endpoints** close to
occupied map cells. A mirror pose could match all the observed endpoints even
when a known static crate would have blocked a measured ray closer to the
robot. Such a pose could accumulate particle mass and eventually be called
`TRACKING` despite a strong global-position error.

## Changes

1. `StudentLocalizer._recovery_measurement()` checks whether the free segment
   *before* each observed return crosses static occupancy. Each contradicted
   ray penalizes a global recovery candidate, with a 0.22 m endpoint tolerance
   to limit false positives from map/sensor discretization.
2. Global candidate proposals undergo fine pose refinement before free-ray
   rescoring, so the best room is not penalized just because its discretized
   heading was several degrees away from the actual pose.
3. Initial `global_free_space` localization requires at least 0.65 m of
   translated evidence and 15 translated observations before declaring fully
   trusted `TRACKING` (while leaving nominal MCL and kidnapped-specific gates
   otherwise unchanged).
4. Local MCL particle scoring, A* planning, T7 obstacle handling, baseline
   waypoints, SLAM, 200 particles, and 40 beams are preserved. No Supervisor
   truth or per-goal special-case route is used by the robot.

## Validation

- Targeted test demonstrates that the provided upper-right start and its
  upper-left mirror have essentially identical endpoint likelihood, while
  free-ray scoring distinguishes the crate contradiction.
- A further test confirms global candidate heading refinement retains the
  actual room and reduces the wrong mirrored candidate score.
- The full offline suite passes 293 tests; static project validation passes.
- The deterministic 23-waypoint baseline independently completed 4/4 goals,
  with no collisions in the offline checker.
- The exact Webots uncertain-start case has **not yet been rerun** with these
  changes. Other global aliases can remain if their scans are genuinely
  indistinguishable. Do not claim that this fixes every seed.

## Suggested live verification

Run from project root on Windows CMD:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method
```

Watch that a high particle confidence in the wrong room no longer leads to
trusted `TRACKING`. The robot should remain in information-seeking localization
until it observes distinguishing geometry, and should only navigate to A/B
once the estimated pose is supported. Save the suite folder and logs if it
still stalls or enters `TRACKING` in the wrong room.

Full comparison remains 40 baseline vs MCL+A* trials plus 10 SLAM trials,
seeds 1--5. Interrupted smoke runs are not official mission successes.
