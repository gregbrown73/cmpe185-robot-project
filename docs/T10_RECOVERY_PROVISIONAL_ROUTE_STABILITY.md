# T10 live-suite follow-up: provisional uncertain-start navigation and dynamic replan stability

## Input evidence

Reviewed the uploaded `run_20261130_022123_477160_p16444.zip` (three Webots
trial logs with the following cases):

| Case | Recorded result | Notes |
| --- | --- | --- |
| nominal_t01_full_student_method | A and B reached at t=156.288 s | 0 collisions, final position error 0.091 m; 52 route versions by Goal B. |
| uncertain_start_t01_full_student_method | Stopped with localization_exhausted at t=85.952 s | Estimated error fell from approximately 4 m to 0.20 m; MCL remained LOCALIZING with a dominant posterior but weak inter-mode LiDAR score margin. |
| blocked_route_t01_full_student_method | User stopped at t=35.2 s | 0 goals, 0 collision episodes, 2.53 m of ground-truth travel; **159 route replans**. The interrupted run is not a proven permanent stall, but replan churn is excessive. |

## Changes

1. **Uncertain-start limited navigation:** `CautiousNavigationGate` allows a
   *provisional* route from a compact dominant hypothesis after substantial
   translated evidence (at least 1.50 m, at least 35 observations, scan score
   >= 0.60, rival score margin >= -0.015). Three consecutive stable new
   observations are needed for this *extended global-start-only* path. These
   conditions are stricter in movement/observation history than initial
   cautious mode, and the controller still drives at <=0.035 m/s and checks
   LiDAR for safety. Recovery remains LOCALIZING and can be demoted if scans
   or pose consistency degrade. This is **not** a claim of verified global
   localization, and it can still choose an incorrect aliased location.
2. **Kidnapped separation:** The extended gate is deliberately disabled for
   loss-triggered/kidnapped recovery, which retains the normal strong scan
   discrimination requirement.
3. **Dynamic-route replan stability:** Confirmed dynamic occupancy may still
   invalidate A*, but a second replacement is limited to one per 0.85 simulated
   seconds. If a newly updated occupancy grid invalidates the route before the
   next allowed replan, wheel speed commands are set to zero, not sent down
   an unsafe route. The gate immediately releases the hold when the route is
   clear. Existing emergency LiDAR braking remains enabled. No corridor- or
   goal-specific preference is encoded.
4. **Experiments unchanged:** MCL uses 200 particles/40 beams; all existing
   nominal planning, seeded trials, two-goal smoke stopping, SLAM/mapping,
   and baseline systems are retained. Final T10 remains 40 required trials
   plus 10 SLAM extension trials (no occupancy-mapping experiment group).

## Test on Windows CMD

With Webots closed, from the extracted project root:

```cmd
py tools\run_checks.py --full --baseline && py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start blocked_route --methods full_student_method
```

Both scenarios automatically stop after A and B or a bounded failure/timeout.
Please inspect the *actual* Webots behavior, trial `stop_reason`,
`smoke_results.csv`, `student.csv`, `mcl.csv`, and `evaluation.csv`.
Do not use shortened smoke results in the final T10 data matrix.

## Validation boundary

Offline unit regressions, static validator, and deterministic baseline can
verify code structure and safety-state behavior. They cannot demonstrate
uncertain-start global localization reliability or dynamic-obstacle traversal
in Webots. Follow with real rendered smoke results before running all 50
unattended comparison trials.
