# T10 uncertain-start recovery: scan-alignment correction (Nov. 30, 2026)

## Evidence reviewed

Reviewed the two interrupted/autostopped Webots smoke tests from
`results(20261130-230742).zip` (seeds 3 and 4). Both recorded **1/2** required
physical goals before `localization_exhausted`; neither had a recorded collision.
These are NOT successful 2-goal smoke trials.

| Signal | Seed 3 | Seed 4 |
|---|---:|---:|
| Ground-truth goals reached | 1 | 1 |
| Stop time (simulated seconds) | 253.184 | 245.184 |
| Final position error | 0.083 m | 0.208 m |
| Final heading error | 0.049 rad | 0.175 rad |
| Peak provisional obstacle cells | 26 | 25 |
| A* replans | 15 | 22 |
| Cautious navigation stopped | ~102.7 s | ~119.2 s |

Seed 3's post-goal pose remained close to ground truth but the cautious gate
revoked movement. Seed 4 also had a growing heading/position discrepancy near
corridor walls. The lost motion then became prolonged fallback rotation. This is
not proof of a LiDAR hardware malfunction; the visual LiDAR-overlay offset may
be caused by projecting returns through an incorrect estimated heading.

## Code change

During *already-established* global recovery, the localizer now allows a
small, robust scan-to-static-wall correction for its dominant recovery pose:

- Wait for >=18 translated observations and >=97% dominant posterior mass.
- At most one refinement attempt per three recovery observations.
- Evaluate candidate corrections within **2.5 cm in x/y** and **0.05 rad in
  heading**, and require a measurable map-agreement improvement after a
  penalty for departing from the encoder prediction.
- Score using the best ~70% of LiDAR return matches to limit the influence of
  shorter returns from the movable red box.
- Only accept collision-clear candidate poses, with a clear swept path when
  changing position. Never accept from a map-invalid starting pose.
- Do not change `TRACKING` acceptance criteria, the strict global search, the
  odometry baseline, the A* route planner, SLAM, or the default SLAM popup.

The `mcl.csv` log now includes `recovery_scan_alignment_count` (cumulative
accepted corrections) to allow checking whether this mechanism was active.
The correction is based only on robot LiDAR, odometry, and the supplied static
map used for MCL. No Supervisor pose or goal-progress telemetry is supplied to
the robot.

## Validation status

Offline regression tests and static project checks pass. Synthetic LiDAR
scans on the actual building map show reduced deliberately injected heading
error, including cases where the red block is visible. This is **not** a live
Webots success claim. The original failure may persist if the robot is already
on a map-invalid wall boundary, or if the score gain is insufficient.

## Commands

From Windows CMD in the extracted project root:

```
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

In `results/run_.../mcl.csv`, check whether
`recovery_scan_alignment_count` increases before a low-score demotion, and
compare position/heading RMSE to the previous runs. Treat the Supervisor's
physical A/B goal progress as the authoritative evaluation result. Avoid the
final 50-run dataset until the live behavior is assessed.
