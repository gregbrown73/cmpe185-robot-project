# T10 after the first 50 Webots trials: corrective update and seeds 1–5

## Source and status

Reviewed the user-supplied `results.zip`, especially
`results/task10_suites/20261130_024340/{trial_metrics.csv,matrix.json,*/record.json}`
and representative per-session `evaluation.csv`, `student.csv`, and `mcl.csv`.
This is the **pre-fix** data collected with seeds **185–189**; do not overwrite,
combine, or label these trials as the new seeds 1–5 dataset. All changes below
require new Webots acceptance testing. Offline regressions are not evidence
that trial success rates have increased.

## Old results: success counts

| Scenario | Odometry baseline | MCL + A* | SLAM extension |
|---|---|---|---|
| Nominal | 5/5 | 4/5 | 5/5 |
| Uncertain start | 0/5 | 1/5 | Not required |
| Blocked route | 0/5 | 4/5 | 5/5 |
| Kidnapped | 0/5 | 1/5 | Not required |

An RMSE computed for a failed stationary run is NOT a mission-success metric.
For example, the blocked-route odometry baseline has low position error but
never passed the blocker; the first kidnapped MCL success does not demonstrate
recovery reliability across the other four seeds.

## Issues identified from the actual logs

1. **Estimated-pose goal tolerance was too permissive.** The student advanced
   A while the evaluation Supervisor never registered A in two important failed
   runs. At closest approach, the nominal failure was ~0.233 m from real Goal A
   and the blocked-route failure was ~0.309 m away (required physical radius:
   0.20 m). A controller-side estimated-pose 0.20 m acceptance radius provides
   no margin for localization error.
2. **Student rotate-to-drive deadlock.** One failed nominal trial had almost no
   movement for ~160 seconds while rotating in place. Recorded heading errors
   were never within the old 0.055 rad rotation-exit threshold, but frequently
   entered the new 0.12 rad tolerance. This is not a corridor-specific fix.
3. **Recovery ambiguous despite dominant particle weight.** In several global
   starts and kidnappings, the highest posterior pose had near-unit mass but
   its map-LiDAR agreement was too close to a distant alternative for safe
   `TRACKING`. The robot then fell back to fixed-pattern exploration, sometimes
   exhausting its movement budget, or remained in cautious navigation.
4. **Cautious navigation does not equal globally confirmed localization.**
   Some kidnapped runs reached an accurate pose but could not satisfy the
   strict global recovery criterion. Do not lower the `TRACKING` gate solely
   to increase reported success.
5. **Dynamic route and safety stalls remain possible.** Repeated obstacle
   invalidation, provisional obstacle memory, and conservative route
   clearances can still prevent navigation. This patch does not assert those
   cases are fully resolved.

## Corrective code changes

- In `config/project_config.json`, set
  `controller.student_goal_acceptance_tolerance_m=0.10`, while keeping the
  **evaluation** ground-truth tolerance at 0.20 m. The odometry waypoint
  baseline is untouched. The student route manager now needs to physically
  approach closer *according to its estimate* before reporting any goal.
- In student A* mode only, use
  `controller.student_rotate_exit_heading_error_rad=0.12`; leave original
  baseline's `rotate_exit_heading_error_rad=0.055` unchanged. The rotation
  **entry** threshold is still 0.24 radians.
- Enable the existing **bounded** global LiDAR scan-match candidate refresh
  during MCL recovery. Refresh requires translated evidence and is limited
  to two events with up to four extra modes per refresh. It never injects
  Supervisor truth, changes SLAM's learned map, or declares success by itself.
- In active recovery **only when competing scan scores remain too similar**,
  allow information-seeking action evaluation against geographically distant,
  tiny-posterior hypotheses. This is a conservative sensing-choice heuristic
  and does **not** change their probabilistic weights or the localization
  acceptance thresholds. All proposed movements still require map footprint
  safety for every retained candidate, plus live front LiDAR checking.
- For final non-smoke uncertain-start and kidnapped trials, allow up to
  300 simulated seconds without translational progress before the stall
  watchdog fires (previously 180), unless the operator explicitly specifies
  `--stall-seconds`. Terminal recovery exhaustion and overall simulated-time
  termination still stop the trial automatically. Each required method in
  the same scenario gets identical limits.
- Full T10 runner defaults to **seeds 1, 2, 3, 4, 5**, with variant indices
  0, 1, 2, 3, 4. Each index selects validated initial, kidnapping, and
  blocker locations; both methods get matching physical conditions. The
  normal nominal blocker remains in position 1. Previously saved 185–189
  matrices are still eligible for `--resume` without changing their schedule.

## Experiment matrix and commands

**Required:** odometry baseline vs. full student MCL+A* across nominal,
uncertain-start, blocked-route, and kidnapped, with five trials each: 40.
**Extension:** SLAM only in nominal and blocked-route, five each: 10.
**Total: 50.** No occupancy-mapping experiment group. SLAM continues to plan
on its own LiDAR-learned map and starts with the configured HOME pose and
known delivery coordinates only.

From the repository root in Windows CMD:

```cmd
py tools\run_checks.py --full --baseline
py tools\run_task10_matrix.py --include-slam
py tools\run_task10_matrix.py --quick --execute --scenarios nominal uncertain_start blocked_route kidnapped_robot --methods full_student_method
py tools\run_task10_matrix.py --include-slam --execute
```

The second command is a 50-case **dry run** and should show seed=1 through
seed=5. The third performs four quick, two-goal, no-rendering smoke tests;
these are **not** T10 data. The fourth runs all 50 official, four-goal trials
unattended and without 3D rendering. The Supervisor stops on success, stall,
terminal localization exhaustion, or simulation-duration cap, with a separate
hard host-process timeout as a final backstop. Full Webots validation is
required before claiming the fixes improved the dataset.

## Recommended targeted observation if a failure persists

One rendered **uncertain-start** failure and one rendered **kidnapped** failure
would be most informative. Note whether (a) the physical robot safely travels
to a distinct LiDAR viewpoint instead of only rotating, (b) distant pose modes
remain visible, and (c) `TRACKING` is granted only after the pose actually
matches the room. For the blocked-route case, record whether the physical robot
enters the 0.20 m goal-radius before the student advances the mission counter.
None of these manual observations is needed before running the new smoke suite.
