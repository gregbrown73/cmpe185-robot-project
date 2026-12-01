# T9 live scenario review and mapping-popup startup adjustment

Review of the user-supplied `task10_suites.zip` from November 29, 2026.
This document summarizes the evidence; it does not claim additional Webots
validation or changes to the MCL recovery algorithm.

## What the uploaded live trials actually show

- **Nominal / full_student_method (seed 185):** successful ordered 4/4 mission;
  student reported completion, ground truth agreed. Completion time 362.432 s;
  path 24.036399 m; position RMSE 0.070205 m; zero collision episodes.
- **Uncertain start (seed 185):** no goals. The initial ground-truth pose
  `(2.00, 1.65)` differed substantially from the initialized estimate;
  localization never reached confirmed TRACKING. Recovery ended in
  `localization_active_exhausted`, stationary from approximately 156 s until
  the run ended at 508.224 s. The final position error was about 1.53 m.
- **Blocked route (seed 185):** ground truth registered all 4 goals, zero
  collision episodes, position RMSE approximately 0.06138 m; controller
  reported only 3 goals and no mission completion when the run ended at
  378.496 s. The last world position was approximately 0.198 m from HOME,
  just inside the Supervisor's 0.20 m tolerance; the last estimated position
  was approximately 0.217 m from HOME, just outside the controller's
  0.20 m goal tolerance. Its final state was `drive` with a nonzero drive
  command. This run may have completed shortly afterward if not stopped;
  do not label it an inherent navigation stall from this data alone.
- **Kidnapped robot (seed 185):** the K event was applied at 25.024 s.
  The estimator briefly incurred a 3.60 m position discrepancy immediately
  after teleportation but became geographically accurate soon after.
  Despite the accurate estimate, MCL remained unconfirmed; it used
  CAUTIOUS navigation and ultimately stopped at
  `localization_active_exhausted` with no mission goals, ending at 411.520 s.
  This is a recovery-acceptance/evidence-gate issue, not merely a numerical
  pose-estimation-error issue. Avoid declaring confirmed TRACKING based only
  on one good scan or lowering confidence safeguards indiscriminately.

The three unsuccessful runs ended before the configured 900 s duration.
Some were stopped manually. Exit code 0 does not establish full-duration
scenario completion; retain all observations and mark early/interrupted
outcomes in the T10 report.

## Why the mapping popup did not appear

Both the original project configuration and the T9/T10 runner disabled the
mapping extension. In particular, `run_task10_matrix.py` intentionally sets
`CMPE185_MAPPING_MODE=off` and `CMPE185_MAPPING_WINDOW=0` so comparisons test
only the original required MCL/static-map system. The screenshot therefore
shows the correct original student MCL display, not evidence of a broken Tk
viewer.

**Change in this update:** ordinary interactive configuration now defaults
`mapping.mode` to `occupancy_mapping`; this starts the independent viewer
when the Webots controller actually runs. Opening a paused world or clicking
on the 3D scene cannot run Python by itself; press Play if simulation is
paused. For SLAM, set `mapping.mode` to `slam` and restart at HOME.
The odometry-only baseline automatically skips occupancy mapping; T9/T10
runs still explicitly disable it. Regression test runs suppress GUI popups.

The viewer process now writes diagnostics to
`results/run_<...>/mapping/popup.log`, with a terminal warning if it exits.
Use `py -m tkinter` in Windows CMD to check Tk support if it does not open.
The popup is separate from the original Webots MCL/static-map display.

## Next Webots validation

1. Open `worlds/cmpe185_indoor_delivery.wbt` and start simulation with the
   default `mapping.mode=occupancy_mapping`. Confirm the second independent
   popup appears, updates as the robot moves, and saves learned-map files.
2. Change the configuration mode to `slam`, restart Webots from HOME, and
   test A/B/C/HOME using only the learned map. No kidnapping is expected.
3. When investigating uncertain-start or kidnapped MCL, use one focused
   scenario run with rendering and allow it to reach an explicit terminal
   recovery state. Do not treat exhausted recovery as a successful scenario.
4. Rerun blocked-route with enough time to pass the controller's HOME goal
   tolerance, then inspect `GOAL_REACHED HOME` and `MISSION_COMPLETE` events.

The uploaded snapshot contains no live Webots occupancy mapping or SLAM
trial. The offline small-room SLAM tests do not prove real-world success.
