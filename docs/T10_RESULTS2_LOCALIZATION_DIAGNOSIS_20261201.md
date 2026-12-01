# T10 results(2) localization diagnosis - 2026-12-01

This note summarizes the 16-run headless smoke batch from the user-supplied
`results(2).zip`. Ground-truth evaluation data was used only offline to diagnose
failures; no Supervisor pose or evaluator signal is exposed to the robot.

## Batch result

All 16 quick A+B smoke trials failed, but for several different reasons.

- `uncertain_start`, seeds 1-4: all four controller processes hit the same
  `TypeError` in `CautiousNavigationGate.update` when
  `recovery_competitor_score_margin` was present but `None`.
- `nominal`, seeds 1 and 4: the MCL estimate was still geometrically accurate
  when all 200 TRACKING particles were rejected by a tiny map-footprint sweep
  near a cell boundary. That caused an unnecessary map-wide recovery.
- `nominal`, seeds 2 and 3: scan agreement degraded while the particle cloud
  stayed extremely tight around a drifting pose. The unconditional tracking
  robust-beam mask could preserve the beams that agreed with the drifting pose,
  reducing the evidence available to correct it.
- `blocked_route`, seeds 2 and 3: a similar scan-loss path occurred; seeds 1
  and 4 remained TRACKING but still did not complete A+B, indicating a separate
  dynamic-route issue not addressed by this localization-only patch.
- `kidnapped_robot`, seeds 1 and 2: final pose accuracy was good but navigation
  stalled before A+B. Seeds 3 and 4 remained genuine difficult/incorrect
  recovery cases. The kidnapped acceptance thresholds are intentionally not
  relaxed in this patch.

## Changes in this revision

1. Treat a missing/`None` competitor score margin as unavailable evidence
   instead of converting it directly with `float(None)`.
2. Add a bounded TRACKING particle boundary hold, analogous to the existing
   recovery-mode boundary guard. It only applies when every prior particle pose
   is map-valid, the state is already TRACKING, each blocked odometry step is
   <= 0.02 m, and total held translation is <= 0.08 m.
3. Use the 75% robust tracking LiDAR subset only while the independent dynamic
   obstacle layer already has a confirmed obstacle. Otherwise normal TRACKING
   uses all selected static-map scan evidence, preventing a drifting pose from
   selecting only the beams that support itself.
4. Log whether the robust scan is active and the cumulative tracking-boundary
   hold count/distance.

The robot still uses only assignment-permitted encoder odometry, 2D LiDAR,
static map data, destination coordinates, and robot/map parameters. Supervisor
truth remains evaluation/debug-only.
