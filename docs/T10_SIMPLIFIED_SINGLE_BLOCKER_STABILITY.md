# T10 simplified single-blocker stability experiment

This revision is a selective simplification based on comparison with the older
`tasksUpTill_11` snapshot and the rendered `results(4)` runs.

## Evidence that motivated the change

- Nominal seed 1 kept MCL position error around 1-3 cm but stalled after Goal A
  with repeated BLOCKED replans.
- Offline replay of the recorded temporary-obstacle points still produced a
  valid A* path to B. The live problem was repeated map-version changes while
  new LiDAR surface cells of the same red blocker were being confirmed.
- Coordinate-frame conversion and the main waypoint follower were not reverted;
  they were not the source of the observed regression.

## Simplifications

1. Normal MCL continues to use the full selected LiDAR scan. The newer dynamic
   beam mask remains disabled by default.
2. Recovery local scan alignment is disabled by default, restoring the older
   encoder + full-scan recovery behavior while retaining newer hypothesis and
   kidnapping safeguards.
3. Trusted T7 obstacle detection uses `single_cluster_mode`:
   - only the largest compact unexpected LiDAR component is considered;
   - scattered singleton wall ghosts cannot become planning occupancy;
   - after three scans the blocker shape is frozen for its TTL;
   - later views refresh the same blocker but do not expand it cell-by-cell or
     increment the planning-map version.
4. While localization is provisional/cautious, no provisional obstacle cells
   are written into the A* map. The existing local LiDAR emergency safety still
   prevents driving into a nearby object until localization is trusted.

This deliberately assumes the assignment's single movable red blocker. It does
not use Supervisor truth, GPS, evaluator output, or hard-coded blocker position.
All obstacle evidence still comes from robot LiDAR and the allowed static map.

## Validation

- 396 Python tests passed (run in three groups due execution-window limits).
- Focused `tools/run_checks.py --baseline` passed.
- Static project validation passed.
- Deterministic four-goal baseline passed with zero collision.

Live Webots behavior still requires validation.
