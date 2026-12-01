# T5/T7: more accurate map, narrow obstacle detours, and cleaner particle view

## Why the change

In the November 29 Webots test, a 0.45 m red block in the 1.2 m central
corridor repeatedly produced `NO_PATH`, even while the MCL estimate remained
in `TRACKING`. The original 0.10 m A* grid cannot reliably represent the
narrow, physically traversable gap between the red block and the inflated
static walls. Merely reducing dynamic inflation to 0.07 m **on that coarse
grid** allowed a simulated route only ~0.025 m from the real box -- less than
the 0.037 m e-puck body radius -- and is unsafe. That coarse-grid shortcut is
NOT used here.

## Two static occupancy grids (same physical geometry)

- `maps/building_map.csv` / `.yaml` remains the historical 80 x 60, **0.10 m**
  MCL/localization grid. The existing MCL scan matching, particle count,
  thresholds, state machine, and kidnapped-recovery policy are unchanged.
- `maps/building_map_fine.csv` / `.yaml` is a **160 x 120, 0.05 m** grid
  generated from exactly the same static wall and wooden-crate geometry.
  The A* planner and the single Webots student display use this finer grid.
- Run `py tools/generate_map.py` to regenerate **both** occupancy CSVs.
- The two crate centers are shifted only slightly for better cell alignment:
  upper-left `(-1.65, 2.375)` m, right corridor `(3.225, 0.25)` m.
  Each crate remains the same physical 0.30 x 0.22 x 0.30 m WoodenBox model.

## Temporary obstacle behavior

- Static walls and crates retain **0.20 m inflation** for A*.
- Confirmed LiDAR dynamic-obstacle cells are projected from the 0.10 m
  observation map into the 0.05 m planning map.
- Dynamic-obstacle inflation is **0.08 m**, separately configurable via
  `controller.temporary_obstacle_inflation_m`. It remains larger than the
  e-puck body radius (0.037 m); original emergency LiDAR stop / release
  distances remain unchanged.
- A controlled offline regression places a full-size (0.45 x 0.45 m)
  red-blocker footprint in the central corridor, checks the A* detour, then
  samples **all smoothed segments** against the actual physical obstacle.
  This test passes with at least 0.075 m clearance from the box surface to
  the robot's center. Actual Webots behavior still requires testing.
- If no path exists, the controller stops. For troubleshooting it saves
  `results/run_.../last_no_path_grid.csv` (0=free, 1=static margin,
  2=temporary margin) and `last_no_path.json` (pose, goal, clearances).
  These are refreshed when the failed plan's goal/obstacle version changes.

## MCL particle display

- When MCL is **verified TRACKING** with confidence >=0.95, the student
  display draws at most approximately 60 of the 300 orange particles.
- During `LOST`, `LOCALIZING`, or unconfirmed `CAUTIOUS` navigation, all 300
  orange particles remain visible, so ambiguous hypotheses aren't hidden.
- The filter still **retains all 300 particles internally**. This change does
  not lower kidnapped-recovery acceptance thresholds or pretend that the
  particle distribution has mathematically collapsed to one dot.

## Test in Webots

From the project root, run only the dynamic obstacle scenario:

```cmd
py tools\run_task67_scenarios.py --scenario obstacle --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Observe whether A* finds a route around the middle blocker without collision.
If the robot waits, upload the run folder including `last_no_path_grid.csv`
and `last_no_path.json`. For T5, manually press `K` once after TRACKING and
confirm that cautious navigation, if triggered, continues updating MCL.

The old deterministic baseline trace, historical Webots logs, and the baseline
result files are retained unchanged for comparison. Since this release moves
the stationary crates by a few centimeters, new deterministic CSVs can differ
slightly from previous runs even if the mission-level results are the same.
