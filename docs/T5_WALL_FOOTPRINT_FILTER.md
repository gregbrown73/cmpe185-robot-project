# Task 5 — Wall-footprint validity for MCL

## Why

The original recovery search checked whether each *center point* occupied an
inflated map cell. Later odometry motion could drift a recovery hypothesis into
a wall; a free cell center alone also does not prove that the robot body fits.
The robot is a disk in the 2D localization map, not a point.

## Change

- `OccupancyGrid.footprint_clear(x, y, radius_m)` measures the shortest
  distance from the robot center to each nearby occupied **cell rectangle**.
  A pose is invalid when the disk overlaps a wall or crosses the map boundary.
  Free poses close to walls are retained when their full disk fits.
- `footprint_path_clear(...)` samples the *entire* proposed translation, not
  only its endpoint, to avoid moving particle hypotheses through map walls.
- The MCL radius comes from `config/project_config.json`:
  `robot.body_radius_m` (currently 0.037 m). The existing 0.20 m map inflation
  is still used for conservative global candidate generation and navigation;
  the physical collision test uses the actual configured body radius and the
  original (uninflated) occupancy grid. The robot's heading does not change
  the circular footprint.
- Initialization, global recovery proposal refinement, reinjection, standard
  particle motion, and propagated recovery modes all check geometry.
- Invalid ordinary particle proposals do **not** get added to the filter:
  their old valid pose is retained with zero weight. Invalid recovery modes are
  removed immediately and the visible cloud is rebuilt. If every ordinary
  trajectory is blocked, MCL restarts a global search and reports `LOST`
  rather than normalizing invalid poses to a confident estimate. If every
  recovery mode is invalid, it also starts a new LiDAR-driven global search.
- No Supervisor ground truth is used by the controller, and the A* and recovery
  interfaces are unchanged.

## What to watch in Webots

1. Start Webots with the new project and verify nominal `TRACKING` still works.
2. Let MCL reach `TRACKING`; press **K only once**.
3. Watch orange hypotheses near map walls. Only poses whose disk genuinely
   intersects mapped wall cells should disappear. Facing a wall, or appearing
   visually close to one, is **not** grounds for elimination.
4. The MCL display shows `wall rejects: N` as a running total. **Magenta X**
   markers briefly show attempted invalid locations (up to 8 localization
   updates, or about 0.26 s at 32 ms/step). They are *not* live particles.
5. Inspect `results/run_.../mcl.csv` or use `py tools/check_t5_recovery.py`.
   New columns: `wall_rejected_particles_step`, `wall_rejected_modes_step`,
   and `wall_rejected_total`. The checker also reads older logs without those
   columns.

```powershell
py tools/validate_project.py
py -m unittest discover -s tests -v
py tools/check_t5_recovery.py
```

## Expected limits

This only rejects **physically impossible** locations on the static occupancy
map. Hypotheses 4 cm away from a wall can still be geometrically valid.
The circular markers on the display are drawn larger than the robot's real
footprint, so marker/wall overlap is not sufficient evidence of a collision.
Symmetric LiDAR-equivalent poses can still remain ambiguous after filtering.
The movable red obstacle is intentionally absent from the static map and is
not considered a permanent wall by this filter. Webots kidnapped recovery
still requires an actual run to establish success.
