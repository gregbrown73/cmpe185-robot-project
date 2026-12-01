# T5/T7: one display, safe clearance escape, obstacle-only testing

## Why this was changed

The uploaded Nov 29 T6/T7 trial reached Goal A without collision, then sat
at estimated MCL pose `(1.588144, 0.590517)` while `TRACKING` and repeatedly
reported `waiting_for_start_clearance` (planner `INVALID_START`). Even when
the temporary blocker had been removed, that pose remained inside the 0.20 m
*inflated* static map. The physical robot was clear of the mapped wall.

## What changed

- The student display is now the only Webots display device. It shows the
  route, sensor points, one red navigation estimate, and tiny orange MCL
  particle/hypothesis markers; purple odometry is not drawn.
- MCL keeps all particles internally. Many overlapping orange dots are not an
  error, and a single pixel is *not* equivalent to a zero-uncertainty belief.
- If the start lies within planning padding but the physical circular footprint
  is clear at 0.075 m, a bounded 5-cell, cardinal-only BFS finds the nearest
  valid 0.20 m clearance cell. Only its short escape trace is temporarily
  opened. Actual occupied cells, and starts too close to a wall/obstacle,
  remain forbidden. This is a **local safety-margin exception**, not a general
  reduction of the 0.20 m static clearance. The obstacle remains inflated by
  0.12 m outside this local escape. Live LiDAR safety still controls motion.
- Removed a distance-only route postprocessing pass that could turn two
  collision-checked segments into an unchecked shortcut across wall padding.
- Task 6/7 Webots runner defaults to `obstacle` instead of both scenarios.

## Webots verification (Windows CMD)

```cmd
py tools\run_task67_scenarios.py --scenario obstacle --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Expect one display, no separate MCL window, and eventual route recovery from
`INVALID_START` if a short physically clear exit exists. If the robot's
physical body intersects an obstacle, remaining stopped is correct. Observe
the clearance exit and watch for collisions; **Webots validation is pending**.

You can test kidnapping manually by pressing `K` after `TRACKING`. The orange
particle cloud may narrow to one spot without MCL transitioning fully to
`TRACKING`: cautious routing is still an unconfirmed pose and logs retain
strict multi-hypothesis confidence.

## Regression checks

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
```

Regression tests include the exact recorded failure position, unsafe-start
rejection, bounded local carve-out, A* route safety, and consolidated display
rendering. Historical results are preserved unchanged.
