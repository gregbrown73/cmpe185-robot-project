# T5/T6/T7: targeted Goal C to HOME test and recovery follow-up

## Why this change

The uploaded `task67_bundles(1).zip` contained an obstacle trial which reached three of four delivery goals with no collisions, but finished at HOME-leg `INVALID_START` after numerous replans. Its last recorded estimated start was approximately (0.215, 0.291) m: a free static-map location inside the temporary-obstacle planning margin. The other uploaded trial lost localization, intermittently entered cautious navigation, and exhausted its 24-action recovery budget. This patch addresses these concrete failure conditions, but must still be tested in Webots.

A* does **not** contain fixed navigation points for the corridors. Goal positions are predefined; A* chooses intermediate route points using the latest inflated map. A clean Goal C-to-HOME path crosses the lower portion of the middle corridor on the current map. A live upper route can be explained by changed temporary occupancy; the new test records which side was actually traveled.

## One fast Webots test (CMD)

From the project root:

```cmd
py tools\run_task67_scenarios.py --scenario home_leg --duration 260 --skip-unit-tests --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

- The test Supervisor starts the robot at delivery Goal C `(3.2, -2.2)` with heading west and places the movable red blocker at the central `(0, 0)` location.
- The student controller initializes odometry and nominal MCL at the **test start** and targets HOME immediately. The mission goal positions are still taken from `maps/waypoints.json`; no planner via points are forced.
- These settings are applied only through the **test runner's** environment variables. Opening the world normally still runs A -> B -> C -> HOME.
- The console and `results/task67_bundles/<timestamp>.zip` record whether HOME was reached, whether the robot crossed the lower corridor, the collision count, replans, and any `INVALID_START` / `NO_PATH` snapshots.
- `--scenario obstacle` remains available for the full-mission moving-blocker test. Running `home_leg` does **not** run the long no-obstacle trial.

## Planner updates

- MCL retains its tested 10-cm occupancy grid. T7 now uses the 5-cm planning-map grid for LiDAR endpoint confirmation, matching the A* map resolution and reducing quantization differences near walls.
- Standard static clearance remains **0.20 m**. For an impassable or meaningfully longer route, a separately configured narrow-passage candidate at **0.10 m** static clearance is evaluated. The temporary-obstacle clearance remains **0.08 m**.
- Both candidates must be generated and verified against their own inflated static+dynamic maps. Narrow clearance is selected only when no normal route exists or it saves at least **0.60 m**. The narrower route is speed-limited to **0.055 m/s**, with the unchanged live LiDAR emergency stop.
- This is a general cost/clearance policy, **not** a hardcoded preference for the lower corridor. If the lower path is truly obstructed, A* may use an upper route or safely stop. This is not a guarantee of a physically safe maneuver until verified in Webots.
- A very near confirmed temporary surface no longer automatically traps the start merely because its *inflation* overlaps the robot's grid cell. The bounded start escape uses the 0.037-m robot radius plus a 0.005-m tolerance, while maintaining a more conservative margin for static-wall escapes. It still cannot carve through physical obstacle occupancy.

## Kidnapped recovery follow-up

- A cautious route may be revoked when MCL finds contradictory evidence, even if its leading hypothesis is close to the true location. This safety rule remains unchanged.
- After at least **0.50 m** of encoder-measured cautious navigation, a demotion **at an exhausted recovery budget** can trigger one additional allotment of at most **8** safe exploration actions. The controller cannot repeatedly extend the budget.
- This feature does not know ground truth, does not force a hypothesis, and does not declare MCL `TRACKING` without the original acceptance checks. It can still stop if ambiguity remains.

## Offline verification

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
py tools\simulate_baseline.py
```

Offline tests cover the Goal C/HOME test wiring, map-driven lower route, tight-door alternative, physically clear start escape, and bounded recovery extension. This environment does not have Webots installed; no live Webots success claim is made.
