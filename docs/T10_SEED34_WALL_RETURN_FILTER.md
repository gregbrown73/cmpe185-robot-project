# T10 uncertain-start: static-wall returns mistaken for dynamic obstacles

## Inputs and findings

Reviewed the user's interrupted seed-4 and seed-3 Webots runs from `results(20261130-222320).zip`:

- Seed 4: A was reached, then the controller repeatedly invalidated its B route and produced 267 A* replans. Its final state was `waiting_for_blocked_route_retry`, position error was about 0.112 m, and the Supervisor logged no collision episodes.
- Seed 3: A was reached, then the controller produced 78 replans with the same final waiting state. Position error was about 0.095 m, with no recorded collision episodes.
- Both runs were interrupted; they are not valid completed T10 failures or passes.
- The 0.75 s A* retry pacer protected against extreme CPU use, but could not fix a temporary obstacle map that continuously classified mapped wall reflections as unexpected geometry.

At seed 3's late-run pose, the measured ground-truth heading and estimated heading differed by roughly 0.16-0.19 rad even while position error remained about 0.1 m. Because a LiDAR endpoint's projected lateral shift grows with distance, MCL poses can project distant static walls into nominally free grid cells. Three repeated scan hits then look like a confirmed dynamic object in the 5 cm planning grid. The scan display showing cyan returns slightly offset from dark static walls is consistent with this pose-projection effect; it does not by itself prove faulty LiDAR hardware.

A deterministic synthetic scan of the *actual building occupancy grid* generated from the recorded seed-3 wall-only pose produced **33 false temporary obstacle cells** with the original detector. The stricter provisional filter produced **2**. When the synthetic movable red block was added at an earlier, more observable pose, the stricter filter still detected at least **5** of its surface cells. This is an offline model, not a Webots pass.

## Changes

Only the **temporary obstacle map during unconfirmed/cautious MCL navigation** receives extra uncertainty tolerance:

- Exclude candidate LiDAR endpoints within `0.20 m + 0.10 * measured_range` (capped at 0.65 m) of known static geometry. For comparison, normal trusted T7 retains its original fixed 0.15 m exclusion.
- Require a measured return to be at least an additional 0.16 m closer than the reference map's expected surface before calling it a new obstacle. Original tracked T7 retains its historical margin.
- Reuse these provisional settings after every cautious-layer reset or demotion, not only at initial startup.
- Save `provisional_obstacle_debug.jsonl` in the per-run result folder, sampled every approximately two simulated seconds while confirmed provisional obstacles are present. This contains only estimated pose and LiDAR-inferred cell centers, never Supervisor truth.

No static wall, MCL particle filter, A* inflation rule, global kidnapping threshold, goal location, SLAM map, or experiment schedule was modified. The user-selected 200 particles and 40 MCL beams are unchanged.

## Speed and safety

Cautious navigation uses the same normal route follower cruise of 0.1256 m/s as TRACKING. A *separate, state-independent* narrow-passage safety cap of 0.055 m/s remains active for a route that needed 10 cm instead of 20 cm wall clearance. In-place turning, the waypoint approach slowdown, and emergency obstacle stopping can also command less than cruise speed. Removing these safety guards could increase collisions and was intentionally not done here.

## Validation and next actions

- All 356 offline regression tests pass, including four new wall-consistency tests.
- Static project validation and deterministic four-goal baseline pass.
- The original T10 plan still has 50 trials, with seeds 1-5 and SLAM only for nominal and blocked-route.
- Webots on the user's Windows computer is needed to determine whether the provisional wall filter actually resolves the seed-3/4 A->B replanning loops.

Commands from project root:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

Do not run the final 50-trial dataset until both of these cases (or the remaining failures) have been independently documented. If either still oscillates, inspect `provisional_obstacle_debug.jsonl` and `student.csv` alongside the Supervisor's evaluation logs: determine whether the new occupied cells cluster on known walls, whether A* is returning valid paths that immediately invalidate, and whether the robot is trapped physically inside inflation padding.

### Cost of the filter

For the wider provisional wall test, the controller uses the existing
`OccupancyGrid.footprint_clear` disk-vs-cell geometry check instead of scanning
hundreds of neighboring cell centers per LiDAR endpoint. The legacy 0.15 m
trusted-T7 wall test is unchanged. In a local synthetic benchmark (336 wall
returns per scan), the old detector took about 12.8 ms/scan and the new
provisional detector about 4.4 ms/scan. These are indicative offline timings,
not measured Webots frame rates or guarantees of simulator acceleration.
