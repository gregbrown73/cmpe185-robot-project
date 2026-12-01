# T11 revised popup + live trial evidence — Nov 30, 2026

Primary assignment: `docs/8 CMPE 185 Group Project.pdf` (pp. 10, 13, 15).
This release is built from the T11 persistent-obstacles/frontier-fix ZIP,
not an older controller. T10 experiment dataset remains deferred to T12.

## Changes

- The occupancy-mapping popup now shows the **known** 5-cm static map in the
  background, then amber single-observation candidate cells and red confirmed
  persistent obstacle cells from trusted MCL + LiDAR. Blue is the current
  A* route and dashed pale blue the direct visual connector to the next
  follower point; that connector is **not** an independently collision-checked
  route. The underlying independent LiDAR-learned occupancy map is still
  collected and exported (not pre-filled from static geometry).
- The SLAM popup starts with an unknown grid, displays learned dark walls,
  free white cells, unknown gray cells, possible red occupancy changes, and
  the learned-map A* route + dotted connector. No static reference map goes
  into its popup, map estimator, pose estimator or route planner.
- Both popups default to a compact resizable 540 x 460 window near the bottom
  left. No view switch is present.
- The original Webots student display in SLAM now uses the **static map as a
  VISUAL BACKDROP ONLY** so the same layout/goal locations can be compared;
  the independent SLAM popup remains the truth about discovered geometry.
  Unlike MCL there is no particle filter or particle distribution to render
  in SLAM mode. We do not fabricate a particle cloud.
- Occupancy-mapping confirmation threshold is now 2 scans (was 3).
  A first candidate can be shown immediately in amber, but its cell is not
  used for A* until confirmed. Original `mapping.mode=off` stays at 3 scans
  and a 5-s expiring T7 overlay. The extension retains confirmed cells until
  repeated free rays prove clearance. No red-object ground truth is used.

## Latest manually stopped Webots runs (supplied ZIP)

| Run folder | Mode | Ground-truth goals | Last time | Last ground-truth position error | Collision episodes |
| --- | --- | --- | --- | --- | --- |
| `run_20261130_002102_333299_p5564` | occupancy mapping | 3/4 | 308.864 s | 0.030 m | 0 |
| `run_20261130_002724_888499_p36612` | occupancy mapping (with localization interruption) | 1/4 | 279.936 s | 0.029 m | 0 |
| `run_20261130_002436_803807_p34116` | SLAM | 3/4 | 382.720 s | **1.930 m** | 0 |

These runs were manually interrupted. None established four-goal mission
success. The original MCL mapping runs show substantial replanning; the SLAM
run displays substantial pose drift despite reaching C according to its
internal goal counter. A no-collision metric does **not** establish successful
avoidance, because a route could still stall or stop early.

## Acceptance still outstanding

1. **Occupancy mapping:** test several blocker placements and ensure early
   amber hits become red confirmed cells at sensor range, later routes avoid
   remembered red cells, and moved-blocker cells disappear after free rays.
   Verify the stored `learned_map.csv` genuinely contains learned occupancy.
2. **SLAM:** run HOME -> A -> B -> C -> HOME without pressing `K`, with
   `goals_reached_ground_truth=4`, mission_complete=1 and acceptable
   position/heading errors. Its 1.93-m terminal pose error requires attention;
   local scan matching lacks global loop closure.
3. **Required non-extension behavior:** T5 kidnapped recovery, uncertain start,
   blocked route and nominal live scenario acceptance remain partly incomplete.
   The PDF does not exempt the base MCL mode from kidnapped recovery.
4. **T10/T12:** conduct the required two-method/four-scenario/five-trial
   comparison and final report; the tools exist but dataset is not frozen.

## Commands in Windows CMD (project root)

```cmd
py tools\run_checks.py --full --baseline
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

If a red box appears late, determine whether it was previously hidden behind
walls, too far away, or visible but unconfirmed. A LiDAR-only robot cannot
know that an obstacle is present before its rays reach it. Only Webots live
sensor data can establish that distinction reliably.
