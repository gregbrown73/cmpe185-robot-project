# T11: dynamic occupancy memory, independent popup, and SLAM frontier improvements

Updated Nov. 30, 2026. Primary authority: `docs/8 CMPE 185 Group Project.pdf`.
Use this release ZIP as the working snapshot; preserve `results/archive/`.

## Three independent modes

| `mapping.mode` | Pose and walls | Unexpected occupied cells | A* route source | Popup |
| --- | --- | --- | --- | --- |
| `off` | MCL + supplied static map | Existing T7, 5-second TTL and clear scans | Static map + T7 | No new popup |
| `occupancy_mapping` | MCL + supplied static map | T11 persistent obstacle memory, cleared by LiDAR only | Static map + persistent dynamic occupancy | Known static map, amber candidates, red confirmed dynamic cells, goals, robot and route |
| `slam` | Encoder prediction + scan alignment against **learned** map, known HOME initial pose | Learned occupancy updates and temporal-change candidates | Learned observed-free grid only; goal-aware frontiers | Learned walls/free/unknown, red changes, goals, robot and route |

The MCL/static-map student Display still shows planning. In SLAM, its student
Display uses the same static-map **visual backdrop** as the original MCL
interface; this image is DISPLAY-ONLY and does not enter the SLAM planner,
mapper or pose estimator. SLAM does not run a particle filter, so it cannot
honestly show MCL particles. The separate SLAM popup remains the authoritative
view of what SLAM itself actually knows. Both popups show blue planned A*
segments and a light-blue dotted connector from the robot to the next target.
The popup starts at 540x460 pixels in the bottom-left area, is independently
resizable, and does not have a view toggle.
Neither the independent mapping popup nor SLAM obtains obstacle coordinates
from the Supervisor. Dynamic positions come from LiDAR and estimated poses.

## Persistence and clearing

In `occupancy_mapping` the T11 `PersistentObstacleLayer` extends T7's hit
confirmation, static-wall exclusion, and pass-through clearing but overrides
time expiry. Three independent confirming LiDAR scans through an old occupied
cell remove it. Cells which are hidden remain blocked; this is conservative
and may preserve an obstacle longer than its actual physical presence. A*
replans when the remembered cells are newly confirmed or cleared. The
independent LiDAR-learned grid is also saved, but known walls remain the
navigation reference in this mode.

In `slam`, LiDAR ray tracing updates the same learned occupied/free log odds
used by the unknown-map navigator. Previously observed-free cells that later
become occupied are flagged as **possible** dynamic surfaces and colored red
while occupied. Because the robot has no static walls or color/object labels,
first-time observations of a red box and a wall are not distinguishable by
LiDAR alone; new surfaces initially appear dark until evidence suggests a
change. This is not a guaranteed semantic red-object detector. Occupied
returns are retained and may clear after sufficiently strong pass-through
free-ray evidence. A* reads those updated cells on replanning.

## Goal B / frontier improvement

The previous controller replaced its frontier target every eight simulated
seconds. On the upper divider, that could cause repeated direction reversals
instead of continuing through the available doorway. A still-valid frontier
is now retained, direct goal routes supersede it when possible, and stagnation
can trigger a new frontier selection. Candidate frontiers are selected only
when they have line-of-sight to unknown cells through observed-free space;
unknown cells hidden behind learned walls do not count as frontier gain.

This can improve B/C navigation but does not implement graph loop closure or
kidnapped recovery. Full real Webots mission success is not guaranteed by
the synthetic tests. The scenario-runner T10 comparisons still force
`mapping.mode=off` and therefore do not change.

## Windows commands

In the extracted project root, with previous Webots instances closed:

```cmd
py tools\run_checks.py --full --baseline
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

To test dynamic memory in occupancy_mapping mode, use `1`, `2` or `3` in
Webots to reposition the blocker. Confirm red cells appear when seen, remain
when out of view, cause A* to avoid that region later, and disappear only
after a clear line of sight. In SLAM mode, **do not press K**; start at HOME
and test the complete goal order. Check both the independent popup and the
student Display, and send `results/run_.../` for diagnosis if B/HOME stalls.

## Limitations

- The off/required MCL system's false TRACKING kidnapped recovery remains a
  separate open issue; the new T11 memory must not influence it.
- SLAM's scan matching is local. Pose-graph closure and global kidnapped
  relocalization are not implemented, nor required for this extension test.
- Dynamic-cell appearance relies on LiDAR visibility and reliable pose.
- SLAM only uses a local scan matcher (no loop closure); live Webots tests
  still show late pose drift, so a completed full-building mission is unverified.
- The student SLAM display's static backdrop must be described as a visual
  reference only; any assessment that prohibits *even displaying* a provided
  map should use the independent SLAM popup instead.
- Full Webots navigation, moving-blocker memory and clearing require live
  validation; offline simulated LiDAR and kinematics do not prove them.
- The 40-trial T10 evaluation dataset remains deferred to T12 by request.
