# T1-T3/T5 + T6/T7 integration, with T8 experiment modes

## Merge choices

- Base: latest T1-T3/T5 build, including active MCL recovery, footprint-filtered particles, heading arrows, and consolidated `results/run_.../` logs.
- Imported: T6 `route_manager.py` and its state machine, T7 `temporary_obstacles.py` and expanded local avoidance/replan logic, and the T8 three-mode selection.
- Default: `config/project_config.json` -> `experiment.method = "full_student_method"`.
- **Planning inflation remains 0.20 m**, as specified in `maps/building_map.yaml`. We do not silently reduce it to 0.12 m or carve through static-wall inflation.
- All history under `results/archive/` and the reference baseline files are preserved. New runs still share the same session `run_id` between controller and Supervisor.
- The mapping extension remains disabled (`mapping.mode = "off"`); this merge does not implement SLAM.

## Mode selection

Only change `experiment.method` in `config/project_config.json`:

| Method | Pose used for navigation | Route | Local obstacle behavior |
| --- | --- | --- | --- |
| `odometry_baseline` | wheel odometry | supplied baseline waypoints | starter emergency safety |
| `mcl_only` | MCL | supplied baseline waypoints | starter emergency safety |
| `full_student_method` | MCL | T6 dynamic A* | T7 obstacle layer + local avoidance |

For the two MCL methods, the robot stops waypoint following if localization becomes untrustworthy and starts T5 bounded recovery. T6's current route is invalidated and replanned only after localization returns to `TRACKING`. Symmetric kidnapping may remain unresolved even with active exploration.

## 0.20 m clearance: what has actually been proven

On the project's unchanged 80 x 60 static occupancy grid, A* finds a route for **all four successive legs** (HOME -> A -> B -> C -> HOME) at 0.20 m inflation. This checks static connectivity, not guaranteed collision-free tracking in Webots.

Temporary obstacles are confirmed by repeated LiDAR scans and added to a separate, expiring planning layer. The combined grid is inflated once for planning. A sufficiently large or strategically placed blocker *can* legitimately make a corridor impassable at 0.20 m; in that case the route manager must report `NO_PATH`, stop, and retry as the evidence expires or the blocker moves. There is **no automatic fallback to 0.12 m**. A free runtime start cell can be restored if it was blocked by temporary-obstacle inflation, but never if it is inside the inflated static-wall clearance.

The original T6/T7 branch used 0.12 m. The isolated static-map reachability test suggests 0.20 m is geometrically viable on the nominal map. The full dynamic obstacle scenario still needs Webots testing to determine whether a temporary obstacle forces a legitimate detour or an unavoidable `NO_PATH`.

## Offline checks

From the project root on Windows:

```powershell
py tools/validate_project.py
py -m unittest discover -s tests -v
py -m unittest tests.test_task67_merge_integration -v
py tools/simulate_baseline.py
```

`test_task67_merge_integration.py` checks all four legs at 0.20 m, a confirmed dynamic blocker and TTL expiry, protection of static clearance when unblocking the start, all three method-specific controller execution/log paths using a lightweight Webots stub, and the LOST -> TRACKING replan handshake.

## Webots tests to run before pushing

1. **Default nominal:** Keep `full_student_method`, reset the world, and run HOME -> A -> B -> C -> HOME. Check that all four goals complete, no collisions occur, and only the current goal is followed. Run `py tools/analyze_run.py` after completion.
2. **T7 obstacle test:** After reaching `TRACKING`, move the red blocker with `1`, `2`, or `3` while it interferes with the route. Look for local avoidance or emergency stopping, confirmed temporary obstacles, a `BLOCKED` replan event, and a new A* route. If no 0.20 m route exists, `NO_PATH` and stationary waiting are the safe expected responses. Move the blocker away, let the 5-second TTL expire, and check whether replanning succeeds.
3. **T5 kidnapping:** In full method, wait for `TRACKING`, press `K` once, verify waypoint navigation pauses, active localization explores, and **no** untrusted hypothesis is used for route following. If MCL recovers, the route manager should replan. If four symmetric hypotheses persist, `LOCALIZING` is a safe non-recovery. Run `py tools/check_t5_recovery.py`.
4. **T8 method comparison:** Set `experiment.method` to `mcl_only` and then `odometry_baseline`, reset Webots between methods. Confirm both use the original provided waypoints with no dynamic A* layer, and check `student.manifest.json` records the selected method. Restore `full_student_method` afterward.
5. **T3 logs:** Verify each simulation session creates `results/run_.../` containing `mcl.csv`, `student.csv`, `student.manifest.json`, and `evaluation.csv` (Supervisor). Old archives must remain in `results/archive/`.

## Known limits

- Webots R2025a was not available in the build environment, so the integration has not been validated as a real dynamic Webots run.
- Nominal A* geometry at 0.20 m is checked offline; dynamic obstacle behavior and controller collision safety require the above live test.
- Symmetry may make kidnapped MCL non-identifiable, even with active exploration. It must not resume navigation while ambiguous.
- The archive merges *code*, not Git commit histories. The ZIP retains the base branch's `.git` metadata; review staged changes before committing.
