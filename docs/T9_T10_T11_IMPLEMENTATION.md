# T9-T11 implementation, validation and remaining limitations

Updated November 30, 2026. Start with `docs/8 CMPE 185 Group Project.pdf`, then
`TASK_LIST.md`, `task_implementation.md`, and this document. The PDF is the
primary assignment authority. This branch extends the T5-T8 release ZIP rather
than replacing the previously developed MCL, A*, obstacle map, or baseline.

## Implemented

| Task | Code / evidence | Honest status |
| --- | --- | --- |
| T8 | Original MCL/A*/baseline integration preserved; all existing unit tests still pass. | Offline validated; Webots full scenario acceptance not established here. |
| T9 | `tools/run_task10_matrix.py --trials 1 --methods full_student_method --execute`, plus `tools/analyze_task9_scenario.py`; fixture restored after runner exits. | Runner/diagnostics implemented; real Webots scenario outcomes still require user tests. |
| T10 | Reproducible, matched 4-scenario x 2-method x 5-trial matrix; seed/method/duration/perturbation schedule; logger manifests; exact per-run metrics and aggregate CSV/JSON. | **Data intentionally NOT collected.** Run during T12, keep failures. |
| T11a | `mapping.py`, `map_popup.py`, `map_popup_viewer.py`; independent unknown-initialized occupancy map updated from LiDAR with trusted MCL poses; saved CSV/PPM/JSON. | Implemented; Webots popup/mapping demo requires user validation. |
| T11b | `slam.py`, `slam_navigation.py`, `slam_runtime.py`: encoder prediction, local LiDAR scan-to-learned-map correction, ray mapping, observed-free A*, goal-biased frontier exploration, safe replanning, goal progress. | Implemented with a small-room fake-sensor end-to-end test. **Full building Webots mission NOT yet verified.** |

## Switching modes without altering the original navigation

Edit `config/project_config.json` under `mapping.mode` (interactive default **`slam`**, with the learned-map popup):

- Opening the world starts SLAM and its independent learned-map popup **when the Webots
  simulation/controller actually runs**, not merely by clicking an already
  paused world canvas. This is the default for ordinary interactive launches; mapping still starts
  unknown and never loads the supplied static occupancy map for planning.
- The T9/T10 experiment runner deliberately overrides mapping mode to `off`
  and disables its popup in the child process so required comparisons remain
  identical to the original algorithm. This is intentional, not a GUI bug.
- If no popup appears in a running interactive `occupancy_mapping` or `slam`
  session, check `results/run_.../mapping/popup.log` for the child-process
  traceback and run `py -m tkinter` to validate the Windows installation.


- `off`: original T5-T8 required full-student method / baseline modes. There is
  no learned mapper or popup, as before.
- `occupancy_mapping`: original full-student method with independent live
  occupancy construction. MCL still uses the provided static map. A separate
  persistent LiDAR-confirmed dynamic occupancy layer **does** feed route
  planning in this mode; the independent learned-wall grid does not replace
  the known static map. Run with
  `experiment.method = full_student_method` (or `mcl_only`).
- `slam`: **different controller path**. Starts at configured HOME with known
  heading; reads HOME/A/B/C goal coordinates, encoders, LiDAR, map bounds/resolution only.
  The provided 23-point baseline route is stripped before entering SLAM.
  The supplied building maps are **not loaded** and MCL is not instantiated.
  Navigation is by observed-free A* and generated frontiers when goals are
  unknown/unreachable. This is scan-matching SLAM, not graph SLAM and not
  guaranteed globally consistent after very long loops.

**Full SLAM is not required to recover from kidnapping.** Do not press K
in SLAM tests; only the ordinary MCL/T5 system is assessed for kidnapping.

The mapping extension receives only a rectangle `bounds_m=[-4,-3,4,3]`,
`resolution_m=0.05`, and known A/B/C/HOME coordinates, **not walls**. The
origin is the ENU bottom-left workspace corner, with rows written top-down.
LiDAR uses FLU (+x forward, +y left); the robot pose is rotated into ENU
before tracing beams. Unknown cells remain `-1`, free cells `0`, occupied
cells `100`. A maximum-range return only marks free space.

## Fast interactive launch and responsive popup (November 30 update)

Use these commands from Windows CMD in the **project root**, with any older
Webots session closed before switching modes:

```cmd
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

If performance is still too slow and you mainly care about the learned-map
popup rather than the 3D view, use:

```cmd
py tools\launch_mapping_demo.py --mode occupancy_mapping --no-rendering
```

This retains the independent Tk mapping window but disables Webots 3D scene
rendering. It can reduce graphical workload, but actual speed improvement is
hardware-dependent. Do not use `--no-rendering` when observing robot motion
in the 3D scene matters.

Both launch Webots with `--mode=fast` and enable the independent popup. Press
**Play** if Webots opens paused. The helper uses a subprocess environment (no
`set CMPE185_MAPPING_MODE=slam &&` whitespace problem); the controller also
strips whitespace from mode values. `--realtime` turns off Fast mode, while
`--webots "C:\path\to\webots.exe"` selects a custom Webots binary.

**Fast mode is not a guaranteed speed multiplier.** The upper bound is the
computer's physics/render/controller throughput; an indicated 0.72x speed
means the simulator cannot currently sustain 1x on that workload. We also
reduced the *auxiliary* occupancy mapper's sample load and popup disk/render
refresh rate. Original MCL, A*, motion speed, baseline and T9/T10 experiments
are unchanged. SLAM continues using its original 5-step mapping cadence; its
popup can be resized freely without clipping. The learned map is centered and
fits the entire available canvas with its original aspect ratio maintained.

Avoid concurrently opening separate copies of Webots during launch; close
older instances before testing the next mode. The T9/T10 runner still forces
`mapping.mode=off`, without the learned-map popup.

## Independent popup / files

When `occupancy_mapping` or `slam` is selected and simulation is running, Webots starts a **separate
standalone Tkinter popup process**, leaving the original student display
unchanged. Both modes use the *same popup implementation*, never two at once.
The viewer closes when the controller exits normally; close an old viewer manually after an abrupt Webots stop. The viewer updates from atomic `live.ppm` / `live.json` files in the current
`results/run_.../mapping/` folder. Red is the estimated pose, orange the
known mission goals. No popup route is shown. Occupancy mapping shows red
unexpected obstacles over a blank workspace; SLAM shows gray unknown, white
free and black learned walls, with confirmed temporal changes in red.

The popup uses Python's standard-library `tkinter` rather than an additional
pip package. Use `py -m tkinter` in Windows CMD to check Tk availability. If
Webots headless/sandbox environments cannot display Tk, map export and robot
control continue. To disable the popup without disabling mapping, set
`CMPE185_MAPPING_WINDOW=0` before launching Webots. To reopen a saved map:

```cmd
py controllers\project_starter\map_popup_viewer.py results\run_YOUR_ID\mapping
```

The per-run folder also contains `learned_map.csv`, `learned_map.json`,
`learned_map.ppm` (periodic/final), as well as `student.csv`, manifest, and
Supervisor `evaluation.csv` if Webots logging is enabled. Never input the
Supervisor log into the mapper/SLAM. Offline comparison is explicitly separate:

```cmd
py tools\compare_learned_map.py results\run_YOUR_ID\mapping
```

## How to validate in Webots

1. **First run** `py tools\run_checks.py --full --baseline`. Test normal
   `mapping.mode=off` startup and unchanged MCL/display route navigation.
2. Change `mapping.mode` to `occupancy_mapping`, keep
   `experiment.method=full_student_method`. Start the normal Webots world.
   Confirm a *new independent popup*, observable free/wall geometry, gradual
   coverage while driving, and saved map files. Trigger K once if desired:
   mapping must **pause** updates when the MCL state is LOST/LOCALIZING or
   provisional rather than printing the wrong geometry into the learned map.
3. Change `mapping.mode` to `slam` and restart simulation from configured
   HOME (do not leave robot at the end of the previous run). Confirm the popup
   starts gray/unknown. The robot should map, explore frontiers, navigate to
   A, B, C in that order, and return HOME. Watch goal progress in
   `student.csv` and `evaluation.csv`; do **not** assume success based on
   estimated pose alone. Do not test kidnapping in this SLAM mode.
4. On a stalled run, inspect `student.csv`, `learned_map.*`, and the popup.
   A blocked or unknown route must not silently be treated as success.
5. Return mapping mode to **`off`** before T9/T10 required comparison runs.

### T9 one-trial validation

The same T10 runner doubles as a one-trial T9 smoke runner. It uses the
**test-only** Supervisor fixture, never modifies the permanent world file,
and restores the production Supervisor in `finally`.

```cmd
py tools\run_task10_matrix.py --execute --trials 1 --methods full_student_method --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

The 4 scenarios are nominal, uncertain_start, blocked_route, kidnapped_robot.
T9 is not signed off until the results are inspected (especially false
MCL TRACKING at a wrong location and blockage/no-path stalls). To triage a
single completed session:

```cmd
py tools\analyze_task9_scenario.py results\run_YOUR_ID
```

### T10 data collection during T12 (deferred by user)

```cmd
py tools\run_task10_matrix.py
py tools\run_task10_matrix.py --execute --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

The first command only previews the frozen 40-trial matrix; the second
**actually runs** 40 trials and generates per-trial metrics, manifest,
console, and `aggregate_metrics.csv/json` under `results/task10_suites/`.
The pair of methods is exactly `odometry_baseline` and
`full_student_method`; `mcl_only` is optional debugging, not one of the
required comparisons. Seeds 185-189 and scenario timings are matched across
methods. A failed or incomplete run is included with `success=0` and
completion time `NA`. Success means ground-truth 4/4 goals **AND** the
controller reported completion. Position/heading RMSE use ground truth,
heading wraps at +-pi, time is first 4th goal - first recorded time, path
length and collisions come from Supervisor. Recovery is the first
`LOCALIZATION_RECOVERED` after the scheduled kidnapping time. Do not
substitute a missing recovery with zero.

Recompute after moving or expanding the suite:

```cmd
py tools\run_task10_matrix.py --analyze results\task10_suites\YOUR_SUITE
```

## T5-T7 known limitations / testing priority

The existing false-TRACKING kidnapped MCL issue is **not claimed solved**.
Its loss-triggered spatial-evidence gate and competing-hypothesis safeguards
are preserved; without real Webots repeated comparisons, changing global
refresh or thresholds would be speculative. Likewise, physical blocker
avoidance can still stall in specific geometries. We avoided altering the
already tested `temporary_obstacles.py` escape logic and used additional
scenario diagnostics for honest follow-up. The separate SLAM frontier planner
includes a local narrow-clearance fallback specifically to avoid a learned
wall-inflation `INVALID_START` deadlock found in an offline synthetic run.

Offline tests include mapper unknown/free/occupied/max-range/ray clipping,
SLAM prediction and learned-only frontier planning, and a four-goal fake-sensor
run in a small unknown room. A separate approximate building-geometry
fake-sensor test mapped an initial corridor and reached A, but did **not**
complete the entire building mission. Real Webots execution remains necessary
for claims of success, ground-truth accuracy, and mapping quality.

## T11 extension revision: persistent dynamic occupancy and SLAM frontier routing

The older two-view/radio-button popup has been replaced with a **single-view**
popup per mode. See `docs/T11_DYNAMIC_MEMORY_AND_SLAM_FRONTIER_FIX.md`.

- `mapping.mode=off` is the frozen original MCL+A* with the short-lived T7
  obstacle layer, no independent mapper, and no new dynamic memory.
- `mapping.mode=occupancy_mapping` uses the known walls for MCL and A*, and
  a **persistent, LiDAR-evidence-cleared** dynamic occupancy layer for A*.
  The independent T11 learned wall grid remains available as CSV/PPM/JSON,
  but is not substituted for the known wall grid. The popup shows only
  LiDAR-detected unexpected surfaces (red), robot pose and goal labels on a
  blank workspace. No toggle, supplied wall image, or A* route in this popup.
- `mapping.mode=slam` uses an initially unknown learned occupancy grid for
  *both* localization scan matching and navigation. Newly occupied cells
  along with cleared free-space evidence affect the planner. The popup
  shows discovered black walls, white free space, gray unknown and red
  temporal obstacle candidates (only when previously observed free space
  becomes occupied). The original student Display now also renders the
  SLAM learned map and active route; it does not consult the reference map.

A map cannot know an initially seen box is movable rather than a wall from
one scan alone; unknown-first obstacle returns are drawn as ordinary occupied
cells until temporal evidence establishes mobility. The red blocker is not
identified through Supervisor truth or color sensing. A red cell also cannot
be cleared while hidden from LiDAR; it stays occupied until the sensor sees
through it. This conservative policy avoids assuming that obstacles move
without evidence. SLAM still has no kidnapped recovery / global loop closure.

The Goal B exploration fix prevents the planner from switching away from a
valid frontier route every few seconds and filters frontiers whose supposed
unknown space lies behind already observed walls. Building-geometry offline
simulation is an approximation, not final Webots acceptance.
