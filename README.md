# CMPE 185 Autonomous Indoor Delivery Project

## Software

- Webots R2025a
- Python 3 using the interpreter configured by Webots
- No third-party package is needed to run the controllers
- Matplotlib is optional and used only by the offline plotting tools

## Integrated controller milestone (Tasks 5, 6, 7 and 8)

This checkout integrates the **T5 MCL runtime/recovery**, **T6 dynamic A* route
manager**, **T7 LiDAR obstacle avoidance**, and **T8 full controller wiring
and selectable experiment modes**. T1-T3 code and historical baselines remain
part of the repository. **This is an implementation milestone, not a claim
that every kidnapped-robot trial succeeds:** a wrong alias can occasionally
become overconfident after teleportation. See
`docs/T5_T8_PREPUSH_STATUS.md` before final submission.

## Default integrated controller (T1-T3/T5 + T6/T7/T8)

`experiment.method` in `config/project_config.json` selects the experiment:

- `full_student_method` (default): MCL + dynamic A* route manager + local obstacle avoidance.
- `mcl_only`: MCL + supplied baseline waypoints + starter safety.
- `odometry_baseline`: wheel odometry + supplied baseline waypoints + starter safety.

A* uses **0.20 m inflation for permanent walls/crates** and independently
configurable **0.08 m for LiDAR-confirmed temporary obstacles**. An optional
**0.10 m static-clearance narrow-passage candidate** is evaluated when normal
A* is blocked or substantially longer, with a reduced drive speed and a
physical-footprint path check. The normal static-wall clearance is still
0.20 m. Live-LiDAR emergency stopping remains in force; genuinely closed
passages still produce `waiting_for_path`. MCL uses the 10 cm map while A*
uses the more precise 5 cm planning map. See
`docs/T5_T7_FINE_PLANNING_MAP.md` and
`docs/T5_T6_T7_HOME_LEG_TARGETED_TEST.md` for the detailed design.

## Asymmetrical static cargo boxes (T5 experiment)

This world includes two **stationary, LiDAR-visible cargo props**: a wooden
crate below the upper wall of the northwest room and a rotated wooden crate in
the east-side corridor. They use Webots factory-container PROTO models and are
occupied in `maps/building_map.csv`; the **red movable blocker remains dynamic**
and is intentionally excluded from that static map. Mission goals, A*, and
0.20 m inflation are unchanged. Their geometry is described in
`maps/static_cargo_obstacles.json`; regenerate the occupancy grid with
`python tools/generate_map.py` if you edit their locations.

See `docs/T5_ASYMMETRIC_CARGO_BOXES.md` for locations, tests and how to compare
kidnapped-recovery results. The historical symmetric-environment baseline
files are preserved; new LiDAR readings can legitimately differ after adding
the boxes.

## First run

1. Extract the complete ZIP; 
2. From the project root, run the complete offline release check:

   ```bash
   python3 tools/run_checks.py --full --baseline
   ```

   During day-to-day iteration, `python3 tools/run_checks.py` runs a faster
   focused selection (39 checks in this release) plus static validation.
   The current full suite contains 253 tests, including T11 extension and
   speed/console regressions.

3. Open `worlds/cmpe185_indoor_delivery.wbt` in Webots R2025a. On first load,
   allow Webots network access so it can download the version-pinned official
   e-puck and cargo-box PROTOs and their assets.
4. Reset the simulation, leave the blocker at position 1, and run the default
   full student method without pressing `1`, `2`, `3`, `K`, or `N`.
5. The robot should follow HOME → A → B → C → HOME and stop. The evaluation
   Supervisor writes `evaluation.csv` under `results/run_<timestamp>_p<PID>/`,
   together with `student.csv`, `student.manifest.json`, and `mcl.csv`.
6. Check the completed run:

   ```bash
   python3 tools/check_t5_recovery.py
   python3 tools/analyze_run.py
   ```

The latest deterministic controller-in-loop baseline (with max configured
cruise speed) completes 23/23 waypoints in about 366.62 s, travels 33.44 m,
reaches all four ordered goals, returns within 0.073 m of HOME, and keeps
at least 0.083 m body clearance. A Webots run
may differ slightly because of contact dynamics, but it must complete the same
route without a collision or permanent emergency turn. See
`docs/baseline_validation.md` and `reference/expected_baseline_route.png`.

The odometry baseline uses wheel encoders and supplied waypoints; the default
full student method uses MCL and dynamically generated A* routes. Neither
method uses GPS, Supervisor pose, or the evaluation log for control.

## Task 5: optional active kidnapped-robot exploration

The default `mcl` controller now attempts short information-seeking movements
while MCL has multiple hypotheses after a kidnapping. It predicts LiDAR
returns after candidate relative turns, rejects static-map-unsafe movements,
checks live LiDAR clearance and uses wheel-encoder feedback to stop each
segment. If the map cannot distinguish the hypotheses, it temporarily falls
back to the original bounded recovery pattern. It does not immediately choose the strongest uncertain pose and navigate
normally. Once one compact hypothesis has remained overwhelmingly dominant
across multiple translated views, optional **CAUTIOUS** routing can start at
<= 0.035 m/s with continued MCL updates. It is not `TRACKING`: a loss of
support suspends routing, and a goal is not counted while the pose is only
provisional. Disable using `localization_cautious_navigation_enabled: false`.

Run `python3 tools/demo_active_exploration.py` to smoke-test the selector
without Webots. After a single-`K` Webots trial, inspect the new active
exploration fields with `python3 tools/check_t5_recovery.py`. Set
`localization_active_exploration_enabled` to `false` in
`config/project_config.json` for a comparison with the original motion.

When no safe informative action is found, the console reports a fallback.
When the bounded exploration budget is exhausted, the console reports the
reason and the robot stops unless strict provisional navigation evidence is
subsequently established. **Webots keeps running**, and MCL continues
checking its belief. The MCL log has separate fields
for movement-exhaustion status and the continuing filter search.

The Task 5 MCL wall-footprint filter now rejects particles or recovery
hypotheses whose physical body intersects a mapped wall, including motion
through walls. The consolidated student display shows the red navigation pose,
small orange MCL particles, and plausible alternatives. For finer diagnostics,
`mcl.csv` still records wall rejection counts and recovery evidence. See
`docs/T5_WALL_FOOTPRINT_FILTER.md` for verification steps and limitations.

Historical baseline files and old logs live under `results/archive/` with
unchanged file contents; new session results live under `results/run_.../`.
The MCL random seed defaults to 185 and is recorded in `student.manifest.json`;
set `experiment.random_seed` to reproduce or vary MCL trials.
See `docs/T3_T5_STATUS.md` for the latest trial review.

**Limit:** successful kidnapped recovery requires an actual Webots test;
perfectly symmetric locations may remain indistinguishable. See
`docs/T5_ACTIVE_EXPLORATION.md` for test steps and thresholds.

## Correct drive model

The supplied Webots R2025a e-puck2 model uses:

- wheel radius: `0.0200 m`
- geometric wheel-center spacing: `0.0520 m`
- calibrated effective track width for odometry/control: `0.05691 m`
- collision-body radius: `0.037 m`
- command limit: `6.28 rad/s` (below the model's motor limit)
- current configured cruise speed: `0.1256 m/s` (6.28 rad/s x 0.02 m wheel radius)

Both encoder odometry and inverse kinematics use the same effective track
width. The calibrated effective value accounts for the Webots contact model during
turns; substituting the geometric axle length causes heading drift. The supplied
Release 4 reference value was `0.0574 m`; the team calibration now uses
`0.05691 m`. Details and
equations are in `docs/drive_model_and_expected_behavior.md`.

## Coordinate convention

The project and Webots world share the ENU `x-y` floor plane:

- `x` points right on the supplied map.
- `y` points upward on the supplied map.
- `z` is vertical.
- `theta = 0` points along `+x`; positive heading is counterclockwise about `+z`.
- Robot and LiDAR data use FLU: local `+x` forward, `+y` left, `+z` up.

LiDAR point-cloud `(x, y)` is already `(x_forward, y_left)`. Do not swap or
negate these components.

## Package contents

- `worlds/`: corrected Webots world
- `controllers/project_starter/`: sensing, odometry, MCL and active recovery,
  T6 route manager, T7 temporary obstacles, navigation, and visualizations
- `controllers/evaluation_supervisor/`: public ground-truth logger
- `maps/`: occupancy grid, metadata, mission goals, and nominal waypoints
- `config/`: robot, controller, and evaluation parameters
- `reference/`: canonical expected trace, summary, and trajectory figures
- `docs/`: assignment, baseline validation, drive model, and project guidance
- `tools/`: validation, simulation, health checking, plotting, and drive calibration
- `tests/`: frame, map, odometry, controller, safety, and full-route checks

Search the starter controller for `STUDENT TODO`. Required student work is
concentrated in `localization.py`, `planning.py`, and `navigation.py`, with
`mapping.py` available for a mapping/SLAM extension. Do not modify the public
Supervisor for evaluated runs.

## Evaluation controls

With the Webots 3D window focused:

- `1`, `2`, `3`: move the unexpected obstacle
- `K`: apply the kidnapped-robot pose change
- `N`: begin a new CSV log
- `H`: print the controls

The supplied starter originally expected only the untouched nominal setup
(blocker position 1). The integrated student controller additionally supports
replanning around temporary blockers and bounded kidnapped recovery, but
these are experimental and must be evaluated across repeated Webots trials.


# cmpe185-robot-project


### Automated Task 6/7 Webots trials and map-independent Task 5 enhancements

For an automated movable-obstacle trial only (in Windows CMD):

```cmd
py tools\run_task67_scenarios.py --scenario obstacle --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

This produces a shareable `results/task67_bundles/<timestamp>.zip`. The T5
recovery now has short-horizon scan lookahead and bounded rescanning of
alternative global poses, without hardcoded map destinations. For rationale,
limits, CLI options, and interpretation, see
`docs/T5_T67_AUTOMATED_WEBOTS_AND_RECOVERY.md`.

### Single display and clearance recovery (latest)

The Webots world now uses **one** student display. It combines the remaining
A* path, cyan LiDAR endpoints, the red MCL navigation estimate and heading
arrow, and tiny orange MCL particle/hypothesis markers. There is no separate
MCL window or purple odometry marker. The text identifies `TRACKING`,
`LOCALIZING`, and provisional `CAUTIOUS` routing. A compact orange cloud is
normal: particle filtering retains a *distribution* even when converged.

When a trusted robot pose enters the 0.20 m *planning padding* of a static
wall, but its true footprint still has at least 0.075 m map clearance, T7
can open a **very short, local escape corridor** to the nearest fully-clear
planning cell. It never removes actual wall or dynamic-obstacle footprints.
Once out of that padding the full 0.20 m static-wall planning margin applies.
The physical LiDAR emergency-stop safety layer remains active. This was added
after a real obstacle trial returned `INVALID_START` repeatedly after a
blocker was released. The path postprocessor now retains the safety-checked
turning points rather than creating unsafe shortcuts.

Use `--scenario obstacle` to skip the unobstructed mission test; it is also
the default scenario for the T6/T7 runner.

### Latest T5/T7 map and planning refinement

MCL keeps the original 10-cm map, while A* and the single display use a
5-cm static grid for accurate crate footprints and narrow red-blocker detours.
See [`docs/T5_T7_FINE_PLANNING_MAP.md`](docs/T5_T7_FINE_PLANNING_MAP.md).

### Focused Goal C to HOME validation

For a quick T6/T7 regression with the movable blocker in the middle and no
long preceding deliveries, see [docs/T5_T6_T7_HOME_LEG_TARGETED_TEST.md](docs/T5_T6_T7_HOME_LEG_TARGETED_TEST.md).
The normal world still runs the full A -> B -> C -> HOME sequence.


### Maximum-drive-speed setting and required comparison methods

Both main MCL/A* navigation and the SLAM extension now request the e-puck
configured maximum **straight** speed of 0.1256 m/s. Motor acceleration is
6 rad/s^2 to support braking; tight passages, turning, and emergency safety
are still speed-limited. Repeated routine route-plan console messages are
rate-limited while all CSV events remain intact. Do not treat old runs
using 0.09/0.065 m/s as equal-speed T10 comparisons. See
`docs/T11_MAX_DRIVE_SPEED_AND_COMPARISON.md` for settings and results.

**Required 40-trial comparison:** supplied encoder-odometry/23-waypoint
`odometry_baseline` vs. `full_student_method` (MCL + A* + avoidance), across
all four scenarios. Occupancy mapping OR full SLAM satisfies the optional
T11 extension; show these in a separate demonstration/analysis, not as a
replacement for the required two-method matrix.

## T9-T11 extensions: occupancy-grid mapping and learned-map SLAM

**Start here:** `docs/T9_T10_T11_IMPLEMENTATION.md` and
`task_implementation.md` explain the new modes, separate popup, required
T9/T10 tests, run artifacts and remaining Webots validation. The assignment
PDF under `docs/` remains the primary specification.

The interactive default is now `mapping.mode=slam`: opening the Webots world and
pressing **Play** starts learned-map SLAM with the independent occupancy popup.
The world can still be opened normally by double-clicking its `.wbt` file;
the popup starts with the robot controller, not while Webots is paused.
The experiment runner explicitly chooses `slam` or `off` for each trial and
suppresses the popup, so the default does **not** alter T10 comparisons.

Set `mapping.mode` in `config/project_config.json` to `off` (original main system),
`occupancy_mapping` (MCL + standalone learned-map popup), or `slam` (known
HOME pose, unknown occupancy, map-corrected odometry, and frontier + A*
navigation to A -> B -> C -> HOME without a reference static map). Both
mapping modes use **one shared standalone Tk popup**, not the existing MCL
Display; there is no extra window when the extension is off. `slam` explicitly
excludes the kidnapped scenario. Simulation truth never enters the controller.

```cmd
py tools\run_checks.py --full --baseline
py tools\run_task10_matrix.py
```

The T10 command above only previews the matched 40-trial matrix and does
**not** collect data. T10 experiment runs were deliberately deferred to T12.
See the detailed document for `--execute`, Webots path, live checks, offline
map evaluation, and post-run diagnostics. Full-building SLAM mission
completion must be verified in Webots before being reported as proven.


### Interactive learned-map demos (Windows, Webots Fast mode)

From the project root, close existing Webots instances, then run one:

```cmd
py tools\launch_mapping_demo.py                 # default: SLAM + popup
py tools\launch_mapping_demo.py --mode off
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

Press Play in Webots. An independent, resizable learned-map window opens
when the controller starts; resizing it automatically fits the entire map.
The original MCL/static-map display is unchanged. The launch helper avoids
Windows CMD's trailing-space `set VAR=... &&` issue. Fast mode is limited by
host CPU/GPU performance, so it may still report < 1x. To reduce rendering
load at the cost of hiding Webots' 3D scene, append `--no-rendering`; the
independent Tk map window remains enabled. For details see
`docs/T9_T10_T11_IMPLEMENTATION.md`.

### T11 mapping extensions (interactive demo)

Run `py tools\launch_mapping_demo.py --mode occupancy_mapping` to view a
**single** independent popup showing the supplied static walls behind
LiDAR-confirmed *unexpected obstacle* occupancy in red, with the active
A* route in blue and the dotted connector to the next route target. Unlike the default
T7 temporary layer, these confirmed cells **persist** when not visible and
are cleared only after repeated LiDAR free-space observations pass beyond them. A* in
this mode uses the provided known walls + the persistent dynamic layer.
MCL still localizes against the provided map. The independent unknown-start
LiDAR map continues to be exported under `results/run_.../mapping/` for T11.

Run `py tools\launch_mapping_demo.py --mode slam` to show newly learned walls
(black), unknown (gray), free (white), and detectable temporal obstacle
changes (red). SLAM starts with known HOME coordinates/heading and mission
A/B/C/HOME points but **never loads the static occupancy map**. The original
Webots student Display shows the usual static-map backdrop for visual
comparison in SLAM mode; the independent popup shows learned geometry plus the actual A*
route (blue) and dotted robot-to-next-target connector. The student SLAM
Display shows the original static building backdrop for **visual comparison
only**, not for SLAM planning; SLAM has no MCL particles.

`mapping.mode=off` preserves the original static-map MCL+A* navigation and
5-second T7 obstacle TTL. No learned-map data feeds its planner. The T9/T10
runner deliberately sets this mode for method comparisons. One live Webots SLAM run completed all four goals, while a different run
showed serious pose drift; reliability still needs repeated validation. See
`docs/T11_DYNAMIC_MEMORY_AND_SLAM_FRONTIER_FIX.md` for details and caveats.



## Seeded T9/T10 automated comparisons

See [`docs/T9_T10_SEEDED_AUTORUN.md`](docs/T9_T10_SEEDED_AUTORUN.md) for
Windows commands, exact seed variations, automatic timeout/stall exits,
resuming, and result interpretation. The mandatory dataset is 40 trials
(odometry baseline vs MCL+A*). The only extra comparison method is **SLAM**,
with 10 nominal/blocked-route trials; no occupancy-mapping method is included.

```cmd
py tools\run_task10_matrix.py --quick --execute  # smoke: auto-stop after A and B, not C/HOME
py tools\run_task10_matrix.py --include-slam --execute
```


### T10: first-SLAM behavior restoration and unattended experiments

See `docs/T10_FIRST_SLAM_BEHAVIOR_RESTORE.md` for selective MCL/A* rollback,
longer uncertain-start smoke validation, and the **50-trial no-rendering**
command (`py tools\run_task10_matrix.py --include-slam --execute`).
