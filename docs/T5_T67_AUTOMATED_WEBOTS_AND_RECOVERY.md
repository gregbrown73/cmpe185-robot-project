# Task 5 Recovery + Task 6/7 Automated Webots Validation

## What was already implemented

The original T5 localizer **already** recognizes persistent low scan likelihood,
starts a map-wide coarse LiDAR scan match, refines promising poses, retains
several spatially separated `RecoveryHypothesis` instances, and allocates its
particle cloud among those modes. Its first recovery population includes a
configurable global random fraction (default `0.25`). It does **not** select the
most probable pose for normal navigation while several plausible modes remain.

The original T5 active recovery evaluated only the next 0.12 m turn/translation.
In a locally symmetric region, the first 0.12 m might be uninformative even if
another short step along the same direction leads to a new view.

## New T5 tests and optional improvements

- **Safe 3-step LiDAR lookahead** (`localization_active_lookahead_steps: 3`):
  evaluate the predicted future LiDAR disagreement after 0.12, 0.24, and
  0.36 m relative translations. Every candidate full segment must be clear
  under **every retained hypothesis** on the map. Only **one 0.12 m** movement
  is executed at a time, using the existing encoder/timeout and live-LiDAR
  safety checks. After that MCL updates and the action is recomputed. No
  map-specific corner, center, corridor, or goal coordinate is hardcoded.
- **Bounded global pose refresh**: at most twice per recovery, after at least
  0.80 m and 18 independent translated views since the previous global search,
  and only while recovery remains unresolved, run another coarse map-wide scan
  match and consider up to four new scan-consistent modes. Keep existing
  posterior evidence. New candidates start with low mass and must earn
  support from future scans; they cannot instantly assert `TRACKING`.
- Extra CSV diagnostics: `active_exploration_lookahead_m`,
  `recovery_global_refresh_count`, and `recovery_global_new_modes`.
- `tools/check_t5_recovery.py` prints these metrics for new logs and still
  accepts old CSVs without those fields.

These are **heuristics, not guaranteed recovery**. If the map admits a global
symmetry transformation that preserves all potential observations and actions,
no odometry/LiDAR-only policy can unambiguously select one location. Conversely,
if there is a distinguishable region reachable via a sequence of movements that
are safe **under each plausible pose**, receding-horizon exploration can favor
travel toward it. It does not do full multi-step A* to an uncertain global
landmark; it does not use hidden Supervisor ground truth. The existing
bounded fallback and safe stationary exhaustion remain unchanged.

## New automated T6/T7 Webots runner

From the project root, in Windows **CMD** (not PowerShell):

```cmd
py tools\run_task67_scenarios.py --scenario all --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Variants:

```cmd
py tools\run_task67_scenarios.py --scenario mission --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
py tools\run_task67_scenarios.py --scenario obstacle --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
py tools\run_task67_scenarios.py --scenario all --skip-unit-tests --bundle-results --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

The runner first executes `unittest discover` (unless skipped). It temporarily
installs the test-only automated Supervisor fixture, starts Webots in fast batch
mode, then **restores the exact production Supervisor file** even on failures.
The student controller does not receive ground-truth pose.

The test scenarios:

1. `mission`: move the red obstacle to an out-of-map test parking position,
   then verify the ordered A -> B -> C -> HOME mission with default full
   student method (`MCL + A* + dynamic obstacle safety`). Logs include goal
   progress, mode, collisions, and completion.
2. `obstacle`: park the same obstacle initially; at 10 simulation seconds
   place it at **(-2.35, 0.0)**, directly on the initial A* mission leg for
   this *test world's* left corridor; at 140 seconds park it again. Check
   whether LiDAR confirms a temporary obstacle, whether avoidance/replanning
   responds, whether at least one goal is reached, and whether collisions
   remain zero. This fixed test fixture location is **not** used by the
   production robot's planner, localizer, or exploratory recovery.

Each scenario has a default **720 simulation-second** limit; if all goals are
reached earlier, the fixture closes the batch simulation. Set `--duration N`,
`--blocker-place N`, or `--blocker-release N` as needed. Keep the placement
before the release and both before the duration.

**Important:** Test outcomes are intentionally strict. A scenario with no
valid CSVs, any collisions, no goal progress, absent obstacle confirmations,
or absent avoidance/replanning does *not* receive a synthetic `PASS`. If the
0.20 m clearance creates a genuine blocked path, this must be investigated;
the runner does **not** automatically reduce inflation to 0.12 m. A passing
Python test suite does not imply a passing Webots integration test.

New Webots sessions are grouped in `results/run_.../`. The suite also writes:

```text
results/task67_bundles/<timestamp>/task67_summary.csv
results/task67_bundles/<timestamp>/mission_evaluation.csv
results/task67_bundles/<timestamp>/mission_student.csv
results/task67_bundles/<timestamp>/mission_mcl.csv
results/task67_bundles/<timestamp>/mission_console.txt
results/task67_bundles/<timestamp>/obstacle_evaluation.csv
results/task67_bundles/<timestamp>/obstacle_student.csv
results/task67_bundles/<timestamp>/obstacle_mcl.csv
results/task67_bundles/<timestamp>/obstacle_console.txt
results/task67_bundles/<timestamp>.zip
```

**Upload `results/task67_bundles/<timestamp>.zip`** along with the newest
`results/task1_bundles/` if you also run the kidnapping suite.

## Offline verification

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
py tools\simulate_baseline.py
```

These checks do not replace Webots and cannot establish physical avoidance or
actual kidnapped recovery. Preserve all previous `results/archive/` baseline
files and the per-run results directories.

## T7 logging integration fix (Nov 30)

Dynamic obstacle confirmation can invalidate the remaining route and log
`ROUTE_INVALIDATED`, immediately followed by a `REPLAN_REQUEST` event.
`experiment_logging.EVENT_NAMES` now includes `ROUTE_INVALIDATED`; previously
this event raised a `ValueError` and crashed the Webots controller when the
blocker was first placed. The T3 tests now exercise this log sequence and
check that every literal controller event is registered. The fix does not
change obstacle geometry, A*, or planner clearance. Rerun the obstacle Webots
scenario to validate live behavior.
