# T9/T10 repeatable, unattended experiment runner (November 30, 2026)

## Experimental scope, per primary assignment PDF

The mandatory method comparison is **odometry baseline vs MCL + A* + dynamic
avoidance**. These two methods each run five trials for each of four scenarios:
nominal, uncertain start, blocked route, and kidnapped robot. That is **40
required trials**. The optional **SLAM extension** runs only five nominal and
five blocked-route trials, adding **10 extension trials** (50 total). The
occupancy-mapping extension remains in the project for demonstration but is
**not** a separate experiment method. SLAM is not required to recover from
kidnapping or a globally uncertain start.

The supplied static occupancy map is available to the original MCL/A*
controller and to the evaluation-only variant validator, but never to the
SLAM navigation/localization pipeline. Only Supervisor-side code selects
perturbations and accesses ground truth.

## Windows CMD from the project root

First validate all offline tests and preview the full matrix (neither launches Webots):

```cmd
py tools\run_checks.py --full --baseline
py tools\run_task10_matrix.py --include-slam
```

**Quick smoke suite:** seven short, automatically terminated sessions (one
baseline nominal, all four MCL+A* scenarios, two SLAM extension scenarios).
Each is limited to 240 simulated seconds, or automatically ends earlier if it
has made no meaningful translation/goal progress for 95 simulated seconds.
Shortened runs are **not the official quantitative dataset**; they can quite
normally time out without having reached four goals.

```cmd
py tools\run_task10_matrix.py --quick --execute
```

**Full dataset:** 40 required trials plus 10 SLAM-only extension trials. These
50 cases run **without rendering**, one after another, without user keypresses:

```cmd
py tools\run_task10_matrix.py --include-slam --execute
```

Do not keep another Webots world running during these commands. Webots is
located automatically from PATH, WEBOTS_HOME, or the standard Windows installer
path. If it cannot be found, append
`--webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"`.
The `--rendering` option is available for diagnosis, not recommended for the
50-case unattended collection.

**Unattended exits:** the test-only Supervisor stops Webots after (1) both
truth goals and controller's mission completion, (2) a 30-second grace window
if truth reaches four goals but the controller never confirms, (3) a stalled
robot with no 0.15 m travel/goal progress for 180 simulated seconds, or (4)
900 simulated seconds. Separately, the host runner kills the Webots process
**and its child controllers** after a wall-clock timeout if Webots hangs.
A failed or incomplete case is recorded and **the suite proceeds to the next
case**. Event, failure, and timeout records are not dropped or silently
reclassified as success. A simulator hang may still consume up to the host
watchdog limit (default maximum of 300 seconds or 5 times the simulated
trial-duration cap); this is necessary to allow unusually slow machines.

**Resume without overwriting completed cases** (same seed/configuration):

```cmd
py tools\run_task10_matrix.py --resume results\task10_suites\YYYYMMDD_HHMMSS --execute
```

**Recalculate summary CSVs without rerunning Webots:**

```cmd
py tools\run_task10_matrix.py --analyze results\task10_suites\YYYYMMDD_HHMMSS
```

## Seed variation and validation

Seeds 185-189 correspond deterministically to five curated variants. Each
variant includes a collision-clear uncertain-start position/heading, a
collision-clear kidnap destination/heading, a red-block placement intersecting
**both** the baseline and A* routes toward Goal A, and a blocker/kidnap timing
schedule. The blocker is introduced after startup planning, then relocated
outside the world later in the run. `tools/scenario_variants.py` performs
fail-closed checks using the 5 cm occupancy grid, the robot's footprint,
red-block footprint, and reference initial routes. Scenarios and methods that
share a trial seed receive exactly the **same physical perturbations**.

Start, kidnap and blocker variants are evaluation-only. The student controller
does **not** use their coordinates to localize, plan or avoid obstacles.
Do not choose success-biased seeds after reviewing results; all failures
remain in the trial matrix.

## Result locations and what they mean

Results are collected under `results/task10_suites/<timestamp>/`:

- `matrix.json` saves the full trial schedule and source/config/map SHA-256 hashes.
- `<scenario>_tNN_<method>/console.txt` saves one Webots stdout/stderr stream.
- `<scenario>_tNN_<method>/record.json` records the stop reason, seed, perturbation
  settings, simulator exit code, and controller run folder.
- `progress.json` tracks cases already attempted and remaining.
- `trial_metrics.csv`, `aggregate_metrics.csv`, and `aggregate_metrics.json`
  score all runs, including failures and missing data. Completion times for
  incomplete runs remain blank.
- The linked `results/run_.../` folder preserves each trial's raw
  `evaluation.csv`, `student.csv`, manifest, mapping logs where applicable,
  and `task10_trial.json` containing the exact perturbation schedule.

**Do not assume a stop marker alone proves success.** The analysis checks both
the four ordered ground-truth goals and the robot's `mission_complete` flag.
The runner records supervisor stop reasons separately from success/failure.

## Limitations and work still requiring physical Webots validation

Offline unit tests and the dummy process-runner exercise prove plan generation,
variant clearance, sequential execution, process timeout, Supervisor restoration,
and output formatting. They do **not** prove that Webots will reach all four
goals or that the SLAM drift and MCL kidnapped recovery issues are solved.
Before freezing the 50-case final dataset, run the seven-case quick suite on
the target Windows machine and inspect `record.json`, `evaluation.csv`, and
`trial_metrics.csv` for each case. At maximum robot driving speed, collision
and localization reliability require extra scrutiny.

## Update: smoke tests stop at A and B (December 2026)

The seven-case `--quick` suite now asks the test-only Supervisor to stop as
soon as **both first ordered ground-truth goals A and B are reached**. The
blocked-route or kidnapped scenario action must occur first. There is **no
requirement to continue to C or HOME** in a smoke test; the production/full
T10 suite is unchanged and still requires all four goals plus the controller's
mission-completion flag. These quick trials MUST NOT be mixed into the T10
full-mission comparison data.

The smoke suite writes `smoke_results.csv` and `smoke_summary.json` next to the
usual trial metrics. The extra files report PASS/INCOMPLETE, observed goal
count, expected scenario perturbation, and stop reason; `trial_metrics.csv`
still uses the official four-goal success definition. In a failing uncertain
start or kidnapped run, two goals may never be reached. Such a case stops at
its stall/simulation/host timeout and is reported as INCOMPLETE, not PASS.

A new `task10_stop.json` is written by the *test-only* Supervisor in each
`results/run_.../` directory before Webots quits. Windows can terminate
simulator-controller stdout before forwarding the last `[T10-STOP]` message.
The runner reads the durable stop JSON to avoid misleading
`missing_stop_marker` messages when there was a clean timeout or completion.
If the stop JSON is genuinely absent, an exact simulation-duration match in
`evaluation.csv` can be labeled `simulation_timeout_inferred` (not a success).

**Quick command** (automatic, headless):

```cmd
py tools\run_task10_matrix.py --quick --execute
```

If interrupted by Ctrl+C, resume the recorded suite folder to avoid repeating
completed cases:

```cmd
py tools\run_task10_matrix.py --resume results\task10_suites\YOUR_SUITE_FOLDER --execute
```

The runner uses a 480-second real-time watchdog per quick Webots process by
default, in addition to the simulation stall and duration watchdogs. Slow
computers can override that using `--wallclock-timeout`. The five-seed official
50-trial plan is unchanged.

### Review of the interrupted quick test (Nov 30)

The uploaded console and CSVs show the student nominal and blocked-route
cases each reached three goals before the 240-second simulation cap; under
this new smoke definition they would have satisfied A+B. The uncertain-start
case exhausted recovery and reached zero goals. The kidnapped case continued
recovering but also reached zero goals. The nominal odometry baseline was
manually interrupted after about 23.7 simulated seconds, before reaching A.
No SLAM smoke cases from that interrupted suite are included. This is a
runner/acceptance improvement, **not** a verified fix for the remaining MCL
uncertain-start or kidnapped localization failure modes.

When MCL reports the terminal `localization_active_exhausted` state for five simulated seconds, the test-only Supervisor now stops that trial with `localization_exhausted`; this prevents an already-unrecoverable MCL case from blocking an unattended suite. It is recorded as a failure and does not change the production robot controller or loosen localization gates.
