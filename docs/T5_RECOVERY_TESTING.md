# Task 5 - MCL recovery hardening and Webots verification

This is an incremental T5 change on top of the existing T1/T2/T3 project. It is **not** a
replacement MCL implementation or a new mapping/navigation task.

## What changed

- `localization.py`: recovery now compares the leading hypothesis's average
  LiDAR agreement against **every** alternative, including a scan-consistent
  alternative with small posterior probability. A low-probability alias can no
  longer be silently ignored when deciding to resume navigation.
- `localization.py`: the ambiguity classification is refreshed when a new
  translated view arrives; stale ambiguity is cleared if all candidate scan
  matches become poor.
- `localization.py`: two additional **debug-only** diagnostics report whether
  there has been enough translated evidence to evaluate ambiguity and the
  leading hypothesis's scan-fit gap to its strongest alternative. The fixed
  `get_diagnostics()` public API and `Pose2D` update return stay unchanged.
- `mcl_debug.py`: these two debug fields are appended to new MCL CSV logs;
  original log columns and prior CSV files are untouched.
- `visualization.py`: the MCL display shows `collect` (still gathering new
  viewpoints), `compare` (enough evidence, still evaluating), or `ambiguous`
  instead of a hard-to-interpret abbreviated `amb: no` field.
- `tests/test_task5.py`: adds explicit regressions for missed low-probability
  aliases, genuine resolution, clearing stale ambiguity, and API stability.
- `tools/check_t5_recovery.py`: an offline MCL log summary. Optional Supervisor
  comparison is used **only after a run**, never by the student localizer.

Nothing was changed in `worlds/`, `maps/`, `config/`, `navigation.py`,
`project_starter.py`, or the production evaluation Supervisor. The historical
`results/archive/results/baseline_*` and `results/archive/runlogs/baseline_*` contain the unchanged historical baseline files.

## Quick offline checks (Windows PowerShell or CMD, from project root)

```powershell
py tools/validate_project.py
py -m unittest discover -s tests -v
py tools/run_task1_scenarios.py --skip-webots
py tools/simulate_baseline.py
```

The final command checks the unchanged deterministic baseline logic. It writes
new results; it does not replace previous baseline experiment files. The Python
unit suite can run without Webots.

## Manual Webots test: exactly one `K`

1. Open `worlds/cmpe185_indoor_delivery.wbt` in Webots R2025a.
2. Reset and start normally (MCL mode and nominal initialization are already
   configured). Allow the robot to reach `TRACKING` and begin navigating.
3. Focus the Webots 3D window and press **K once**. Do not press `K` again in
   the same trial. Multiple K presses make a recovery trial hard to interpret.
4. Check that MCL goes to `LOST`, route following pauses, and the robot makes
   bounded sensing movements. The MCL display should show multiple amber
   hypotheses and the `collect` label while views accumulate.
5. After at least **0.35 m translated motion and 10 translated observations**
   (visible as `move:0.35m/10` or greater), check whether the belief becomes:
   - `TRACKING` with one well-supported pose; normal route planning should
     resume from that pose (and the event log should record recovery); or
   - `LOCALIZING` with multiple scan-consistent modes. This is a valid and
     **safe** result in this symmetric environment; the robot must **not**
     drive on a guessed pose.
6. If the bounded recovery motion ends while modes remain ambiguous, the robot
   should stop rather than drive toward a goal. An inconsistent set of scans
   may legitimately leave the state `LOST`. Watch for any wall collisions.
7. Run the log checker from the project root:

```powershell
py tools/check_t5_recovery.py
```

By default it selects the newest `results/run_*/mcl.csv` (older `results/archive/runlogs/mcl_*.csv`
are still supported). For a particular run:

```powershell
py tools/check_t5_recovery.py results/run_YYYYMMDD_HHMMSS_ffffff_pPID/mcl.csv
```

The checker now automatically finds a matching `evaluation.csv` in the same
run folder. You can also specify `--evaluation` explicitly for historical CSVs.

A reported `TRACKING` transition is **not** proof the pose is correct. Compare
against ground truth using the evaluation logs; that data must never be wired
into the student controller.

## Automated Webots trials

The existing runner supports a reproducible single-kidnap test and a sweep:

```powershell
py tools/run_task1_scenarios.py --scenario kidnap --kidnap-time 20 --kidnap-duration 140
py tools/run_task1_scenarios.py --scenario kidnap_sweep
```

If Webots is not discoverable, pass `--webots "C:\path\to\webots.exe"`.
Close other running Webots simulations before using the automated runner. The
runner temporarily swaps in `tests/webots/evaluation_supervisor_task1.py` and
restores the original production Supervisor when it exits normally or raises
an exception. Its summary treats a verified, correctly represented symmetric
multi-modal belief as a **safe outcome**, not as uniquely successful recovery.
A `PASS` in that case does **not** mean MCL selected the correct pose.

## What your earlier screenshot indicates

The screenshot had four strong hypotheses and only about **0.28 m of translated
motion / 7 observations**. That is before the existing ambiguity evidence
thresholds of 0.35 m and 10 views. The revised MCL display explicitly reports
`collect` until those thresholds are reached.

**Important limitation:** A LiDAR/odometry system cannot uniquely determine
which of several perfectly symmetric configurations it occupies if all
subsequent observations are identical. This change avoids false `TRACKING` and
makes those cases diagnosable. It does **not** guarantee unique recovery from
all kidnapped positions, modify the map, add visual landmarks, or introduce
Supervisor ground truth into the student algorithm. Distinguishable locations
should still converge; test that behavior in Webots before calling T5 complete.
