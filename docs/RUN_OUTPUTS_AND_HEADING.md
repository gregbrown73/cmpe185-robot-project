# Heading arrows and per-run outputs

## MCL and robot arrows

- **Student route display:** red estimate with a black arrow showing that
  estimate's `theta`. During `LOST` or `LOCALIZING` this estimate is
  **provisional**, not a trusted unique location.
- **MCL display:** purple dot = encoder odometry, black arrow = odometry
  heading. Red dot/arrow = trusted MCL estimate **only when TRACKING**.
  Amber/orange crosses = current scan-consistent hypothesis locations; **each
  has its own heading arrow**. A hypothesis comprises `(x, y, theta, probability)`;
  locations can have different headings, even when their LiDAR scan scores match.
- Arrow direction uses the existing project frame: theta 0 = right/east;
  positive theta = anticlockwise in world coordinates (up on the display).
- Display-only changes: particle weights, MCL recovery thresholds, controls,
  and replanning behavior are unchanged.

## Where new Webots files go

```text
results/
  run_YYYYMMDD_HHMMSS_ffffff_pPID/
    mcl.csv                   # particle/recovery diagnostics
    student.csv               # controller diagnostics and events
    student.manifest.json     # configuration/metadata snapshot
    evaluation.csv            # Supervisor ground truth (never used by controller)
    evaluation_02.csv         # only if N was pressed; optional
```

One Webots controller startup/reset creates one run folder. The student
controller sends a **run identifier**, not location/ground truth, through its
existing telemetry channel to let the separate Supervisor process write
`evaluation.csv` into the same folder, even when processes start in either
order. The Supervisor opens its evaluation log on the first controller packet.
`N` starts another Supervisor evaluation segment *within the current folder*;
reset Webots for a completely new session/run folder. If no controller packet
arrives, no Supervisor CSV starts; check the student controller console.

The automated Task 1 runner writes `console.txt` alongside the corresponding
CSV files. Its scenario-suite summary gets its own `results/task1_suite_*/` folder.
`--bundle-results` remains supported for explicitly requested extra copies.

All new runs are under `results/`. The **legacy** result and diagnostic
folders are archived under `results/archive/results/` and
`results/archive/runlogs/`, respectively. The historical baselines and logs
remain byte-for-byte unchanged. The two user-provided November 23 Webots
trials have also been included as ordinary `results/run_*/` sessions. The independent `reference/` directory contains
static project reference data, not experimental run output. Older log paths
embedded in archive manifest files remain as historical provenance. Analysis
tools can find archived CSVs or accept an explicit path.

## Useful commands (project root)

```powershell
py tools/check_t5_recovery.py
py tools/analyze_run.py
py -m unittest discover -s tests -v
```

For the main `evaluation.csv` report, `analyze_run.py` also includes goal
events, recovery events, and final MCL diagnostics from the matching
`student.csv`, while keeping ground-truth data isolated from the controller.

For the health check, point to the matching `results/run_.../evaluation.csv` or
`results/run_.../student.csv` using `--profile student` as appropriate:

```powershell
py tools/check_run_health.py "results/run_.../evaluation.csv" --profile student
```

To inspect a specific run including matched ground truth:

```powershell
py tools/check_t5_recovery.py "results/run_.../mcl.csv"
```
