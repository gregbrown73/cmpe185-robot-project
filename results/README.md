# All output in one results folder

New Webots sessions are written into separate `results/run_.../` directories:

```
results/
  run_YYYYMMDD_HHMMSS_ffffff_pPID/
    mcl.csv                  # MCL states, hypotheses, and exploration status
    student.csv              # controller diagnostics and events
    student.manifest.json    # experiment configuration
    evaluation.csv           # Supervisor ground truth (evaluation only)
    evaluation_02.csv        # optional: press N for another evaluation segment
  archive/
    results/                 # untouched historical result files and baselines
      baseline_original_0574/
      baseline_calibrated_05691/
      ...
    runlogs/                 # untouched historical MCL and validation logs
      baseline_original_0574/
      baseline_calibrated_05691/
      ...
```

All 36 historical files were moved into `archive/` without changing their
contents or names. No new file is written in the legacy `runlogs/` location; all new
sessions and historical archives are contained within `results/`. The original records still have their original
paths embedded in some manifests; those are historical provenance, not live
paths. `tools/check_t5_recovery.py` and `tools/analyze_run.py` continue to
recognize the archived legacy CSVs.

### Recovery status

If active localization cannot find a safe, informative direction, it prints
one fallback notice to the Webots console and attempts a bounded fixed-pattern
cycle. If movement budget or repeated blocked actions exhaust the attempt, it
prints one `Recovery exploration EXHAUSTED` notice and stops the robot.
**Webots itself keeps running.** MCL may still report `recovery_active=1`:
that flag is about the *belief search*, not physical motion. The new MCL CSV
fields `active_exploration_strategy=exhausted` and
`active_exploration_stop_reason=...` explicitly distinguish the conditions.

To inspect the latest session:

```powershell
py tools/check_t5_recovery.py
py tools/analyze_run.py
```
