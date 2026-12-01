# T3 / T5 live validation status (2026-11-23)

## Folder layout

All new controller, MCL, and Supervisor data are written into the same
`results/run_<timestamp>_p<PID>/` folder. Task 1 scenario summaries are in
`results/task1_suite_*/`. Archived original records and baselines are under
`results/archive/`; their file bytes have not been edited.

The supplied ZIP of two Webots trial sessions was imported without editing the
CSV or manifest contents:

- `results/run_20261123_152624_128227_p17000/` — nominal mission.
- `results/run_20261123_153306_789905_p12040/` — kidnapped recovery.

Those **historical manifests** still contain absolute file paths from the
user's computer and a null `random_seed` field. They have intentionally NOT
been rewritten; the current software now records the actual MCL seed.

## What the observed trial proves

| Metric | Nominal | Kidnapped |
| --- | --- | --- |
| Final MCL state | TRACKING | LOCALIZING |
| Supervisor goals reached | 4/4 | 0/4 |
| Collision episodes | 0 | 0 |
| Mission complete | yes | no |
| Final estimated pose error | 0.034 m | 4.000 m (untrusted multi-modal estimate) |
| Recovery alternatives | none | 4 |
| Active actions / fallback cycles | 0 / 0 | 12 / 6 |
| Translated evidence | n/a | 3.492 m / 97 translated views |
| Wall-rejection count | 0 | 0 |
| Motion stop reason | n/a | movement budget 24/24 reached |

The kidnapped run switched from TRACKING to LOST at about 41.09 seconds and
from LOST to LOCALIZING at about 56.61 seconds. It stopped exploratory motion
at about 182.94 seconds, while Webots continued sampling until 589.73 seconds.
There was no `LOCALIZATION_RECOVERED` event in this trial. Four hypotheses
remained scan-consistent, with a best-competitor score gap of only 0.001174.
This is a safe failure to **uniquely** relocalize, not a successful recovery.

The wall filter's 0 rejections means this trial does not demonstrate actual
invalid-particle rejection in live Webots; that behavior is currently
covered by unit tests, not by this trial.

## T3 / T5 state

**T3 tooling:** event logging, per-run configuration manifest, separate
Supervisor truth, route-independent student health profile, analysis scripts,
and scenario runner are implemented and tested offline. The analysis script
now combines same-session Supervisor truth with student event/diagnostic
fields when summarizing `evaluation.csv`, without changing either raw log.
The recorded RNG seed is wired to the actual MCL RNG (default 185), so
metadata matches behavior. T3 can be considered implementation-complete, subject to a final
Webots run with the renamed output folder.

**T5 runtime:** MCL state machine, one-shot recovery event, multi-hypothesis
search, active exploration, bounded safety, and footprint collision checks
are implemented. Its **unresolved validation goal** is a kidnapped trial
where the environment offers genuinely distinguishable LiDAR observations
and recovery returns to a ground-truth-accurate TRACKING pose. Do not relax
confidence thresholds merely to force convergence in symmetric geometry.

## Recommended next steps (not automatically added to navigation)

1. Run one single-K trial from a less symmetric location, preferably near a
   distinctive existing junction or obstruction, to test successful recovery
   and the `LOCALIZATION_RECOVERED` -> replan event path.
2. If the geometry cannot break the remaining aliases, add a known,
   mapped, physically observable asymmetric landmark or use another sensor;
   repeating indistinguishable views or raising the action budget alone
   cannot resolve exact symmetry.
3. Validate the new `results/` output folder once in live Webots, then
   proceed to T6/T7 rather than broadening T5 indefinitely.

From the project root:

```powershell
py tools/validate_project.py
py -m unittest discover -s tests -v
py tools/check_t5_recovery.py
py tools/analyze_run.py
py tools/check_run_health.py "results/run_20261123_152624_128227_p17000/evaluation.csv" --profile student --require-complete
```

The included baseline/reference data are for comparison, not output paths
for new sessions.
