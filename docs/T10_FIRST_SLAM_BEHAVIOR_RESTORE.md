# T10: Restore earlier MCL/A* behavior for full unattended trials

## Why this release exists

The late-November Webots smoke logs show recurring blocked-route replans and
uncertain-start recovery exhaustion. The additional A* cooldown, weak-hypothesis
exploration scoring, scan-margin restriction on provisional motion, and extra
uncertain-start cautious gate were introduced after the first T9-T11 SLAM
integration snapshot. They were not demonstrated to improve repeated Webots runs.

This release selectively restores the MCL/A* code from the earliest T9-T11
SLAM integration snapshot, instead of replacing the whole project with an
old T5-T8 checkout. The SLAM implementation, occupancy mapping, separate popup,
seeded scenarios, automatic stop/resume, and trial metrics remain available.

## Changed / restored

- Restored `cautious_navigation.py` and `active_exploration.py` from the first
  SLAM integration, including the earlier short-lookahead viewpoint selection
  and the original cautious-navigation transition. *Cautious is NOT globally
  confirmed localization.* A highly concentrated but incorrect hypothesis can
  still lead to erroneous provisional driving; evaluate with Supervisor only.
- Restored the first-SLAM controller's obstacle-triggered A* replan logic:
  immediate obstacle-version check, no extra time-based wait state.
- Restored the prior 0.60 m minimum saving before using narrow 0.10 m wall
  clearance; physical collision/emergency-stop rules remain unchanged.
- Restored the first-SLAM global-refresh option to disabled for this comparison.
- Retained the user's 200 MCL particles and 40 LiDAR beams, maximum configured
  driving speed, separate extension modes, and static/dynamic map behavior.
- Increased the bounded information-seeking action budget to 48 to give
  uncertain-start localization a longer chance to collect translated scans.
  The recovery algorithm still stops safely if that finite budget exhausts.
- **Quick uncertain-start only:** simulation timeout 480 s and no-progress
  timeout 210 s, versus other smoke cases' 240 s / 95 s. Explicit
  `--duration` and `--stall-seconds` flags override these defaults.
- The official 50-trial data collection remains 900 s per trial, 180 s
  no-progress timeout, four-goal completion requirement, and matched seeded
  placements. SLAM runs ONLY nominal and blocked-route scenarios.
- Experiment snapshots now hash the cautious/exploration/route/obstacle code.

## Validation and limitations

Offline regression tests, static project validator, and deterministic baseline
were run. No real Webots run can be performed in this environment; don't
claim the restored MCL, blocked route, or kidnapping has passed live acceptance.
The official runner records any simulation timeout, stall, terminal recovery
exhaustion, or other failure; such records should be included in results.

## Windows CMD usage from the project root

**Targeted quick smoke (two physical goals A and B; with longer uncertain-start window):**

```
py tools\run_checks.py --full --baseline && py tools\run_task10_matrix.py --quick --execute --scenarios nominal uncertain_start blocked_route --methods full_student_method
```

**Full required 40 + SLAM extension 10 = 50 unattended Webots runs, no 3D rendering:**

```
py tools\run_task10_matrix.py --include-slam --execute
```

`--no-rendering` is on by default: do NOT add `--rendering` for fastest trials.
A run finishes on four goals, stall, recovery exhaustion, simulation timeout,
or host process timeout, and the runner continues with the next case.

To resume a suite after manually interrupting the runner, supply its folder:

```
py tools\run_task10_matrix.py --resume results\task10_suites\YOUR_SUITE_FOLDER --execute
```

Results include `record.json` per trial plus aggregate tables. Smoke results
are NOT accepted as full data. Do not overwrite or cherry-pick unsuccessful
trial records.
