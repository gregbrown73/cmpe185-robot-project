# T10 uncertain-start seed 3/4: cautious-localization continuity

## Source and scope

Inspected `results(10).zip` (runs at 11:03:13, 11:04:43, and 11:06:49 on November 30, 2026) and changed only `controllers/project_starter/cautious_navigation.py`. The original MCL weighting, global hypotheses, A* planner, dynamic obstacle memory, initial cautious entry rules, strict `TRACKING` requirements, SLAM, baseline, and experiment seeds are unchanged.

## What the runs actually show

| Seed | Start | Ground-truth goal progress | Stop | Approximate position error at demotion |
|---|---|---|---|---|
| 1 | (2.0, 1.65, -0.9) | A and B | `smoke_goals_reached`, 191.84 s | No demotion |
| 3 | (2.75, -1.6, 1.1) | 0 goals | `localization_exhausted`, 217.95 s | 0.12 m |
| 4 | (-2.7, -1.55, -1.2) | 0 goals | `localization_exhausted`, 166.18 s | 0.06 m |

Both failed seeds initially localized close to the true pose and entered cautious route following. Seed 3 was demoted at 74.368 s; seed 4 at 43.104 s. Their recovered hypotheses were concentrated (top probability approximately 1.0 and dominant spread ~0.11 m), with a positive LiDAR score-margin over alternatives. Both thereafter spent most of the remainder in bounded localization recovery; no collision episodes were recorded.

## Root cause addressed

The `CautiousNavigationGate` used a scan-score continuation floor of **0.55** while a provisional obstacle cell was still confirmed and **0.74** once those short-TTL cells expired. This allowed an obstacle-memory expiration to revoke a geographically consistent, well-observed cautious route without any new pose jump or emerging competing hypothesis. At the demotions the recorded scores were ~0.5687 (seed 3) and ~0.7061 (seed 4): both above 0.55 but below 0.74.

## Fix

For **already-established** provisional navigation from `global_free_space` initialization only, the 0.55 continuation floor is also allowed after the ephemeral obstacle cells expire, provided all of these hold:

- At least **2.0 m** traveled across localization observations.
- At least **60** independent recovery observations.
- A scan-score advantage of at least **0.02** against the strongest competing global mode.
- The existing top-mode, runner-up, dominant particle fraction, position/heading spread, recovery-active, and encoder-consistency checks still pass.

The low-score continuation is **not** available on first entry, to normal/kidnapped starts, to unstable or jumping pose estimates, or to a severely mismatched scan below 0.55. It does not declare `TRACKING`. LiDAR emergency stopping, inflation, and obstacle safety still apply.

This is evidence-backed provisional motion, not proof of a unique global pose. The full Webots retest remains necessary. The underlying scan-score discrepancy near some walls/crates may still need further investigation if the robot later loses localization again.

## Tests

- `python tools/run_checks.py --full --baseline`
- New `tests/test_t10_seed34_cautious_evidence.py` checks both saved-demotion scenarios and guards for weak/young/nominal/competing/pose-jumping hypotheses.
- The standard 50-case T10 plan, seeds 1-5, and SLAM-only extension scenarios are unchanged.

## Focused live checks

From Windows CMD in the project root, run separately:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

The two-goal smoke passes only if the Supervisor sees A **and** B. Both can still fail on route blocking, goal progression, or other localization issues. Do not launch the official 50-trial dataset based on offline tests alone. Existing results remain the pre-change evidence.
