# T10 uncertain start: seed 1 vs seed 12 and concrete goal-handoff fix

## Input evidence

Source: `results(7).zip` provided November 30, 2026. Both runs were made with
`cmpe185-robot-project-T10-results6-exhausted-goal-handoff-fix`.

| Item | Seed 1 | Seed 12 |
|---|---|---|
| Uncertain actual start | (2.00, 1.65, -0.90) | (-2.65, 1.65, 0.55) |
| First TRACKING | Never | 12.064 sim s |
| First cautious route | 80.992 sim s | Not needed |
| Ground-truth A reached | 255.168 sim s | 22.976 sim s |
| A -> B controller handoff | No | Yes, at 24.256 sim s |
| End | 439.68 sim s; A only | 47.04 sim s; A reached, B active |
| Final position error | approx. 0.088 m | approx. 0.017 m |
| Observed 2-goal smoke success | No | Not yet: run ended with 1/2 goals |

**Important:** seed 12 changes physical starting pose AND MCL RNG seed. Its good
performance does not demonstrate that seed 1's location can localize or handoff.
A successful seed 12 case must not substitute for a required different seed.

## Confirmed software defects

1. `StudentLocalizer.initialize` set `_initialization_mode` to `global_free_space`
   but then called `_reset_runtime_state`, which unconditionally reset the flag
   to `nominal`. Therefore `get_debug_diagnostics()` reported
   `recovery_initial_global_start=False` in uncertain-start runs even though
   the configured initialization used global free space.
2. `get_debug_diagnostics()` did not include `top_hypothesis_probability`.
   Provisional goal handoff read the absent field as zero, even when the MCL
   CSV recorded 1.0 for the best hypothesis. This produced the exact recorded
   blockers `not_global_start,low_hypothesis_probability`.

These two **controller-side gate bugs** explain why the robot stayed at A with
an estimated 7 cm goal distance despite substantial scan evidence. They are
separate from MCL's strict global pose trust criterion: in seed 1 the rival
scan-score margin was 0.028 against a 0.05 threshold, so staying cautious was
not inherently a bug.

## Exact changes

- Restore the actual initialization mode immediately after transient-state
  initialization, leaving nominal starts nominal.
- Include the leading posterior recovery hypothesis probability in the
  localizer's debugging/evidence dictionary, using the same probability
  calculation as the MCL CSV.
- Add four tests covering both initialization modes, probability consistency,
  the recorded seed-1 provisional gate, and the kidnapped/nominal exclusion.

Do NOT change Supervisor truth access, goal tolerance, recovery trust thresholds,
T7 safety, SLAM, or the 50-trial plan as part of this isolated repair.

## Test commands (Windows CMD from project root)

```cmd
py tools\run_checks.py --full --baseline
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 1
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 12
```

The smoke test passes only when Supervisor independently records both A and B.
An earlier accurate pose, `TRACKING`, or a student-only goal event is not enough.
Only after seed 1's Webots run advances and reaches B should we consider
repeating official full-length data collection.
