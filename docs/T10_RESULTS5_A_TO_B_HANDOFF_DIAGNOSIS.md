# T10 uncertain-start A-to-B handoff follow-up (results(5).zip)

## Verified Webots data

- Trial: `uncertain_start_t01_full_student_method`, seed 1; requested start `(2.0, 1.65, -0.9)`.
- Simulator stopped with reason `stalled` at 469.44 s, goal target 2, actual ordered ground-truth goals reached **1**. Two-goal smoke criterion **FAILED**.
- The robot reached A at approximately t=260 s and stopped near it around t=270 s. The final estimated pose `(-3.182891, 2.132016)` was about 0.070 m from goal A `(-3.2, 2.2)`. Controller kept active goal A and reported `route_waiting` for approximately 200 s.
- Final localization error: approximately 0.09 m, with no Supervisor collision episodes. The overall trial position RMSE was 1.015 m because early localization was wrong.
- MCL stayed `LOCALIZING` (unconfirmed). At the stop: recovery translation 7.832 m, 218 independent observations, dominant probability 1.0, compact dominant spread ~0.104 m, scan score ~0.890, and competing scan score margin ~0.028 (below strict 0.05 global confirmation).

## Code changes

- Preserve strict `TRACKING` and final-HOME requirements. A/B/C provisional handoff remains guarded by a good, compact, translated MCL hypothesis and robot-estimated goal distance (0.10 m tolerance); **never** use Supervisor data.
- Use `recovery_initial_global_start` from the localizer diagnostics as the authoritative flag for permitting global uncertain-start provisional handoffs. Use the controller initialization-mode setting only as fallback when diagnostics lack this field. The initial-global flag is false for nominal-start kidnapped recovery.
- Add a one-time detailed denial report (`[T5] Goal handoff held`) if the robot-estimated goal is within tolerance but cannot advance. It includes the failed gate condition(s) and localizer's actual global-start flag to identify any remaining real-Webots mismatch.
- Add replay regressions using the exact final MCL values from the uploaded case, and enforce the nominal-start kidnap exclusion.

This is a targeted integration/diagnostics correction. The available offline logs reproduce eligibility, but do not establish the precise reason the previous Webots build failed to call the handoff. The new code should be validated live before claiming success.

## Verification

- Full offline Python suite: 303 passed.
- Static project validation: passed.
- Deterministic original-waypoint baseline: four goals, zero collision checker events.

## Next command

From the extracted project root:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method
```

If it still fails, preserve `results/task10_suites/<latest>/` and the Webots console. The first `[T5] Goal handoff held` line will identify the unmet condition. If it passes, run a single-seed official full-length sample before changing the complete 50-trial dataset.
