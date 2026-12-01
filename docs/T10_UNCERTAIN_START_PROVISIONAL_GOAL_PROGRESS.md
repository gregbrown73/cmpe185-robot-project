# T10 uncertain-start: provisional goal progression (November 30, 2026)

## Evidence from uploaded results(3).zip

Case: `uncertain_start_t01_full_student_method`, seed 1, start `(2.00, 1.65, -0.90)`, 314.1 simulated seconds logged. The user-provided trial did not include a Supervisor stop marker, so it is treated as interrupted/incomplete rather than a confirmed simulation timeout.

- Ground truth reached Goal A at about 255.2 s, then stopped with one of two smoke goals reached.
- Last ground-truth pose: roughly `(-3.18, 2.22)`; estimated pose `(-3.18, 2.13)`; 0.088 m position error.
- 0 collision episodes; 7.80 m ground-truth path length.
- MCL stayed LOCALIZING because the competing scan score margin (~0.028) remained below its 0.05 global recovery threshold, even after 7.8 m of movement and 218 translated observations.
- Cautious A* was active. Route point index reached route count, but the mission goal index remained A and controller entered `route_waiting` indefinitely.

## Root cause

The controller allowed `cautious_navigation=True` to follow a route but only called `route_manager.advance_goal()` when `localization_state == 'TRACKING'`. Thus a legitimately reached intermediate goal could not progress to the next goal during a long, globally ambiguous uncertain-start localization.

## Change

`cautious_navigation.provisional_goal_advance_allowed()` allows advancing **intermediate** mission goals during uncertain-start `LOCALIZING` only when all of the following hold:

- already in active cautious mode under the global-free-space initialization;
- credible localization evidence (translated distance and independent scans, adequate measurement score, compact dominant particle cloud, dominant particle probability);
- another mission goal follows the one being reached.

The existing `route_manager.advance_goal()` still checks the unchanged 0.10 m internal estimated-position tolerance. Log events for this pathway are labeled `PROVISIONAL_GOAL_ADVANCED`, never `GOAL_REACHED` or `LOCALIZATION_RECOVERED`. The strict MCL `TRACKING` gate is unchanged. The final HOME goal cannot be accepted by this provisional pathway, so the student cannot claim a full successful mission solely from an unconfirmed pose.

This is an experimental, conservative mitigation for the observed A-to-B smoke-test deadlock, **not a fix for globally ambiguous MCL** and not proof that a provisional estimate is correct. Supervisor truth is used for scoring only, never as robot input.

## Verification

- Full Python regression: 299 tests passed.
- Static project validator: passed.
- Deterministic 23-waypoint baseline: four goals, no checker collision.
- Added five tests for safe intermediate progression, no kidnapped/final-HOME bypass, weak evidence rejection, goal tolerance preservation, and controller wiring.
- One-seed full-length plan: 10 trials (required two methods across four scenarios + SLAM nominal/blocked).
- Full plan: 50 trials (20 odometry, 20 MCL+A*, 10 SLAM).
- Live Webots behavior of this patched version: **not yet tested**.

## Recommended Windows CMD commands

First run only the two-goal uncertain-start check without rendering:

```cmd
py tools\run_task10_matrix.py --quick --execute --scenarios uncertain_start --methods full_student_method
```

If this **reaches A and B** while staying collision-free, perform a full-length one-seed check across the complete method/scenario matrix, without rendering:

```cmd
py tools\run_task10_matrix.py --trials 1 --seed 1 --include-slam --execute
```

After review, to collect all 50 official full-length trials, no rendering:

```cmd
py tools\run_task10_matrix.py --include-slam --execute
```

The 50-trial collection should be performed on one frozen source/configuration. Do not combine it with pre-fix results. Each trial is separately recorded and automatically advances after completion, simulated-time limit, stall, or host-side timeout. The four-goal official scoring is unchanged.
