# T10 follow-up: seed 4 boundary-induced relocalization and seed 3 goal validation

## Evidence reviewed (November 30, 2026)

User-provided `results(20261130-194307).zip` contains two uncertain-start smoke trials.

- **Seed 3:** Simulated through 333.952 s, then user-stopped. Its *student* goal index advanced past A, B and C, while the **Supervisor still counted 0 physically reached goals**. At the student A handoff (86.784 s), the estimated goal distance was approximately 0.10 m but the actual distance to A was **0.216 m**, just outside the evaluator's 0.20-m radius. No collision episodes recorded. This run is **not** a successful A+B smoke test, regardless of the student's display.
- **Seed 4:** Physically reached A; student changed to B, then suddenly lost localization at **103.648 s** with about 4-5 cm position error immediately beforehand. Both mirrored recovery modes, at approximately (-1.416613, 0.466919, -0.079014) and (1.416613, -0.466919, 3.062578), were rejected by the static-grid swept-footprint test during an approximately **0.00114 m** increment. Both prior poses were footprint-valid, but the increment crossed the grid boundary. The localizer discarded both modes, restarted global localization, and eventually exhausted recovery. There were 0 collision episodes. The Supervisor stopped this run after 229.664 s with 1/2 smoke goals reached.

## Changes

1. **Bounded grid-boundary hold in `StudentLocalizer._update_recovery_hypotheses`.** If *every* recovery mode is rejected by a tiny step (at most 0.02 m) and all preceding mode positions are footprint-valid, retain those poses at their last valid coordinates rather than immediately reseeding the entire map. Count the accumulated unmodeled translation; if it exceeds 0.08 m or a larger move is rejected, the original global-recovery path remains in force. This does not permit a hypothesis to move into a wall.
2. **More conservative provisional goal acceptance during global unknown starts.** While a global-start robot is still `LOCALIZING` and following a cautious route, its student-side intermediate-goal radius is reduced from 0.10 m to 0.06 m. The official Supervisor tolerance remains 0.20 m. Once trusted `TRACKING` begins, student goal acceptance returns to 0.10 m. Baseline and SLAM are unaffected.
3. Add five targeted tests reproducing the exact seed-4 footprint failure, finite hold budget, large-step rejection, and conditional goal tolerances.

## How to test

From the extracted project root on Windows:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

Then repeat for seed 3:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
```

**Acceptance:** Supervisor ground-truth goal counter must reach 2/2, no collision episodes, and the student must not lose all map-relative hypotheses at the seed-4 corridor boundary. Seed-3 student-goal progression alone is not acceptance.

## Verification and remaining risks

- 342 Python tests, static validation and deterministic 4-goal baseline passed offline.
- Actual Webots verification remains outstanding. The boundary hold may preserve the correct pose long enough for a safe heading correction; if the robot keeps pushing into the same mapped wall, the 0.08-m budget intentionally forces re-localization.
- No modifications to SLAM's learned-map navigation, the original baseline, or the T10 seed/scenario matrix. Do not erase or reclassify intentionally stopped runs as successes.
