# T10 seed-1 / seed-3 uncertain-start recovery investigation

## Evidence from the uploaded results(9).zip

These are interrupted/failed two-goal smoke tests, not full T10 trial outcomes.

| Seed | Physical progress | Terminal state | Final pose error | Supervisor collisions |
| --- | --- | --- | --- | --- |
| 3 | A not reached; drove toward central blocker | localization_exhausted at 180.608 s | 0.064 m | 0 |
| 1 | A reached; advanced toward B; stopped in recovery | localization_exhausted at 267.168 s | 0.071 m | 0 |

Seed 3 enters CAUTIOUS at 24.128 s, repeatedly confirms dynamic obstacle cells (about 28 in the center corridor), and leaves CAUTIOUS at 48.832 s. Its raw MCL score falls to approximately 0.52 while the pose error is still around 6 cm. The obstacle layer is cleared when cautious mode is demoted. Seed 1 enters CAUTIOUS at 57.504 s, reaches A at 114.464 s, and leaves CAUTIOUS at 134.976 s; the raw scan score is near the previous 0.80 continuation threshold. Both trials then spend a long time in bounded fallback recovery, often turning close to a detected obstacle.

## Targeted changes

1. Update provisional LiDAR obstacle votes *before* the cautious-continuation gate if the previous cautious pose remains spatially consistent. Previously this was only done later in the routing branch. Never register these cells in the trusted static map.
2. For already-established cautious movement, score wall-visible LiDAR endpoints separately from endpoints near currently **confirmed** provisional obstacle cells. Keep the raw MCL score and particle weights unchanged. Require at least two masked beams, at least 10 unaffected beams and >=35% of the scan unaffected; ignore this score entirely when occlusion is unconfirmed. These are conservative evidence conditions, not a ground-truth localization shortcut.
3. Permit a modest 0.74 (instead of 0.80) scan-score continuation floor for existing cautious movement without a confirmed occluder; initial entry remains 0.85. Where a blocker is confirmed, the previously configured 0.55 continuation floor remains, supplemented by unoccluded-ray evidence.
4. Emit one detailed console message on each cautious demotion recording raw scan score, optional occlusion-adjusted score, confirmed obstacle count and gate reason.

No change to A* clearance, route geometry, localization TRACKING acceptance, seed-to-layout mapping, kidnapped recovery gating, SLAM learned-map navigation, odometry baseline, or the required experiment matrix. MCL remains 200 particles and 40 LiDAR beams.

## Verification

- 319 Python unit/regression tests passed, static validator passed, deterministic baseline completed A/B/C/HOME without collision.
- New focused tests cover confirmed occlusion, no-occluder rejection, minimum unoccluded-ray count, and controller call order.
- **Actual Webots seed-1 and seed-3 outcomes are not yet verified**. The recorded score dip may have causes other than the currently confirmed obstacle cells. If it still demotes, inspect the one-time CAUTIOUS diagnostic before changing another threshold.

## Windows CMD retests (separate runs)

    py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
    py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 1

Do not replace official 50-trial data with quick smoke outcomes. Save both runs, including failures.
