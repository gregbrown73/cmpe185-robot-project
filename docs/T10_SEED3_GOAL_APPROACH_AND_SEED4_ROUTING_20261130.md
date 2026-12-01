# T10 follow-up: seed 3 goal approach and seed 4 route selection

## Source
Reviewed the user-uploaded `results(20261130-193053).zip` and the existing
T10 controller, route manager, and 5-cm planning map. This patch starts from
`cmpe185-robot-project-T10-seed3-4-stable-recovery-handoff.zip`.

## Evidence
- Seed 1 uncertain-start: **2/2** ground-truth smoke goals, 0 collision
  episodes. This remains our working regression case.
- Seed 4 uncertain-start: **2/2** ground-truth smoke goals, 0 collision
  episodes. The A->B route took the lower central passage after the provisional
  dynamic layer triggered further replans. Its route version advanced about 79
  times, so this is not evidence that the alternative upper route was unsafe.
- Seed 3 uncertain-start: **1/2** ground-truth smoke goals, 0 collision
  episodes. The robot physically crossed within 0.189 m of A at ~87.3 s, and
  its estimated pose passed within 0.036 m of A. Cautious permission was lost
  at ~85.7 s, when its LiDAR score was ~0.526 with a stable particle cloud.
  The recovery fallback continued past A into the upper-left wall vicinity;
  the student never switched to B. The failure is not simply inability to
  reach A or collision with the red blocker.

## Changes
1. **Bounded near-goal scan grace for uncertain-start cautious travel.** After
   a mature (>2 m, >60 independent observations), geographically separated
   and stable global-start hypothesis has already entered cautious navigation,
   allow at most 20 consecutive distinct borderline scan observations while
   within 0.45 m of the currently pursued or just-completed intermediate goal.
   Raw scan must still score >= 0.46, competitor margin >= 0.025, and all
   existing particle-cloud and encoder pose-jump checks remain active. This
   grace cannot start cautious mode, apply to kidnapping, or authorize HOME
   completion. Its purpose is to prevent an isolated close-wall scoring dip
   from switching the robot into unrelated fallback motion during goal arrival.
2. **Intermediate goal handoff during the short grace** uses the same mature
   evidence, requires the current estimated goal distance <= 0.10 m and the
   gate to remain active, and does not promote MCL to TRACKING. The Supervisor
   is NOT consulted by the robot controller.
3. **Geometry-based adaptive clearance preference** now accepts a safe
   10-cm-inflated route when it shortens travel by >=0.20 m instead of >=0.60 m.
   The actual A->B standard clearance path on the given fine grid is about
   7.47 m; a collision-checked narrow-clearance candidate is about 7.22 m.
   The C->HOME default route continues to use 20-cm clearance in the same
   static-only geometry. No goal-specific waypoints or fixed corridors were
   programmed. Dynamic LiDAR obstacles still invalidate unsafe routes; the
   upper path is NOT guaranteed if observed cells block it.

## What has not changed
- MCL weighting, global TRACKING promotion, kidnap safety, red obstacle
  detection, motor speeds, and SLAM learned-map navigation.
- Official T10 goal scoring still uses all four ground-truth goals.
- The planned experiment matrix remains 50 trials (40 required + 10 SLAM).
- MCL remains at 200 particles / 40 selected LiDAR beams.

## Verification and next test
- Run `py tools\run_checks.py --full --baseline`.
- Rendered two-goal smoke test, seed 3:
  `py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3`
- Recheck seed 4 with the same command using `--seed 4`.

Unit tests verify that the grace expires, rejects kidnap/low-quality/far-away
hypotheses, and can advance only a valid intermediate goal with the
estimated pose. Real Webots success is **not** yet established.
