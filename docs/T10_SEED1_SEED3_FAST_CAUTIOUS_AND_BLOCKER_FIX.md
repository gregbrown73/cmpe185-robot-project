# T10 seed-1 / seed-3 cautious speed and blocker-continuation review

## Evidence reviewed

Uploaded `results(8).zip`, especially `run_20261130_104156_357661_p9360` (seed 1) and `run_20261130_104436_130887_p20500` (seed 3).

- Seed 1: the physical robot reached Goal A and continued toward B while remaining in `LOCALIZING` with `CAUTIOUS` navigation. The session ended at 294.144 simulated seconds with 1 ground-truth goal, no complete two-goal smoke result, and roughly 0.078 m final position error. The controller's normal cautious-drive speed had been capped at **0.035 m/s**.
- Seed 3: MCL converged to a compact, accurate pose and entered cautious navigation at ~93.6 s. Near the center movable blocker the map-agreement score fell to roughly **0.588**, while the highest recovery hypothesis still held ~1.0 probability and position error remained ~0.05 m. The old cautious **continuation** floor of 0.60 caused `CAUTIOUS_NAVIGATION_STOPPED` at 175.712 s. The provisional obstacle layer was then cleared; fallback exploration could not safely move through the object, and the runner eventually stopped at 269.248 s with reason `localization_exhausted`.
- The Supervisor logs recorded no collisions in these two trials. A low final position error does not independently prove unique global localization, so confirmed `TRACKING` evidence remains stricter.

## Surgical changes

1. Removed the two arbitrary cautious-route forward-speed limits of 0.035 m/s and the cautious-only +/-0.30 rad/s angular-speed limit. The normal waypoint follower now sets cruise up to the configured wheel ceiling (0.1256 m/s) whether MCL is in `TRACKING` or cautiously using an unconfirmed pose.
2. Raised the configured *forward* speed of bounded localization sensing moves from 0.045 to 0.1256 m/s. Motion remains conditioned on live front clearance, while turns and sensor observations still require time; this does not mean the robot drives forward at full speed at all moments.
3. For **already-active** cautious navigation **with currently confirmed temporary obstacle evidence**, reduced only the continuation scan-agreement floor from 0.60 to 0.55. The initial entry threshold remains 0.85, and the checks for compact pose, alternatives, evidence, translated observations, and unexplained jumps stay in force. Without a confirmed obstacle, the continuation floor remains 0.80. At scores below 0.55, permission is revoked.
4. Preserved MCL 200 particles / 40 beams, static map, A* clearance, emergency stopping, goal-handoff logic, all three navigation modes, T10 seeds 1-5 and the 50-run plan. No Supervisor truth enters the robot controller.

## Validation and remaining risk

- Offline regressions: 314 tests, static project validation, and deterministic four-goal baseline passed on the release worktree.
- An actual high-speed seed-3 Webots run is still **required**. Higher travel speeds may increase overshoot or localization error at sharp turns. Front emergency stopping, local obstacle speed reduction, and verified narrow-passage speed limit remain active and must not be bypassed.
- A compact particle cluster by itself is not proof that the robot found its unique global position. An unknown movable object can disagree with the static map, so gated scan-occlusion continuity is distinct from weakening the MCL recovery threshold.

## Focused rendered retest (Windows CMD)

`py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3`

Then test seed 1 with the same command but `--seed 1`. Smoke PASS requires A and B physically reached in order.

Only when those run safely should the 50-trial no-rendering sweep be considered:

`py tools\run_task10_matrix.py --include-slam --execute`
