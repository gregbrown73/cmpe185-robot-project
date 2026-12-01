# T10 uncertain-start localization stability patch (2026-12-01)

## Live failure evidence used

The two uploaded uncertain-start smoke runs (seeds 3 and 4) both initially
localized close to Supervisor truth but remained in `LOCALIZING` because the
historical recovery classifier required a 0.05 mean LiDAR score advantage over
all geographic competitor modes.  In the saved logs, the dominant mode reached
posterior probability approximately 1.0 after substantial translated evidence,
while the long-run score advantage stayed near 0.03.

Seed 3 stayed geometrically accurate despite never being promoted.  Seed 4 was
accurate for roughly the first 100 simulated seconds, then its static-map LiDAR
measurement score dropped near the central / red-blocker region and its pose
error grew.  This motivates two bounded changes rather than a seed-specific
route or pose correction.

## Changes

1. **Mature uncertain-start promotion.**  Initial global localization may resolve
   after at least 2.0 m translated evidence and 60 recovery observations when
   one mode has overwhelming posterior mass, a positive >=0.02 mean-score
   advantage, and a good absolute mean score.  This exception does not apply to
   kidnapped/loss-triggered recovery, whose stricter ambiguity guard remains.

2. **Robust static-map LiDAR update after localization is already trusted.**
   During normal TRACKING (and the short recovery-finishing bridge), rank the
   selected LiDAR beams by endpoint consistency with the static occupancy map
   and retain the best 75% (minimum 16 beams).  This limits a minority of returns
   from the intentionally unmapped movable red blocker from rotating/translating
   an otherwise compact particle cloud.  Initial global localization and
   unresolved recovery continue to use the full selected scan.

3. **Diagnostics.** `mcl.csv` now records the input/retained robust beam counts,
   the top recovery mean measurement score, and the best competing mean score.
   These fields are intended to make the next multi-seed batch diagnostically
   useful even when a run fails.

## Assignment-rule check

The project PDF lists wheel encoders, 2D LiDAR, the static occupancy map,
destination sequence, and robot/map parameters as allowed robot inputs, while
prohibiting GPS/ground-truth pose, Supervisor API pose truth, evaluation CSV
feedback, manual pose correction, and hidden-test-tuned routes during evaluated
runs.  This patch uses only encoder motion, LiDAR measurements, and the static
occupancy map inside the robot controller.  It does not read Supervisor truth or
evaluation output.  The red obstacle remains absent from the static map and
must still be detected from LiDAR for avoidance/replanning.
