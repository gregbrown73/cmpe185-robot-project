# T10 results(7): bounded TRACKING heading stabilization

The results(7) batch showed that nominal and blocked-route runs generally had
small ground-truth heading error (roughly 0.02-0.03 rad worst case) while the
long LiDAR rays made that residual yaw error visually obvious on the static
map. This revision adds a deliberately narrow correction only after MCL is
already in TRACKING.

- It never changes x/y.
- It never runs during LOCALIZING/LOST/recovery.
- It never runs while a confirmed dynamic obstacle is active.
- Every 8 MCL updates it evaluates only +/-0.015 and +/-0.03 rad around the
  current weighted heading using the static-map LiDAR score.
- A correction requires at least 0.02 score improvement and applies at most
  0.015 rad (about 0.86 degrees) per event.
- Corrections are logged in mcl.csv for live validation.

The goal is to trim slow heading drift without reviving the earlier aggressive
recovery scan-alignment behavior or altering the max-speed/goal-completion
logic.
