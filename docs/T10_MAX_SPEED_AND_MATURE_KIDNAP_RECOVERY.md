# T10 max-speed travel and mature kidnapped recovery

This revision builds on the results5 MCL validity fix. It does not change the
static-map/Supervisor separation or feed ground truth to the robot.

## Route travel speed

`controller.max_speed_when_traveling` is enabled. When the waypoint follower is
in DRIVE (rather than in-place ROTATE), it requests the configured physical
cruise ceiling of 0.1256 m/s. The previous 0.055 m/s narrow-passage cap and
near-waypoint slowdown are bypassed under this policy. Emergency obstacle
safety, in-place turns, and explicit recovery maneuvers may still stop or reduce
motion. Differential wheel saturation remains enforced by the normal wheel
conversion.

## Mature kidnapped recovery

The ordinary kidnapped confirmation gate is unchanged: it still requires the
historical multi-view evidence and 0.05 competing-mode mean-score margin.

A second *mature* path is allowed only after at least 3.0 m of recovery
translation and 80 independent recovery observations, with mean scan score >=
0.90, top posterior >= 0.995, second posterior <= 0.005, and competing-mode mean
score margin >= 0.035. This was added because the latest kidnapped smoke run
ended after 3.88 m / 107 observations with an overwhelmingly dominant, compact
pose and 0.041775 score margin, yet remained LOCALIZING until the exploration
budget exhausted.

This path uses only MCL/LiDAR/encoder evidence available to the robot. It does
not use Supervisor truth or evaluation CSV values at runtime.
