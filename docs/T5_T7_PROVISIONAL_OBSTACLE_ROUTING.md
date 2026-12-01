# T5/T7: Cautious recovery routing around temporary obstacles

## Evidence and problem

In the supplied November 29 manual kidnapped run, the controller initially reached
`TRACKING`, was kidnapped, then spent long intervals in `CAUTIOUS` navigation.
The estimated pose stayed very close to evaluation ground truth (a few mm near the
end), but the MCL raw static-map scan score declined as the robot approached the
red **unmapped** blocker: about 1.0 -> 0.69. The cautious gate revoked routing at
~122 seconds, and recovery eventually exhausted its bounded action budget. The
last 220+ seconds of the recorded session did not have a safe navigation pose, so
no A* route was displayed. This is not evidence that A* failed to find a detour.

## Changes

1. **Provisional dynamic-obstacle layer during CAUTIOUS.** LiDAR surface hits
   inconsistent with the static map are confirmed in a *separate*, short-lived
   (1.5 s TTL) obstacle layer. Only the current cautious A* plan and its
   obstacle checks consult that layer. The trusted global obstacle memory is
   unchanged and the provisional layer is destroyed on demotion or promotion.
   On confirmation, the controller prints `[T5/T7] Provisional LiDAR obstacle`.
2. **Replan on provisional changes.** Confirmed provisional obstacles invalidate
   the remaining route if they intersect it. A* then chooses a map-based
   alternative, subject to existing inflated static walls, narrow-route checks,
   and the live LiDAR safety controller. There are no hardcoded corridor points.
3. **Encoder-aware turn validation.** A large change in the leading mode's
   heading between *translated* LiDAR observations is not automatically treated
   as a pose jump if wheel odometry reports the same rotation. An unexplained
   jump still revokes cautious navigation immediately.
4. **Guarded score-drop tolerance.** The cautious gate can continue through a
   moderate raw map-scan mismatch (minimum score 0.65 instead of 0.80) ONLY if
   cautious routing was already active and there is a confirmed provisional
   unmapped obstacle. It still demands a very dominant compact hypothesis,
   multiple translated observations, a stable motion history, and no strong
   alternative. New cautious entry still uses the original higher score.

MCL's `TRACKING` recovery threshold, 300-particle set, global scan matcher,
static occupancy grids, and Task 6 mission goal positions are unchanged. The
robot remains stopped if localization becomes unreliable or no safe detour
exists; proximity to the red obstacle does not justify driving through it.

## Test

Run from the unpacked project root with Webots R2025a:

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
```

Then open `worlds/cmpe185_indoor_delivery.wbt`, allow `TRACKING`, and press `K`
**once** with the red blocker near the central passage. Look for:

- `CAUTIOUS_NAVIGATION` when translated scans establish a dominant candidate;
- `[T5/T7] Provisional LiDAR obstacle confirmed` if that candidate sees the
  red blocker; the `temporary_obstacle_count` in `student.csv` is provisional
  only while `navigation_mode=CAUTIOUS`;
- A* route version increasing after obstacle confirmation and a safe visual
  route around the blocked region if a collision-free detour exists;
- `CAUTIOUS` persisting through planned rotations that agree with encoders;
- demotion to recovery if a genuinely competing mode or unaccounted pose jump
  appears, or if LiDAR agreement falls below the guarded minimum.

Share the whole `results/run_.../` folder if the robot still stalls, including
`student.csv`, `mcl.csv`, `evaluation.csv`, and `last_no_path*.csv/json` if
present. The automated `home_leg` test remains separate; it uses no kidnapping.

## Validation and limitations

The new tests exercise encoder-consistent turns, unexplained jumps, guarded
score drops, initial-entry safeguards, competing modes, provisional obstruction,
and separation from the trusted global obstacle memory. Offline deterministic
mission validation still completes four goals with no collision. Webots kidnapped
routing with a movable red blocker is not verified until a live run is supplied.
