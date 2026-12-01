# T10 final-data preparation: seed 3/4 provisional obstacle stabilization

## Scope

This update is based on the two manually stopped uncertain-start runs in
`results(20261130-223634).zip`. **It is not a claim that the Webots failures are
fixed.** The original run ZIP is intentionally not included in the new project.

## Evidence

- Both runs physically reached A and then failed to complete A -> B before the
  user stopped them. The Supervisor recorded zero collision episodes.
- Seed 3: 130 route replans, with late localization failure. Seed 4: 82
  route replans and later localization demotion. The blue route repeatedly
  appeared and disappeared while the provisional obstacle layer changed.
- The Supervisor-measured heading error grew in seed 4 from about 0.02 rad
  early in the run to around 0.20 rad late. That means projected LiDAR returns
  can appear offset from walls even when the robot's position estimate remains
  fairly accurate.
- The old provisional detector could confirm a new world obstacle cell using
  three consecutive 32 ms scans taken at essentially one viewpoint. This can
  make stable wall-projection errors look like new physical obstacles.

## Targeted changes

`TemporaryObstacleLayer` now accepts opt-in independent-vote parameters:

- `independent_vote_interval_s`: successive votes must be separated in time.
- `independent_vote_translation_m`: successive votes must come from distinct
  **wheel-encoder odometry** positions, not merely changes in the MCL estimate.
- `maximum_observation_range_m`: omit distant, particularly heading-sensitive
  provisional returns until the robot physically approaches them.

These parameters have legacy defaults (zero temporal/spatial independence and
4.0 m range), preserving normal confirmed T7 obstacle behavior. Only the
unconfirmed/cautious MCL layer sets them to 0.20 s, 0.035 m, and 1.60 m.
Confirmed obstacle cells still participate in dynamic A* planning. Immediate
obstacle stops, blocked-route invalidation, wall clearance, global MCL
confidence criteria and the SLAM pipeline have not been relaxed.

## Caveats and tests

Independent-view confirmation trades earlier detection for fewer false walls.
The robot still has an emergency LiDAR safety layer when a blocker has not yet
been confirmed. The proposed fix does **not** directly correct MCL yaw error,
which should be tracked in subsequent evaluations.

Run a rendered two-goal smoke check (do not count as final data):

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

If satisfied with the remaining risks, collect the official 50 trial matrix
(no 3D rendering, automatic timeout/advance, seeds 1-5):

```cmd
py tools\run_task10_matrix.py --include-slam --execute
```

The main comparison remains baseline versus full student method for all four
scenarios; SLAM is evaluated only for nominal and blocked-route. There is no
separate occupancy-mapping experiment method. The full trials require A, B, C,
HOME; smoke trials require only A and B. Do not hide recorded failures or
silently replace failed seeds.

The new project ZIP intentionally clears the entire `results/` directory except
`results/README.md`, as requested. Older downloaded ZIPs retain previous data.
