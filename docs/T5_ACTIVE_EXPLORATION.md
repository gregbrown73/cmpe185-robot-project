# Task 5 — Optional Active Exploration (Webots experiment)

## Purpose

While the robot is kidnapped and MCL still has multiple scan-matching
hypotheses, the controller no longer has to follow only a fixed alternating
translate/turn pattern. With `localization_active_exploration_enabled: true`,
it attempts small **information-seeking** turns/translations that should make
plausible map locations produce different LiDAR observations.

This is an **experimental T5 improvement**, not a navigation or goal-planning
feature. It must never drive toward a goal based on the currently strongest
untrusted hypothesis. A Webots recovery success has **not** been established
by these offline tests.

## Implementation

- `controllers/project_starter/active_exploration.py`: enumerates relative
  headings (0, +/-45, +/-90, +/-135, 180 degrees). From each retained MCL
  hypothesis it raycasts a small 360-degree synthetic scan before/after a
  0.12 m move. It prefers directions whose *predicted pairwise range-scan
  separation* increases. This is a deterministic heuristic (not an exact
  information-theoretic expected entropy calculation).
- The *raw map* predicts LiDAR returns. A separately inflated, short-range
  static-map collision grid (robot radius + 3.5 cm margin) disallows a candidate
  if it would cross a wall under **any** remaining hypothesis. The physical
  forward LiDAR must also show >= the existing `avoidance_distance_m` before
  each forward command. Missing LiDAR points cause a stop rather than blind
  translation during active recovery.
- `ActiveLocalizationRecoveryMotion` uses observed encoder heading and distance
  changes to finish each short action; it doesn't trust the map to estimate
  where the robot actually is. It pauses briefly at the new viewpoint and
  re-queries MCL after each action.
- When nothing informative/safe is predicted, it runs **one bounded cycle**
  of the original recovery pattern, then rechecks hypotheses. This is crucial:
  initial recovery may have too many modes for any single move to be safe.
- All recovery movements have finite limits. Nominal navigation resumes only
  on `TRACKING`; unresolved symmetry must remain `LOCALIZING`/`LOST`.
- No localization math, particle weights, ground-truth interfaces, map, route
  manager, A*, or Supervisor feedback was changed.

## Configuration

Edit `config/project_config.json`, in the `controller` section:

| Key | Shipped value | Effect |
| --- | --- | --- |
| `localization_active_exploration_enabled` | `true` | Enable/disable this T5 experiment |
| `localization_active_step_distance_m` | `0.12` | Encoder-measured forward motion per chosen step |
| `localization_active_minimum_gain` | `0.015` | Minimum predicted extra scan separation required to act |
| `localization_active_prediction_beams` | `24` | Simulated LiDAR rays per candidate location |
| `localization_active_max_actions` | `24` | Total budget: active steps count 1; fallback cycles count 2 |

To compare against the previous release: set
`localization_active_exploration_enabled` to `false`, reset Webots and do
exactly the same single-kidnapping test. The original
`LocalizationRecoveryMotion` then runs unchanged.

## Testing

From the project root on Windows:

```powershell
py tools/validate_project.py
py -m unittest discover -s tests -v
py tools/demo_active_exploration.py
```

Run the world `worlds/cmpe185_indoor_delivery.wbt` with the robot allowed to
reach `TRACKING`, press **K once** and observe. In the student display the
`control` line now shows `localization_active_turn`,
`localization_active_translate`, `localization_active_observe`, or
`localization_fallback_*`. It should never show normal waypoint `drive` while
MCL is `LOCALIZING` or `LOST`.

- Watch the amber MCL hypotheses and black heading arrows. An active turn is a
  short relative rotation (possibly bigger than the former fixed turns), then
  a bounded short translation. If a live obstacle is close, translation is
  stopped. Hypotheses remain visible and can change rank after each scan.
- For a log review run `py tools/check_t5_recovery.py`. The newly generated
  `results/run_.../mcl.csv` has `active_exploration_*` fields for strategy,
  selected turn, predicted gain, action counts and fallback counts. The
  archived baseline results and logs are preserved without file-content changes
  under `results/archive/results/` and `results/archive/runlogs/`.
- A `TRACKING` transition only counts as **successful kidnapped recovery**
  if the evaluation Supervisor ground truth confirms that MCL's pose is
  correct. When several hypotheses remain plausible, continued `LOCALIZING`
  is a safe result, not a unique recovery.

Optional automated Webots run (close other Webots windows first):

```powershell
py tools/run_task1_scenarios.py --scenario kidnap --kidnap-time 20 --kidnap-duration 140
```

If active actions remain at zero in your experiment, look for fixed-pattern
fallbacks. This commonly means the current hypotheses predict identical
observations or no translation is safe for *all* candidates. Even active
exploration cannot solve a world with exact LiDAR/odometry symmetries; it can
only deliberately seek informative views when the map supports them.

## When exploration stops (console messages)

An active planner decision can fail when it predicts no sufficiently informative
safe movement under every plausible hypothesis. In that case the controller
prints a one-time `[T5] No safe, sufficiently informative active direction found`
message and performs **one bounded fallback cycle**, then tries active
exploration again. This does **not** end Webots or declare MCL recovery.

After reaching `localization_active_max_actions` (active actions cost one;
fallback cycles cost two) or three consecutive failed/blocked actions, the
robot stops and the controller prints `[T5] Recovery exploration EXHAUSTED`.
The simulation keeps running and MCL continues updating with new stationary
scans, but waypoint navigation is paused until MCL reaches `TRACKING`.
The `mcl.csv` fields `active_exploration_strategy` and
`active_exploration_stop_reason` distinguish exhausted physical motion from
MCL `recovery_active` (the algorithm's continuing search).

Use `py tools/check_t5_recovery.py` to see the terminal stop reason.

## November 23 follow-up: long-turn timeout regression

A kidnapped-robot run reported three consecutive failed actions even though the
wheel encoders and Supervisor ground truth showed normal rotation. The active
controller used a hard-coded 0.05 radians/step minimum in the timeout estimate,
which did not match the configured 0.35 radians/second at 32 milliseconds/step.
This prematurely aborted 90-, 135-, and 180-degree rotations and exhausted
recovery after only one successful translation. Turn timeouts now scale with
commanded angular speed and simulation step, with a 1.5x allowance for
acceleration/slip and 60 additional controller steps. Regression tests emulate
all three turns using encoder increments.

The safety policy is unchanged: after genuinely failed or blocked candidates,
stop the motors and keep navigation paused; do not blindly drive on an
ambiguous belief. An exhausted controller does not stop Webots itself.
