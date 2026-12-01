# T11 speed and console update / T10 comparison guidance

Date: 2026-11-30. Based on `docs/8 CMPE 185 Group Project.pdf`, pp. 10, 13-15,
`TASK_LIST.md`, and the uploaded November 30 four-run archive.

## Maximum *physical* straight driving speed

The existing robot config describes a wheel radius of 0.0200 m and a wheel
velocity ceiling of 6.28 rad/s. The resulting ideal straight-line drive
ceiling is **0.1256 m/s** (both wheels at +6.28 rad/s). The configuration
now requests this cruise speed for both the MCL/A* follower and SLAM, up
from 0.0900 m/s and 0.0650 m/s respectively.

The command converter `unicycle_to_wheels` continues to scale wheel commands
to the 6.28 rad/s hardware ceiling. **Turning, approaching goals, emergency
stops, narrow passage navigation, cautious localization, and obstacle
avoidance are intentionally slower**. "Maximum speed" does not mean
disabling braking or driving at full throttle directly into walls.

The configured motor acceleration increased from 3 to 6 rad/s^2 to permit
more prompt acceleration/deceleration at max cruise. In an ideal constant-
deceleration model, braking from 0.1256 m/s takes about 0.066 m; this is a
sanity check, NOT a substitute for a live collision test. The emergency and
avoidance distances remain unchanged. Observe real behavior in Webots before
claiming high-speed navigation is collision-free.

This is **robot motion speed**, not the Webots simulation-clock multiplier.
For simulation pacing, the launcher already selects Webots Fast mode. MCL
remains at 150 particles and 40 sampled LiDAR beams.

## Console vs. CSV logs

`project_starter.py` now prints repeated A* route summaries for the same
(goal, replan reason) at most once every 20 simulated seconds. The SLAM
runtime prints repeated route summaries for the same (goal, path status)
at most once every 30 simulated seconds. A different goal/reason/status is
shown immediately. All events and per-step data continue to be recorded
in `student.csv`, `mcl.csv`, `evaluation.csv`, and diagnostic logs as before.

Nothing is hidden when localization fails, when an obstacle is detected,
when the goal changes, or when a genuine error occurs. The rate limiter
changes console appearance only, not event-driven route replanning.

## What the PDF requires for comparison

The primary assignment PDF (page 14) states the mandatory comparison is
**encoder-odometry baseline versus LiDAR-corrected localization/navigation**.

- Method 1: `odometry_baseline` = provided 23 waypoints + encoder odometry +
  starter safety; no student MCL or A* navigation.
- Method 2: `full_student_method`, `mapping.mode=off` = MCL + A* and T7
  LiDAR dynamic avoidance; this is the main student system.
- Four scenarios: nominal, uncertain start, blocked route, kidnapped.
  **Five trials per method/scenario**, minimum 40 trials in total, including
  failed and interrupted runs. Keep seeds/configurations matched.
- `mcl_only` is a development ablation, NOT a replacement for either required
  method. `occupancy_mapping` and `slam` are extension modes, not part of
  the fixed 40-trial comparison.

The PDF (page 15) permits **occupancy-grid mapping OR full SLAM** as the
technical extension. The easiest defensible extension is mapping from
unknown grid cells using known MCL poses. The extended persistent-obstacle
memory and its influence on A* can be illustrated as a separate enhancement.
SLAM is a more ambitious additional demonstration: unknown map + odometry and
LiDAR scan matching + learned-map navigation. Its kidnapped recovery is not
required as a separate SLAM extension test (but MCL kidnapping remains a
required *base method* scenario). For an optional apples-to-apples extension
comparison, use nominal and blocked-route only, in a separate results section.

New speed settings must be frozen **before** T10 trials. Earlier runs at lower
cruise speeds are not directly comparable in completion time without
identifying the speed configuration. Do not cherry-pick failures.

## New uploaded ZIP: four live sessions

| Session suffix | Mode | Ground-truth goals | Mission complete | Last error | Collisions |
|---|---|---:|---|---:|---:|
| `p10848` | MCL + occupancy extension | 4/4 | yes, at 383.68 s | 0.020 m | 0 |
| `p5704` | SLAM | 4/4 | yes, at 426.69 s | 0.066 m | 0 |
| `p6092` | MCL + occupancy extension, recovery interrupted | 0/4 | no | 0.004 m | 0 |
| `p15036` | SLAM, unsuccessful | 1/4 | no | **5.079 m** | 0 |

These logs are **before** max-speed tuning and are observational evidence,
not fixed T10 trials. The two incomplete sessions should not be labeled
successful. In the `p6092` session, after a localization loss the controller
spent many steps localizing or exhausted, despite small terminal pose error.
This points to a recovery-acceptance/state issue; no collision episode was
recorded. The `p15036` SLAM run also shows serious drift: scan-matching SLAM
lacks a robust global loop-closure/relocalization mechanism. Neither issue
was fixed by the speed/console change, and increasing cruise speed could
make them worse until live-tested.

## Windows CMD smoke tests

From the extracted project root:

```cmd
py tools\run_checks.py --full --baseline
py tools\launch_mapping_demo.py --mode off
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

Run only one Webots instance at a time. In Fast mode, the simulator may run
above or below 1x depending on CPU load. For an apples-to-apples performance
comparison, do not compare a run under the new max-speed configuration with
an older slow-speed run without explicitly accounting for that change.
