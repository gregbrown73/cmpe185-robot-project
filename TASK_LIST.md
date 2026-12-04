# CMPE 185 Project Task List

Updated for project version 4.0.0. Use the sections below as a quick summary
of what each project task was responsible for implementing.

<details>
<summary><strong>T0 - Baseline, calibration, and project rules</strong></summary>

Establish the working baseline before changing the controller.

- Calibrate the differential-drive model and effective track width.
- Confirm the Webots/project coordinate frames and sensor conventions.
- Preserve the supplied odometry route and reference results.
- Define the mission order: A -> B -> C -> HOME.
- Define the rules against using GPS, Supervisor pose, ground truth, or
  evaluation logs in the student controller.

**Status:** Complete.

</details>

<details>
<summary><strong>T1 - Monte Carlo Localization (MCL)</strong></summary>

Implement map-based localization using the robot's encoders and LiDAR.

- Represent and initialize particles around the starting pose.
- Apply noisy encoder motion updates.
- Score particles against LiDAR/map measurements.
- Normalize weights, calculate confidence/ESS, and resample.
- Estimate position and heading without averaging incompatible poses.
- Detect low-confidence or kidnapped-robot states.
- Keep recovery hypotheses and diagnostics for later runtime integration.

**Main files:** `controllers/project_starter/localization.py` and localization
tests.

**Status:** Complete.

</details>

<details>
<summary><strong>T2 - A* path planning</strong></summary>

Implement safe global route planning on the occupancy grid.

- Convert between world coordinates and grid cells.
- Inflate walls and permanent obstacles by the robot safety clearance.
- Search for a route with A*.
- Prevent corner cutting and invalid start/goal cells.
- Reconstruct and simplify safe paths.
- Convert the grid path into controller waypoints and planning statuses.

**Main files:** `controllers/project_starter/planning.py`, planning guidance,
and planning tests.

**Status:** Complete.

</details>

<details>
<summary><strong>T3 - Diagnostics, logging, and analysis tools</strong></summary>

Create repeatable evidence for controller behavior and experiments.

- Log controller state, active goal, route, replanning, avoidance, and
  localization events.
- Create one timestamped results directory per run.
- Save student telemetry, manifests, and localization data.
- Add health checks for stalled, blocked, incomplete, or invalid runs.
- Add offline analysis and plotting helpers.
- Keep diagnostics separate from the control inputs available to the robot.

**Main files:** `experiment_logging.py`, `run_storage.py`, `tools/`, and tests.

**Status:** Complete.

</details>

<details>
<summary><strong>T4 - Controller integration</strong></summary>

Connect the separate sensing, localization, planning, navigation, and
evaluation components into one Webots controller.

- Read encoders and LiDAR through the Webots API.
- Update odometry and localization each control cycle.
- Select the active pose estimate and route.
- Send safe wheel commands to the e-puck.
- Publish telemetry and display information.
- Preserve the public evaluation Supervisor and its ground-truth logging role.

**Main file:** `controllers/project_starter/project_starter.py`.

**Status:** Complete.

</details>

<details>
<summary><strong>T5 - Localization runtime and kidnapped-robot recovery</strong></summary>

Make localization usable during a live mission, including uncertain and
kidnapped starts.

- Add explicit tracking, localizing, recovery, and exhausted states.
- Stop normal route following when localization is not trustworthy.
- Use bounded turns/translations and active exploration to gather information.
- Reject particles and hypotheses whose physical robot footprint intersects
  mapped walls.
- Refresh or rescan alternative global hypotheses when needed.
- Add cautious navigation gates so provisional localization cannot falsely
  complete a goal.

**Main files:** `localization.py`, `active_exploration.py`,
`cautious_navigation.py`, and recovery tests.

**Status:** Implemented. Recovery behavior still requires repeated live-Webots
validation, especially in ambiguous or symmetric locations.

</details>

<details>
<summary><strong>T6 - Dynamic route manager</strong></summary>

Replace the fixed waypoint assumption with a mission-aware route manager.

- Track the ordered goals A, B, C, and HOME.
- Plan from the current estimated pose to the active goal.
- Track route progress and advance goals only under the correct conditions.
- Replan for defined route invalidation reasons.
- Handle no-path and temporarily blocked states without ending the controller.
- Support a final HOME leg after completing goal C.

**Main files:** `route_manager.py` and route-manager tests.

**Status:** Complete.

</details>

<details>
<summary><strong>T7 - LiDAR obstacle avoidance and temporary obstacles</strong></summary>

Handle obstacles that are not part of the permanent map.

- Keep the emergency LiDAR stop and release distances active.
- Slow, turn, or escape when an obstacle is close to the robot.
- Confirm persistent unexpected obstacles across multiple observations.
- Add confirmed obstacles to a temporary planning layer.
- Replan around movable blockers and expire temporary observations when safe.
- Retry blocked routes and preserve physical-footprint clearance.
- Support narrow-passage candidates without removing real wall geometry.

**Main files:** `navigation.py`, `temporary_obstacles.py`, `planning.py`, and
obstacle/replanning tests.

**Status:** Complete.

</details>

<details>
<summary><strong>T8 - Full experiment-mode integration</strong></summary>

Make the controller selectable and test the combined system.

- Support `full_student_method` with MCL, A*, and obstacle avoidance.
- Support `odometry_baseline` with encoder odometry and supplied waypoints.
- Support the separate `slam` method and mapping mode.
- Keep experiment seed, scenario, and trial metadata reproducible.
- Test mode wiring, controller startup, goal progression, safety, and logging.

**Status:** Complete.

</details>

<details>
<summary><strong>T9 - Required scenario runners</strong></summary>

Create repeatable scenarios for evaluating the controller.

- Run nominal missions.
- Run uncertain-start missions.
- Place a movable obstacle on the route.
- Apply a kidnapped-robot pose change during navigation.
- Use the test-only Supervisor fixture to inject scenarios without sending
  ground truth to the student controller.
- Add automatic stopping, timeout, stall, and scenario-event diagnostics.

**Main files:** `tools/run_task1_scenarios.py`, scenario fixtures, and Webots
tests.

**Status:** Complete.

</details>

<details>
<summary><strong>T10 - Quantitative experiment matrix</strong></summary>

Collect comparable results for the required methods and scenarios.

- Compare `odometry_baseline` and `full_student_method`.
- Run the four required scenarios with five seeds/trials each: 40 trials.
- Preserve failed trials instead of removing them from the dataset.
- Save method, scenario, trial, seed, configuration, logs, and stop reason.
- Calculate success, completion time, path length, collisions, localization
  error, and recovery metrics.
- Support dry runs, execution, resume, analysis, rendering, and seed changes.
- Keep SLAM as a separate extension comparison for nominal and blocked-route
  scenarios.

**Main file:** `tools/run_task10_matrix.py` and experiment metrics/tests.

**Status:** Implemented. The final machine should rerun the matrix after any
environment or configuration change.

</details>

<details>
<summary><strong>T11 - Mapping and SLAM extension</strong></summary>

Add mapping beyond the original known static-map controller.

- Build an occupancy grid from LiDAR rays and the current pose estimate.
- Display and export learned-map snapshots through the separate popup.
- Keep confirmed dynamic obstacle memory when appropriate.
- Implement SLAM mode with map-corrected odometry and learned geometry.
- Navigate using frontier exploration and A* on the learned map.
- Keep `mapping.mode=off` available for the required static-map comparison.
- Do not use Supervisor truth to build or update the learned map.

**Main files:** `mapping.py`, `slam.py`, `slam_runtime.py`,
`slam_navigation.py`, popup tools, and mapping tests.

**Status:** Implemented as an optional extension. SLAM still needs repeated
live-Webots validation before it should be treated as equally reliable in all
conditions.

</details>

<details>
<summary><strong>T12 - Final validation and deliverables</strong></summary>

Prepare the project for another person to run, inspect, and reproduce.

- Run static validation, the complete offline test suite, and the baseline.
- Freeze and preserve the required experiment data and reference artifacts.
- Generate final metrics, plots, and failure analysis.
- Complete the report, presentation, demo video/link, and contribution
  statement.
- Confirm the README explains installation, execution, experiments, and
  results.
- Confirm no reported result depends on an untracked local-only file.

**Status:** Documentation and validation tooling are complete. Final team
submission materials and any final Webots reruns remain to be reviewed.

</details>


## Required experiment commands

The required comparison is 40 trials:

```text
py tools\run_task10_matrix.py --execute --rendering --scenarios nominal uncertain_start blocked_route kidnapped_robot --methods odometry_baseline full_student_method --trials 5 --seed 1
```

For the supported SLAM extension on nominal and blocked-route scenarios:

```text
py tools\run_task10_matrix.py --execute --rendering --scenarios nominal blocked_route --methods odometry_baseline full_student_method slam --trials 5 --seed 1
```

Run all offline tests, static validation, and the deterministic baseline with:

```text
py tools\run_checks.py --full --baseline
```

## Project rules

- Keep the mission order A -> B -> C -> HOME.
- Do not use GPS, Supervisor pose APIs, ground truth, or evaluation logs in the
  student controller.
- Keep the public evaluation Supervisor unchanged for evaluated runs.
- Preserve the reference baseline artifacts.
- Keep runtime output in `results/`.
