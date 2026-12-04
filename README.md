# CMPE 185 Autonomous Indoor Delivery Robot

Version 4.0.0 of the CMPE 185 indoor delivery robot project. The robot uses
Webots, wheel encoders, LiDAR, localization, path planning, and obstacle
avoidance to visit goals A, B, and C, then return HOME.

## Requirements

- Windows, macOS, or Linux
- Python 3.10 or newer
- Webots R2025a
- No Python packages are required for the controller or offline tests
- Tkinter is needed only for the optional mapping popup. It is included with
  most Windows Python installations.

Python 3.11 or 3.12 is recommended if you are installing Python for the first
time. The project uses the Python interpreter configured by Webots when the
world is running.

## Installation

1. Install Python from <https://www.python.org/downloads/>. On Windows, select
   **Add Python to PATH** during installation.
2. Install Webots R2025a from <https://cyberbotics.com/>.
3. Download or clone this repository and open a terminal in the project folder.
4. Confirm the tools are available:

   ```text
   py --version       # Windows
   python3 --version  # macOS/Linux
   ```

There is no `requirements.txt` file because the main controller uses only the
Python standard library and the Webots controller API. Optional plotting tools
may use Matplotlib; install it only if a tool reports that it is missing:

```text
py -m pip install matplotlib       # Windows
python3 -m pip install matplotlib  # macOS/Linux
```

## Run checks

These checks do not require Webots:

```text
py tools\run_checks.py                 # Windows
python3 tools/run_checks.py             # macOS/Linux
py tools\run_checks.py --full --baseline
```

The first command runs the quick development checks. The second command runs
the complete project test suite and the deterministic baseline simulation.
Use this before opening Webots:

```text
py tools\run_checks.py --full --baseline
```

This runs all offline tests, static validation, and the baseline result check.
The tests are in `tests/` and can also be run directly with:

```text
py -m unittest discover -s tests -v
```

## Run the project in Webots

1. Run the full checks above.
2. Open `worlds/cmpe185_indoor_delivery.wbt` in Webots R2025a.
3. If Webots asks to download official e-puck or cargo-box assets, allow it.
4. Press **Play**.

The default configuration runs the full student controller with MCL
localization, dynamic A* planning, LiDAR obstacle avoidance, and SLAM enabled.
The normal mission is:

```text
HOME -> A -> B -> C -> HOME
```

The default settings are in `config/project_config.json`. The three experiment
methods are:

- `full_student_method`: MCL + dynamic A* + obstacle avoidance
- `odometry_baseline`: wheel odometry + supplied waypoints
- `slam`: learned-map SLAM + frontier/A* navigation

Mapping modes are `off`, `occupancy_mapping`, and `slam`. The `slam` experiment
method selects `mapping.mode=slam` automatically in the experiment runner.

## Run experiment scenarios

The reproducible Webots runner supports four scenarios:

- `nominal`: normal mission with no injected event
- `uncertain_start`: starts with a global localization uncertainty
- `blocked_route`: places the movable obstacle on the route
- `kidnapped_robot`: teleports the robot during the mission


### All four scenarios, with Webots rendering

Run one rendered trial for each method in each scenario. Run these commands
separately:

```text
# Nominal: odometry, MCL + A*, and SLAM
py tools\run_task10_matrix.py --execute --rendering --trials 1 --seed 1 --scenarios nominal --methods odometry_baseline full_student_method slam
```

```text
# Uncertain start: odometry and MCL + A*
py tools\run_task10_matrix.py --execute --rendering --trials 1 --seed 1 --scenarios uncertain_start --methods odometry_baseline full_student_method
```

```text
# Blocked route: odometry, MCL + A*, and SLAM
py tools\run_task10_matrix.py --execute --rendering --trials 1 --seed 1 --scenarios blocked_route --methods odometry_baseline full_student_method slam
```

```text
# Kidnapped robot: odometry and MCL + A*
py tools\run_task10_matrix.py --execute --rendering --trials 1 --seed 1 --scenarios kidnapped_robot --methods odometry_baseline full_student_method
```

SLAM is intentionally supported only for `nominal` and `blocked_route`. It
requires a known HOME anchor and does not support global uncertain-start or
kidnapped-robot relocalization.

For SLAM commands with `--rendering`, Webots keeps its 3D window visible and
also opens the separate SLAM mapping popup. Headless runs leave the popup
disabled.

The `--seed` option sets the first seed. The `--trials` option controls how
many sequential seeds are run. For example, `--seed 20 --trials 5` runs seeds
20, 21, 22, 23, and 24. Use `--seed 42 --trials 1` for one specific seed.
SLAM is skipped automatically when it is requested for an unsupported scenario.

### Required full comparison

The required comparison is 40 trials: two methods, four scenarios, and five
seeds per scenario.

```text
py tools\run_task10_matrix.py --execute --rendering --scenarios nominal uncertain_start blocked_route kidnapped_robot --methods odometry_baseline full_student_method --trials 5 --seed 1
```

Run the separate 10-trial SLAM extension for nominal and blocked-route cases
with five seeds per scenario:

```text
py tools\run_task10_matrix.py --execute --rendering --scenarios nominal blocked_route --methods slam --trials 5 --seed 1
```

### Full project test results

Run every offline test plus static validation and the deterministic baseline:

```text
py tools\run_checks.py --full --baseline
```

Run the complete Webots experiment dataset separately with the required full
comparison command above. The experiment runner writes per-trial logs and
metrics under `results/task10_suites/<timestamp>/`.


## Webots keyboard controls

With the Webots 3D window focused:

- `1`, `2`, `3`: move the dynamic obstacle
- `K`: apply the kidnapped-robot test
- `N`: start a new CSV log
- `H`: print the controls

## Results and project layout

Each run writes timestamped files under `results/run_.../`, including student
telemetry, evaluation data, and localization logs. Useful analysis commands
are:

```text
py tools\analyze_run.py
py tools\check_t5_recovery.py
```

- `controllers/`: Webots robot and evaluation controllers
- `config/`: controller and experiment settings
- `maps/`: occupancy grids, goals, and waypoints
- `tests/`: offline unit and integration tests
- `tools/`: validation, simulation, analysis, and experiment runners
- `docs/`: assignment material and technical notes
- `reference/`: expected baseline traces and plots
- `worlds/`: the Webots world file

The student controller may use encoders, LiDAR, the supplied map, and mission
goals. It must not use GPS, Supervisor pose data, ground truth, or evaluation
logs for control or localization.
