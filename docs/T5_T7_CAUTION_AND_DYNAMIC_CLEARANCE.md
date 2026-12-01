> **Update:** See `T5_T7_FINE_PLANNING_MAP.md` for the newer dual-grid planner and 0.08-m temporary clearance. The 0.12-m setting below documents the earlier version.

# T7 dynamic obstacle clearance + T5 provisional routing (Nov 29 2026)

## T7: why an obstacle could block A* even when off the original route

The previous runtime inflated **both** static and temporary occupancy cells by
0.20 m. In the supplied map a 3x3-cell dynamic blocker centered at (0,0)
caused two of the four A* delivery legs to report `NO_PATH`, even though a
smaller physically appropriate dynamic padding left valid detours. The dynamic
LiDAR layer also recorded endpoints that fell in free cells but represented
static walls shifted by pose/grid error. These phantom cells could disconnect
otherwise valid routes after repeated scans.

Changes:
- **Static map stays inflated by 0.20 m.** No wall or crate clearance is
  silently reduced and no static occupied cells are carved away.
- **Dynamic cells use 0.12 m of grid padding** (configurable separately as
  `controller.temporary_obstacle_inflation_m`). This is more than the 0.037 m
  robot body radius; the existing live LiDAR safety filter still stops for
  obstacles very close to the robot.
- Confirm a dynamic endpoint only if it is at least 0.20 m closer than the
  nearest predicted static-wall hit along that LiDAR ray. Known wall endpoints
  are already excluded separately. Full observed obstacle width is retained.
- If temporary *padding* overlaps the robot's current grid start, search a
  short (up to 0.3 m), statically clear and dynamically body-clear exit.
  **Never** carve an actual obstacle cell or an inflated static wall.
- Display `waiting_for_path` instead of `planner_no_path` while a passage is
  temporarily impassable. Retrying remains bounded and does not bypass safety.

Important: A genuine blocker can still obstruct a tight corridor. The
0.12-m dynamic value is a conservative experimental setting, not an absolute
proof that 0.12 m is sufficient for all environments. Inspect the Webots red
blocker's actual surface and collision logs; do not decrease padding further
just to produce a route.

## T5: optional CAUTIOUS navigation after kidnapped localization

The original MCL requires a relatively large scan-score margin before it
returns `TRACKING`. After a kidnapping it can concentrate almost all posterior
mass on one compact pose without meeting that score-margin rule. The new
`CautiousNavigationGate` is **not** a new MCL confidence claim. It allows
*provisional* goal-directed motion only if:

- MCL is `LOCALIZING`, actively running recovery, and one hypothesis is
  overwhelmingly dominant (`p1 >= 0.995`, `p2 <= 0.005`).
- At least 0.65 m of recovery translation and 15 translated observations
  have been collected, with >= 6 consecutive *new translated observations*
  showing a stable leading pose (not just six identical controller ticks).
- Current LiDAR/map consistency >= 0.85; weighted position spread <= 0.16 m,
  weighted heading spread <= 0.25 rad. A large winner jump or ambiguity demotes
  it immediately back to recovery.
- LiDAR is available to the live safety controller. Forward speed is capped
  at 0.035 m/s. Normal emergency turning/stop authority remains available.

During provisional motion, the existing localizer continues reweighting ALL
its hypotheses from odometry and LiDAR. A* requests a *fresh* route when
cautious movement begins, pose changes substantially, or MCL later confirms
`TRACKING`. Goals are not marked complete while localization is provisional.
Exploration pauses without resetting its action budget, then resumes if the
provisional estimate loses support. The new log events are
`CAUTIOUS_NAVIGATION_STARTED/STOPPED`, and `mcl.csv` reports
`cautious_navigation_active` and `cautious_navigation_reason`.

**Risk:** Repeated similar scans can create an overconfident *wrong* hypothesis,
so cautious routing cannot provide the same guarantee as unambiguous
`TRACKING`. It is deliberately slow, monitored, and optional. Try both modes
on the kidnapping sweep and compare error to Supervisor truth *offline*;
Supervisor truth is never used by navigation.

## Commands (Windows CMD, project root)

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
py tools\run_task67_scenarios.py --scenario all --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
py tools\run_task1_scenarios.py --scenario kidnap_sweep --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
py tools\check_t5_recovery.py
```

For the first Webots T7 test, move the red obstacle ahead of the robot but not
onto it; then remove it and confirm `WAITING_FOR_PATH` or a detour transitions
to successful routing. Verify that an obstacle *off the route* does not cause
unnecessary replans. For T5, look for `CAUTIOUS_NAVIGATION` and then either
`TRACKING` or a return to bounded exploration; do not count an unconfirmed
pose as a successful recovery.

All historical results and the original baseline configuration remain
available for comparisons. The deterministic non-Webots baseline is unchanged;
actual Webots behavior remains to be tested.
