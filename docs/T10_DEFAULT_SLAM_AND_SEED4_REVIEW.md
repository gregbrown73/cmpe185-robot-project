# Interactive default: SLAM popup; seed-4 trial review

Updated November 30, 2026.

## Interactive world-file launch

Opening `worlds/cmpe185_indoor_delivery.wbt` in Webots uses the default
configuration `mapping.mode=slam` and `mapping.popup_enabled=true`. Once the
Webots simulation **starts running**, its robot controller starts the separate
`CMPE185 Learned Map - SLAM` popup. Loading a world while Webots is paused
cannot start the controller or popup until Play is pressed.

SLAM starts from the configured known HOME pose, learns walls/obstacles from
LiDAR, and plans on the learned occupancy grid. The reference building map
may appear in the original student display strictly as a visual backdrop;
it is not passed to the SLAM mapper or route planner.

The optional launcher also defaults to SLAM:

```cmd
py tools\launch_mapping_demo.py
```

Explicit alternatives remain available:

```cmd
py tools\launch_mapping_demo.py --mode off
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

The T10 suite **explicitly** chooses `CMPE185_MAPPING_MODE=off` for baseline
and full-student MCL/A* trials and `slam` for SLAM trials, and sets
`CMPE185_MAPPING_WINDOW=0` so unattended trials do not open the popup. Its
50-trial comparison plan and grading criteria are unchanged.

## Latest uploaded run review

Source: `results(20261130-220115).zip`, in particular the following two
uncertain-start runs from the seeded smoke-test suite:

| Seed | Method and scenario | Supervisor goals | Stop reason | Stop time | Final position error | Collisions |
| --- | --- | --- | --- | --- | --- | --- |
| 4 | `full_student_method`, `uncertain_start` | 1 of 2 target goals | `localization_exhausted` | 266.368 s | 0.235 m | 0 |
| 3 | `full_student_method`, `uncertain_start` | 1 of 2 target goals | `localization_exhausted` | 296.384 s | approximately 0.265 m | 0 |

For seed 4, the Supervisor recorded Goal A at approximately 50.4 s.
The robot then traveled toward B in cautious mode. Its reported position
error was near 0.05 m around t=100 s and rose to approximately 0.22 m near
t=140 s, when `CAUTIOUS_NAVIGATION_STOPPED` occurred. It then spent the
remaining budget in fallback localization and stopped. There were many
`ROUTE_INVALIDATED`/`REPLAN_REQUEST` events in the central corridor, indicating
route churn around the temporary obstacle layer in addition to the eventual
localization demotion. This is not proven to be a collision or a failure of
SLAM; the recorded `method` is `full_student_method`.

A separate short `slam`/`nominal` result with seed 4 in this ZIP ended around
23 simulated seconds with zero goals; it is too short to evaluate SLAM mission
success and was not the uncertain-start run described above.

### Remaining issue

Seed-4 MCL/A* uncertain-start navigation remains unverified and failed the
recorded smoke trial. Avoid lowering global recovery thresholds or hardcoding
corridor choices solely in response to this result. Next diagnostic work
should trace whether repeatedly invalidated temporary obstacle cells cause
loss of route progress, and whether the pose-consistency check around the
central divider can preserve a valid cautious pose safely. These are separate
from making SLAM the default interactive mode.

## Verification of this release

- Full Python regressions: 345 passed.
- Static project validator: passed.
- Deterministic 23-waypoint baseline: passed, 4/4 goals, no checker collisions.
- Verified default `slam` mode and popup enabled in config, and launcher
  defaults to SLAM via a mocked Webots-launch test.
- T10 explicit mode selection and popup suppression retained.
- Actual Webots interactive launch and full SLAM mission still require Windows verification.
