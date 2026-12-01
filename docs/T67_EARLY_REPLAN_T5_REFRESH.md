# Nov 29 T7 obstacle / T5 recovery follow-up

## Evidence from the submitted Webots runs

- `run_20261129_171332_400092_p3756`: reached goal A, but later repeatedly logged `NO_PATH` and `INVALID_START`; the controller was near a blocker and stopped safely. This is a T7 integration problem, not an MCL tracking failure.
- `run_20261129_171615_039822_p31424`: 3 recovery hypotheses remained after the robot exhausted its 24-action movement budget. Periodic global refresh ran twice but did not establish a unique pose. This is a safe non-recovery, not evidence that three hypotheses are guaranteed to resolve.

## Code changes

1. **Preserve obstacle silhouette.** The T7 temporary-obstacle layer now confirms each free-space LiDAR hit cell across multiple scans and retains all confirmed surface cells. It no longer collapses a wide blocker into a single planning point. The raw static map remains unchanged.
2. **Proactively invalidate unsafe routes.** When the confirmed dynamic obstacle layer changes, the controller validates the remaining route against the newly inflated grid. An intersecting route is invalidated and A* replans immediately, before waiting for a near-contact safety event.
3. **Avoid repeated blocked-route requests while no route exists.** The safety-triggered `BLOCKED` request is issued only while following a route. A `NO_PATH` state continues retrying at the configured planning interval, without a second contradictory blocked request on the same tick.
4. **Disable periodic T5 global-refresh by default.** `localization.recovery_global_refresh_enabled` is now `false`. Initial kidnapped-robot global scan matching, multi-hypothesis tracking, and active lookahead remain enabled. Turn this setting back on to rerun periodic scan matches if a correct mode was lost.

The 0.20 m static/dynamic planning inflation has **not** been reduced. If a temporary obstacle physically blocks every route at 0.20 m, `NO_PATH` and a safety stop are correct. A relocated obstacle can still produce an `INVALID_START` if the robot is already inside the inflated dynamic obstacle; this update attempts to avoid that situation by replanning earlier, but cannot guarantee recovery if the obstacle is teleported onto the robot.

## Reproduction and tests

From the project root in CMD:

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
py tools\run_task67_scenarios.py --scenario all --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

For manual testing, open the `.wbt` file in this ZIP, let the robot follow an initial route, then move the red obstacle **ahead** of the robot rather than on top of it. Watch for `ROUTE_INVALIDATED` events in `student.csv` and a newer A* route version. The robot should route around it if a 0.20 m-clear path exists; otherwise it should stop with `NO_PATH` rather than drive into it. The previous version's 149 planning attempts should be substantially reduced, but the live result requires Webots confirmation.

For kidnapping, press `K` once after normal tracking and check that initial global scan matching still produces a small set of plausible locations. Expect `recovery_global_refresh_count` to remain zero with the default setting. There is no hardcoded target of exactly three hypotheses: the number is determined by the map and observed LiDAR.

The Python regression suite includes a multi-cell blocker geometry test, proactive route-validation test, and optional global-refresh test. The deterministic baseline is unchanged. These offline checks **do not** demonstrate live obstacle avoidance or kidnapped localization recovery.
