# T10: Selective cautious-mode rollback and route-endpoint fix

## Scope

This update is based on the interrupted `results(20261130-224639).zip` seed-3 and seed-4 Webots uncertain-start runs. Neither run is treated as an accepted full mission. The robot controller never reads Supervisor ground truth for localization or navigation; Supervisor logs were used only in the offline diagnosis.

## Evidence from the uploaded runs

- Seed 4 (uncertain start): physically reached A (1/4 ground-truth goals) but failed to reach B. 79 A* attempts; 55 `PATH_INVALID`, 23 `BLOCKED`, and one `GOAL_CHANGED`. At approximately 52.7 s a burst of `PATH_INVALID` planning occurred once per 32 ms control step near A. Later, close to the dynamic blocker, the pose error grew and cautious localization ended.
- Seed 3 (uncertain start): physically reached A (1/4). 30 A* attempts; 20 `PATH_INVALID`, 7 `BLOCKED`, two goal changes, and one `LOCALIZATION_RECOVERED`. After the localizer lost its previous provisional pose, it later accepted a geographically incorrect global hypothesis. The seed-3 run is *not* a reliable localization success.
- Both runs were stopped manually. Their final run times and lack of mission completion are not evidence of a completed failure-free four-goal mission.

## Targeted modifications

1. **Final waypoint vs. goal tolerance:** RouteManager previously consumed the last route waypoint when within `route_point_tolerance` (typically 0.075 m), while unconfirmed MCL required a tighter `goal_tolerance` (0.06 m). That could exhaust the route 6-7 cm short of an intermediate goal, triggering continuous `PATH_INVALID` replans without driving any closer. The final waypoint now uses the smaller goal tolerance when it represents the mission goal. Intermediate route points retain their original tolerance, and non-goal route endpoints retain their original replan behavior.
2. **Revert recent independent-view confirmation only:** The new movement-gated vote experiment could prevent an actual red blocker from becoming a confirmed provisional obstacle if the robot was already stopped. Cautious-mode obstacle confirmation again accepts repeated consecutive scans. The stronger known-wall exclusion, static-ray consistency checks, 1.6-m range limit, short TTL, and the separate trusted T7 detector remain unchanged. The optional detector implementation still supports the old multiview mechanism, but the cautious-mode production configuration explicitly disables its movement/time gates.
3. **Do not change unrelated systems:** The global-localization acceptance criteria, ordinary T7 detector, SLAM planning/map, 200 MCL particles, 40 beams, wheel-speed limits, default interactive SLAM popup, and fixed 50-trial T10 matrix remain intact.

## Verification

- 367 Python regression tests: pass.
- Static project validation: pass.
- Deterministic four-goal baseline: pass.
- Focused regressions: tight final-goal tolerance does not exhaust the route early; intermediate and non-goal route behaviors remain unchanged; a stationary red-block-like return confirms in the restored cautious detector; a known wall return does not.
- Full 50-trial dry-run plan: pass, with seeds 1-5, baseline + student method in four scenarios, and SLAM only nominal/blocked-route.

These tests establish the code behavior, not a Webots success claim.

## Windows Webots commands (run from project root)

Render seed 3:

```
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 3
```

Render seed 4:

```
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 4
```

After smoke checks are acceptable, run the final unattended 50 trials with rendering disabled:

```
py tools\run_task10_matrix.py --include-slam --execute
```

The smoke suite counts A and B. The official dataset counts all four goals. Preserve any incomplete / failed trials instead of discarding them from analysis.

## If repeated A* `BLOCKED` transitions persist

Collect the `student.csv`, `mcl.csv`, `evaluation.csv`, and `provisional_obstacle_debug.jsonl` files for the trial. Investigate confirmed dynamic cells around the actual blocker and predicted static-wall clearance before altering MCL trust thresholds or A* corridor preferences again. In particular, don't infer a hardcoded route is required from a single screenshot; the shortest safe path can change with the observed blocker footprint.
