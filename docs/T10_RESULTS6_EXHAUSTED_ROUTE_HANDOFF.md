# T10 results(6): uncertain-start exhausted-route handoff hardening

## Input evidence (seed 1, three-scenario two-goal smoke run)

- Uncertain start: true ordered goal progress 1/4. Last estimated pose near A: (-3.182891, 2.132016), approximately 0.070 m from (-3.2, 2.2). MCL remained `LOCALIZING` with cautious navigation active. Route index/count was 4/4; controller state was `route_waiting`. Position error from **evaluation-only** CSV was approximately 0.088 m. There were no recorded collisions. The run stopped before B.
- Blocked route: reached A and B, smoke PASS, and confirmed obstacle move applied. No collisions recorded.
- Kidnapped: accepted `TRACKING` recovery and reached A, but its 240-second smoke limit occurred before B; this was a timeout rather than a confirmed indefinite stall.

## Specific change

The existing early goal-handoff function already accepts the saved uncertain-start MCL values in offline replay, but the real controller did not leave A. A separate, guarded arrival confirmation now runs **in the route-exhausted `route_waiting` branch**. This backup guard requires:

- initial **global/uncertain-start** mode (not kidnapped or nominal), with MCL still `LOCALIZING` and cautious navigation active;
- a next/intermediate goal (never final HOME), an estimated pose within the existing 0.10 m controller tolerance, and two seconds of continuous acceptable evidence;
- a stable, compact, scan-plausible local MCL hypothesis and sufficient translated observations, according to the same `provisional_goal_blockers` gate as the existing handoff.

If it succeeds, the route manager advances to the next configured goal and requests a new A* plan. It never reads or modifies Supervisor ground truth, never forces MCL into `TRACKING`, and never changes the strict final mission-completion requirements. The ordinary handoff remains the first opportunity; the new monitor is a backup only for an exhausted route.

For diagnosis, if it is still waiting within 0.20 m of a configured goal, the controller periodically reports why. It also writes a tiny `goal_handoff_debug.jsonl` next to `student.csv` so the refusal reason survives an interrupted console.

## Testing and status

- Offline regression suite: 307 passed.
- Static validation: passed.
- Deterministic baseline: 4/4 goals, zero simulated checker collisions.
- This fix has NOT yet been live-tested in Webots. The persisted diagnostic will distinguish a pose-tolerance problem, a localization-evidence gate, and an integration issue if it remains stuck.

From the updated project root, run the single Webots smoke test:

```cmd
py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method --seed 1
```

Do not start the official 50-trial data collection until this uncertain-start case is satisfactorily validated. Earlier official data must be retained as a separate pre-fix dataset.
