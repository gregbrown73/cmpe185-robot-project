# T10 uncertain-start Goal A -> Goal B handoff correction

## Observed evidence (2026-11-30 seed-1 Webots run)

The uploaded `results(4).zip` contains a single uncertain-start trial. Ground-truth evaluation reached Goal A (1/4) with no collision episode. The controller remained on A (student goals 0/4) and entered `route_waiting` while its route was exhausted. At the last logged pose, the MCL estimate was (-3.182891, 2.132016) m, 0.070 m from configured Goal A (-3.2, 2.2) m. The ground-truth position error was 0.088 m.

MCL reported `LOCALIZING`, but cautious navigation was active. The top hypothesis probability was near 1 and the dominant particle cluster was compact (0.104 m RMS positional spread, 0.113 rad heading spread). The competing candidate's mean scan score remained close enough that MCL's global recovery criterion did not promote the estimate to trusted `TRACKING` (`recovery_competitor_score_margin` 0.028 versus 0.05 required). The particle cloud need **not** collapse into one literal point, and particle probability alone cannot resolve map aliases.

## Targeted changes

- Centralize estimated-goal handoff in `cautious_navigation.advance_intermediate_goal_if_ready()`.
- Evaluate the handoff before route update/replanning in `project_starter.py`. This prevents exhausted or invalidated route bookkeeping from masking a goal reached under a still-unconfirmed, but strongly supported, estimated pose.
- Preserve the same guarded provisional requirements (global uncertain start, active cautious movement, translated scan evidence, dominant compact hypothesis, and actual estimated distance within 0.10 m). The change does not convert `LOCALIZING` into `TRACKING`, relax scan-score separation, use Supervisor truth, or let cautious mode declare final HOME completion. Kidnapped recovery remains strict.
- Reset the cautious route pose anchor after a successful intermediate goal change, so movement toward B does not inherit the previous leg's invalidation history.
- Use the existing Task 3 `GOAL_REACHED` event for internal goal progression (ground-truth scoring still comes only from the Supervisor). An earlier branch used the unregistered `PROVISIONAL_GOAL_ADVANCED` event name, which would raise if executed. A distinct console message identifies provisional handoffs.
- Print a rate-limited explanation when the estimated robot pose is already inside goal tolerance but goal progression is still being withheld. Keep the Task 3 event vocabulary unchanged.

## Validation

- All 301 offline Python regression tests passed, including tests replaying the recorded MCL position/evidence values from the failed handoff and guards rejecting kidnapped, weak-evidence, or final HOME progression.
- Static validation passed.
- Deterministic 23-waypoint baseline reached four goals without collisions.
- Quick plan preview generated exactly one uncertain-start seed-1 case.
- **Not yet validated in live Webots.** Do not count this as a passed uncertain-start mission until the Supervisor reaches A and B, and the controller visibly routes onward.

## Next smoke test (Windows CMD, project root)

`py tools\run_task10_matrix.py --quick --execute --rendering --scenarios uncertain_start --methods full_student_method`

The quick test terminates when the Supervisor confirms A and B or a failure/stall/timeout condition. The complete T10 dataset still requires all four goals and uses seeds 1 through 5.
