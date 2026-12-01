# T10 route geometry and uncertain-start recovery review (Nov 30, 2026)

## Evidence examined

Input: `task10_suites(2).zip`, suite `20261130_020528`, from the Webots
rollback build configured at 200 MCL particles and 40 LiDAR beams. The
nominal trial stopped automatically at A+B; uncertain_start stopped with
`localization_exhausted`; blocked_route was interrupted, so is not a pass.
The files `evaluation.csv`, `mcl.csv`, `student.csv` and stop records were
examined without feeding Supervisor poses into production logic.

### Why A->B sometimes takes the lower passage

The 5 cm static building grid does **not** encode a lower-only route. From
A=(-3.2,2.2) to B=(1.3,2.2), A* finds a collision-checked upper passage:
~7.46 m using 0.20 m wall padding, or ~7.22 m using the existing 0.10 m
narrow-passage mode. Confirmed LiDAR surfaces change the available paths.
With a synthetic observed box surface in the center corridor, the wide route
is ~7.78 m and drops below it; the narrow route stays above and is ~7.22 m.
The previous required 0.60 m saving prevented selection of that ~0.56 m
shorter route. We changed the *minimum saving* to 0.40 m. We have NOT reduced
physical safety clearance, rewritten wall geometry, or added goal-specific
waypoints. If the observed upper passage is genuinely obstructed, A* can still
select the lower passage or stop safely.

The reverse C->HOME leg is also tested: with the same synthetic obstacle,
the shorter safe route remains on the lower side. This is determined by
geometry and planning cost, not goal labels.

### Why uncertain-start localization stalled

At the configured first seed, ground truth began near (2.0,1.65). At t~55 s,
MCL held a dominant but incorrect hypothesis near (1.78,-2.23) and an
alternative near (2.12,2.23). The posterior favored the wrong mode by nearly
100%, but the average *scan-agreement* advantage over its competitor was only
~0.011; MCL's own independent-recovery criterion requires >=0.05. Previously,
provisional cautious navigation could nevertheless follow the dominant mode.

Changes:

1. Provisional cautious navigation also requires the existing 0.05 LiDAR
   score-separation margin when MCL reports such a diagnostic, and continues
   to require translated multi-view evidence, compactness and dominance.
2. While scan evidence is still tied, **information-seeking motion only**
   retains geographically distinct low-posterior candidate poses, balances
   their predicted scan differences, and checks each short motion against
   the inflated map for **all** plausible candidate poses. This does not
   change MCL weights, the navigation pose, trusted-map cells, or the
   TRACKING acceptance gate.
3. Expanded information-gain lookahead from 3 to 6 short steps (only the
   first 0.12 m step is executed before reading LiDAR again) and the bounded
   exploration decision budget from 24 to 36.
4. Enabled the already-implemented, at-most-twice LiDAR global candidate
   refresh during extended ambiguous recovery. Candidate refresh uses
   robot LiDAR and map, never Supervisor ground truth.

On the saved near-60 s uncertain-start hypotheses, the old chooser returned
no informative action; the revised scan-tied chooser produces a safe short
motion with positive predicted gain. It does **not** guarantee eventual
localization in Webots: repeated full-lidar validation is still required.

## Invariants retained

- MCL 200 particles; 40 LiDAR beams.
- A*, including diagonal corner-cut prevention, route simplification checks,
  separate static/dynamic clearance and emergency stopping.
- Baseline 23-waypoint method remains separate from student A*.
- Existing dynamic-obstacle TTL, SLAM, occupancy popup, seeded T10 matrix,
  quick two-goal smoke targets and 50-trial full experiment plan.
- No Supervisor truth or evaluation log enters the robot controller.

## Test commands (Windows CMD from repository root)

Focused three-scenario smoke test, **with rendering**:

```
py tools\run_checks.py --full --baseline && py tools\run_task10_matrix.py --quick --execute --rendering --scenarios nominal uncertain_start blocked_route --methods full_student_method
```

The smoke trials stop at A+B or the configured failure/timeout conditions;
they are not final official four-goal runs. Do not start the full 50-trial
collection until a Webots check confirms stable route-following and safe
uncertain-start behavior.

## Validation performed here

279 Python tests, static validator, and deterministic baseline passed.
New geometry and saved-MCL-hypothesis tests passed. Webots is unavailable
in this environment; *live* navigation changes remain unverified.
