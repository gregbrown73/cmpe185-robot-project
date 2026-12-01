# T5 recovery: dominant-cluster cautious routing and simpler display

## What the Nov 29 run showed

In the uploaded `run_20261129_190354_707899_p35156` session, kidnapping
produced three recovery hypotheses. By approximately t=135 s the leading
mode had ~99.56% posterior mass, with translated LiDAR evidence, but the
controller remained in `localization_active_*` or `localization_active_exhausted`.
At t=174 s its leading mass was ~99.80%, while global particle spread was
~0.31 m. The previous cautious gate required global spread <=0.16 m. Even a
small fraction of particles several meters away inflates the global RMS.
Hence provisional route following never started, even though this run's
leading candidate was about 5 cm from Supervisor truth (an *evaluation-only*
measurement that is not used by the controller).

## Updated behavior

- Keep the original strict MCL `TRACKING` logic unchanged; the controller does
  **not** use Supervisor truth and does not falsely claim verified recovery.
- Compute three new *diagnostic* measures around the highest-ranked recovery
  hypothesis: local position RMS, local heading RMS, and the proportion of
  weighted particles near that pose. Faraway alternatives are excluded from
  the local RMS but still shown as particles and still participate in MCL.
- For entry into `CAUTIOUS_NAVIGATION`, require a dominant posterior (>=99.5%,
  second <=0.5%), at least 0.65 m translated travel and 15 translated scans,
  six stable new views, sufficient LiDAR match, compact local position/heading
  distribution, and >=90% of particles in that leading cluster.
- Continue updating MCL and monitoring the criteria while driving at a
  maximum of 0.035 m/s. A jump or renewed ambiguity immediately interrupts
  route following and returns to bounded recovery if movement budget remains.
- Keep the main hypothesis as the *red* navigation pose with one heading arrow.
  Show the ordinary MCL particles as tiny *orange* pixels; do not draw the
  extra large hypothesis dots or duplicate black arrows. The display remains
  one window only. No particles are forcibly snapped onto the red pose.
- In `mcl.csv`, the new `dominant_*` fields describe only the leading cloud;
  `position_spread_m` and `heading_spread_rad` continue to describe the entire
  belief. The `check_t5_recovery.py` tool prints both cautious transitions and
  the final local cluster measurements.

## Remaining limitations

Provisional following is *not* a proof that the chosen location is correct.
If look-alike rooms produce nearly identical LiDAR views, a confident
posterior can still choose the wrong mode. This experimental state therefore
retains reduced speeds, live avoidance, replan-on-pose-shift, and stop-on-
ambiguity. It intentionally cannot mark a delivery goal reached while MCL is
unconfirmed; `TRACKING` remains required for confirmed goal completion.

## Webots test

Open the updated `.wbt` world, allow normal `TRACKING`, press `K` **once**,
and watch the *single* display. As the dominant orange cluster persists,
expect a console `CAUTIOUS_NAVIGATION` message and `cautious_drive` after a
fresh A* route. If confidence drops, expect `CAUTIOUS_NAVIGATION_STOPPED` and
recovery movement if budget remains. In the project root (Windows CMD), run:

```cmd
py tools\check_t5_recovery.py
```

For a new automated kidnapping trial (only the specified test, not all
obstacle-free scenarios):

```cmd
py tools\run_task1_scenarios.py --scenario kidnap --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Offline tests and deterministic baselines are not substitutes for this live
Webots check. Earlier baseline CSVs and historical results are preserved.
