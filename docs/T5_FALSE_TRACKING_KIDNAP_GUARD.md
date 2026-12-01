# T5 regression guard: false TRACKING after kidnapping

## Why this patch is narrow

The HOME-leg and movable-red-obstacle detour logic in T6/T7 is **unchanged**.
This update only changes when *kidnapped* MCL recovery is allowed to collapse
several global pose hypotheses into one trusted pose. All preexisting
baseline/reference results are preserved in the project.

## Reproduced failure

In `run_20261129_203827_343773_p17288` the true robot and MCL estimate were
approximately 4 m apart, yet the filter entered `TRACKING` at t=25.536 s.
The recovery step finished at t=25.440 s, after **0.215 m / 6 translated
observations**. Its leading wrong map mode had posterior probability 97.7%,
so the old 0.18 m / 3-observation threshold permitted a premature collapse.
After collapsing, the competing location hypotheses were discarded; the normal
particle filter had no way to detect the map alias immediately.

## Change

- For recovery *from a detected loss*, require **at least 0.65 m of encoder
  translation and 15 translated LiDAR observations** before uniquely
  confirming `TRACKING`, in addition to the existing scan-score, probability,
  and competing-map-mode checks.
- Keep the previous confirmation limits for ordinary initialization; nominal
  starts should not change.
- Do **not** add Supervisor truth to runtime decisions, do not change the map,
  MCL measurement model, particle count, or dynamic obstacle planner.
- Prior to full confirmation, an already-stable leading mode can still enter
  the existing low-speed `CAUTIOUS` A* mode once its separate multi-view safety
  gate is met. If ambiguity increases it must stop.

These additional requirements are a safety guard against the observed early
false recovery, not a proof that every later `TRACKING` is correct. Geometric
symmetry, incorrect maps, or unexpected obstacles can still cause errors.

## Run tests

From the project root on Windows CMD:

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
```

For a real Webots kidnapping run, reach `TRACKING`, press `K` once, then check
`results/run_.../mcl.csv` and `py tools\check_t5_recovery.py`.
The expected key checks are: no `TRACKING` after only a few translated views,
no route/goal credit based on an unconfirmed pose, and if one hypothesis later
becomes reliably distinguishable the robot may transition to confirmed
`TRACKING` and refresh its A* path.

If available, include the Supervisor `evaluation.csv` for ground-truth
validation **offline only**. No automatic Webots outcome is claimed here.
