# T10 results(3) dynamic-obstacle / localization feedback repair

The 16-run results(3) batch showed that the prior localization guards fixed the
uncertain-start crash and allowed two uncertain-start seeds to reach A+B, but
most remaining failures were dominated by repeated `BLOCKED` replanning while
the MCL pose remained accurate. Several runs generated more than 140 route
invalidations with tens of temporary cells.

This revision makes the trusted T7 overlay more conservative without using any
Supervisor truth in the robot controller:

- trusted dynamic hits are limited to 2.0 m and use a small range-dependent
  static-wall exclusion;
- repeated votes must come from encoder poses separated by 0.03 m;
- MCL's robust scan no longer drops the generic worst 25% of a scan. It masks
  only endpoints that land close to already-confirmed unexpected surfaces and
  are still inconsistent with the known static map;
- the low-score loss detector is given 8 updates instead of 3, allowing a
  newly encountered movable obstacle a short interval to be classified before
  forcing global relocalization; and
- `trusted_obstacle_debug.jsonl` records confirmed robot-derived dynamic cells
  during TRACKING for the next live diagnosis.

The evaluation Supervisor remains offline-only for scoring/debugging. No
ground-truth pose, blocker coordinate, GPS, or evaluation CSV data is consumed
by the student controller.
