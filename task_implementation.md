# CMPE185 implementation roadmap (updated T9-T11)

This file was absent from the T5-T8 input ZIP. The assignment PDF in
`docs/8 CMPE 185 Group Project.pdf` remains authoritative; see `TASK_LIST.md`
for the original task contracts and `docs/T9_T10_T11_IMPLEMENTATION.md` for
actual code, configuration, commands, results and limitations.

- **T8**: Keep original behavior and modes. Offline regressions pass. Live
  Webots multi-scenario acceptance still to be confirmed.
- **T9**: Runner + offline failure triage implemented. Run at least one complete
  full-student mission per required scenario; preserve all failures and
  inspect no-path, false TRACKING, collision and recovery behavior.
- **T10**: The 4 x 2 x 5 matrix generator, orchestration, matched scenario
  settings, raw logging and aggregate analysis are implemented. The user
  explicitly deferred collecting the 40-trial dataset to T12.
- **T11a**: LiDAR occupancy mapping using trusted MCL pose, independent
  learned map and saved map. Interactive popup shows LiDAR-confirmed unexpected
  red cells; a persistent, evidence-cleared dynamic occupancy layer informs
  this extension's A* planning without modifying the frozen MCL+A* mode.
- **T11b**: Optional scan-matching occupancy SLAM in an initially unknown map,
  known configured HOME pose/heading and goal coordinates; frontier/A* motion
  using the learned map only, not the preloaded static occupancy map. No
  kidnapped scenario is required for SLAM. End-to-end **Webots mission still
  needs validation**; offline synthetic small-room four-goal smoke passes.
  Learned-map exploration now retains valid frontier routes and excludes
  wall-occluded frontiers. Both popups show current A* paths and dotted follower connector;
  occupancy's popup shows the reference static walls as a display backdrop
  and amber first-scan candidates plus confirmed red cells. SLAM's Webots
  student display shows the static map for visual comparison only; the SLAM
  popup shows what the independent learned map actually contains.
- **T12**: Freeze the required `mapping.mode=off` comparison implementation;
  execute the 40 trials, inspect failures, generate report figures, demo video,
  presentation and reproducible submission. Do not cherry-pick trial seeds.

Any T5-T7 reliability changes should preserve tested behavior, be supported
by deterministic tests and repeated Webots evidence, and must not delay
T9-T11 extension implementation unnecessarily.
