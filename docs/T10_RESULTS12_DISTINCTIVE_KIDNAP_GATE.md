# T10 results(20261201-083021): distinctive-feature kidnap gate

The six-run hard-scenario batch completed 5/6 full missions: uncertain-start seeds 1-3 and kidnapped seeds 1-2 reached all four ordered goals. Kidnapped seed 3 detected the teleport correctly but then promoted a 180-degree symmetric corridor alias after only 0.434 m / 12 recovery views. The wrong mode had high wall/corridor scan agreement, so posterior dominance and mean scan score alone were insufficient.

This revision keeps the existing fast kidnapped recovery shortcut but requires at least one translated scan where multiple LiDAR endpoints agree with a small isolated static occupancy component. These components are detected generically from occupancy-grid connectivity; in the supplied map they correspond to the two wooden crates that intentionally break environmental symmetry. No crate coordinates, Supervisor pose, evaluation data, or kidnap pose are used.

The ordinary kidnapped recovery and the mature 3 m / 80-view escape path do not require distinctive-feature evidence. Therefore a robot that cannot currently see a crate continues active information-seeking rather than falsely declaring TRACKING.

New MCL diagnostics:
- recovery_distinctive_observation_count
- recovery_distinctive_total_hits
- recovery_distinctive_last_hits

Validation: 424 Python tests pass, static project validation passes, and the deterministic four-goal baseline completes with zero collision.
