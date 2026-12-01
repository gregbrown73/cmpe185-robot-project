# dc04f5d selective stability rollback

Compared with uploaded snapshot `dc04f5dc99be8f790b0d2050f7851e9182789ba4` and the four rendered current runs.

## Evidence

- Coordinate-frame conversion and waypoint follower code are unchanged between the old snapshot and current code.
- In the nominal rendered run, pose error stayed near 1-2 cm until the current dynamic-beam mask activated near the red blocker; it then drifted to roughly 0.6 m while MCL still reported TRACKING.
- All four rendered runs produced repeated `confirmed dynamic obstacle intersects remaining route` invalidations after Goal A. The movement-gated detector reveals the blocker cells gradually, so an A* route can be invalidated repeatedly by later cells from the same physical box.

## Default rollback

1. `localization.tracking_dynamic_beam_mask_enabled = false`: normal TRACKING uses the full selected LiDAR scan, like the older snapshot.
2. `controller.legacy_t7_obstacle_confirmation = true`: trusted and provisional obstacle layers use the historical consecutive-scan T7 confirmation behavior.

The newer implementations remain in source behind these flags for later A/B tests. Current speed, 200-particle/40-beam settings, recovery safeguards, visualization, SLAM/mapping, logging, Task-10 runner, watchdogs, goal handoff, and route manager are retained. No prohibited Supervisor/evaluation truth is used.
