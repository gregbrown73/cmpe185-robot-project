# T5 map asymmetry experiment: two smaller wooden crates

This project contains two **stationary, LiDAR-visible** `WoodenBox` factory
container PROTOs placed close to the **red marks in the supplied Webots
screenshot**. Their physical footprints are represented in the static occupancy
map consumed by MCL and A*. These are not the movable red T7 obstacle.

## New positions and dimensions

| Crate | Webots/world center (x, y) | Size (x, y, z) | Rotation | Occupied footprint |
|---|---|---|---|---|
| `STATIC_WOODEN_CRATE` | (-1.65, 2.35) m | 0.30 x 0.22 x 0.30 m | 0 deg | x [-1.85, -1.55], y [2.24, 2.46] |
| `STATIC_EAST_WOODEN_CRATE` | (3.25, 0.25) m | 0.30 x 0.22 x 0.30 m | 90 deg | x [3.09, 3.31], y [0.10, 0.40] |

The positions approximate the user-drawn red marks (upper-left room near the
north wall, and the right-hand middle corridor). Both crates are **smaller**
than the previous 0.55 m wooden crate and 0.68 m cardboard box. Both are
static (`mass 0`, `locked TRUE`) and tall enough for LiDAR. The orientation
difference is intentional and helps introduce different scan geometry.

The upper crate is deliberately lowered by 0.37 m from its marked
position so it is **separated from the north wall by three free grid rows**
(at 0.10 m/cell). Its footprint ends at y=2.46 m, while the north wall
begins at y=2.90 m. The corridor crate leaves a physical passage around it;
with the project's **0.20 m occupancy inflation**, however, not every narrow
corridor bypass will necessarily remain traversable. The four ordered mission
legs are independently validated to remain connected at 0.20 m.

## Keeping Webots, the map, and the deterministic simulator consistent

- `worlds/cmpe185_indoor_delivery.wbt`: two `WoodenBox` PROTO instances.
- `maps/static_cargo_obstacles.json`: source of crate positions, sizes, yaw.
- `tools/generate_map.py`: rasterizes their axis-aligned world footprints.
- `maps/building_map.csv`: regenerated occupancy grid (`100` for occupied).
- `tools/simulate_baseline.py`: reads the same crate configuration to reproduce
  LiDAR geometry and collision checks offline.
- `tests/test_static_cargo_obstacles.py`: confirms world/map agreement,
  near-wall fit, LiDAR visibility, T7 static-obstacle classification, and A*
  connectivity at 0.20 m.

To change the crates later, edit the world instances and their matching
`maps/static_cargo_obstacles.json` specs, then from the project root run:

```powershell
py tools/generate_map.py
py tools/validate_project.py
py -m unittest discover -s tests -v
```

The footprint generator deliberately supports only world-axis-aligned box
footprints (yaw of 0, 90, 180 or 270 degrees). A diagonal crate would require
more precise polygon rasterization to prevent over-occupying free space.

## Webots verification

1. Open the updated world; both boxes should now look like **small wooden
   crates** and appear near the two red annotations from the screenshot.
2. Run a normal mission and confirm no new collisions and A* still navigates
   around statically occupied cells.
3. Run the kidnapped MCL scenarios and compare hypothesis ambiguity with the
   original symmetric-world results. The location of an added landmark does
   not guarantee success if it is not visible from the robot's sensing path.
4. Optionally run the T6/T7 obstacle suite. The movable red block must remain
   **absent** from the static map and be handled by the dynamic obstacle layer.

Historical baseline files are preserved for comparison. Changing geometry can
change live Webots LiDAR observations, so previously recorded baselines do not
represent this new physical environment.
