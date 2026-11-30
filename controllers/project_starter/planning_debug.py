"""Small, optional snapshot for diagnosing A* NO_PATH in real Webots runs."""
from __future__ import annotations

import csv
import json
from pathlib import Path


def write_failed_plan_snapshot(run_dir, static_grid, combined_grid, *,
                               pose, goal, reason, time_s, dynamic_cells,
                               static_clearance_m, dynamic_clearance_m) -> None:
    """Record the last failed planning grid, without affecting robot control.

    Values: 0=free, 1=static inflated wall/crate, 2=temporary obstacle
    (including dynamic inflation). Raw static and combined grids are untouched.
    """
    if (static_grid.width != combined_grid.width
            or static_grid.height != combined_grid.height
            or static_grid.resolution != combined_grid.resolution):
        raise ValueError('Planning snapshot requires aligned grid geometries')
    output = Path(run_dir)
    output.mkdir(parents=True, exist_ok=True)
    inflated_static = static_grid.inflated(static_clearance_m)
    with (output / 'last_no_path_grid.csv').open('w', newline='', encoding='utf-8') as handle:
        writer = csv.writer(handle)
        for row in range(combined_grid.height):
            writer.writerow([
                1 if inflated_static.occupied(row, col)
                else 2 if combined_grid.occupied(row, col)
                else 0
                for col in range(combined_grid.width)
            ])
    metadata = {
        'time_s': round(float(time_s), 3),
        'plan_status': str(reason),
        'estimated_pose_xy_m': [float(pose.x), float(pose.y)],
        'goal_xy_m': [float(goal[0]), float(goal[1])],
        'confirmed_temporary_cells': int(dynamic_cells),
        'static_clearance_m': float(static_clearance_m),
        'temporary_clearance_m': float(dynamic_clearance_m),
        'grid_resolution_m': combined_grid.resolution,
        'legend': {'0': 'free', '1': 'static wall/crate margin', '2': 'temporary obstacle margin'},
    }
    (output / 'last_no_path.json').write_text(json.dumps(metadata, indent=2)+'\n',encoding='utf-8')
