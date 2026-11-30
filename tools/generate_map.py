#!/usr/bin/env python3
"""Generate the occupancy CSV used by the Webots project.

The geometry list mirrors the fixed walls and cargo boxes in
`worlds/cmpe185_indoor_delivery.wbt`. Coordinates use the student project
frame, where x points right and y points up on the map.
"""

from __future__ import annotations

import csv
import json
from math import cos, sin
from pathlib import Path


RESOLUTION = 0.1
ORIGIN_X = -4.0
ORIGIN_Y = -3.0
WIDTH = 80
HEIGHT = 60

# Rectangles are (xmin, xmax, ymin, ymax), inclusive by physical overlap.
WALL_RECTANGLES = [
    (-4.0, -3.9, -3.0, 3.0),
    (3.9, 4.0, -3.0, 3.0),
    (-4.0, 4.0, -3.0, -2.9),
    (-4.0, 4.0, 2.9, 3.0),
    (-4.0, -2.6, -0.65, -0.55),
    (-1.4, 1.4, -0.65, -0.55),
    (2.6, 4.0, -0.65, -0.55),
    (-4.0, -2.6, 0.55, 0.65),
    (-1.4, 1.4, 0.55, 0.65),
    (2.6, 4.0, 0.55, 0.65),
    (-0.05, 0.05, -3.0, -0.6),
    (-0.05, 0.05, 0.6, 3.0),
]


# The cargo model names, sizes, poses, and yaw angles are shared with the
# Webots world and checked by tests/test_static_cargo_obstacles.py.
CARGO_CONFIG = Path(__file__).resolve().parents[1] / "maps" / "static_cargo_obstacles.json"


def cargo_rectangles() -> list[tuple[float, float, float, float]]:
    """Footprints of the two fixed, LiDAR-visible cargo props.

    The two props are axis-aligned in world coordinates (0 / 90 degree yaw).
    For any other orientation, use polygon-cell overlap rather than this
    conservative axis-aligned bounding-box rasterization.
    """
    specs = json.loads(CARGO_CONFIG.read_text(encoding="utf-8"))["obstacles"]
    footprints = []
    for spec in specs:
        angle = float(spec["yaw_rad"])
        c, s = cos(angle), sin(angle)
        # This map rasterizer supports only world-axis-aligned crate footprints.
        if min(abs(s), abs(c)) > 1e-6:
            raise ValueError("Static cargo map requires a 0/90/180/270 degree yaw")
        wx = abs(c) * spec["size_x"] + abs(s) * spec["size_y"]
        wy = abs(s) * spec["size_x"] + abs(c) * spec["size_y"]
        x, y = spec["center_x"], spec["center_y"]
        footprints.append((x-wx/2, x+wx/2, y-wy/2, y+wy/2))
    return footprints


def cell_overlaps_rectangle(row: int, col: int, rectangle: tuple[float, ...], resolution: float = RESOLUTION, height: int = HEIGHT) -> bool:
    """Return True when a grid cell has nonzero overlap with a wall."""
    xmin, xmax, ymin, ymax = rectangle
    cell_xmin = ORIGIN_X + col * resolution
    cell_xmax = cell_xmin + resolution
    # CSV rows are top to bottom.
    cell_ymax = ORIGIN_Y + (height - row) * resolution
    cell_ymin = cell_ymax - resolution
    # A touching edge has zero occupied area. Ignore floating-point noise at
    # exact grid boundaries instead of inventing an extra occupied row.
    eps = 1e-9
    return (cell_xmax > xmin + eps and cell_xmin < xmax - eps
            and cell_ymax > ymin + eps and cell_ymin < ymax - eps)


def build_grid(resolution: float = RESOLUTION) -> list[list[int]]:
    """Rasterize the same measured wall/crate rectangles at either resolution.

    MCL keeps its tested 0.10-m map. A* and the display use the 0.05-m
    version so a narrow detour can be represented without crossing obstacles.
    """
    width = round(8.0 / resolution)
    height = round(6.0 / resolution)
    grid = [[0 for _ in range(width)] for _ in range(height)]
    shapes = WALL_RECTANGLES + cargo_rectangles()
    for row in range(height):
        for col in range(width):
            if any(cell_overlaps_rectangle(row, col, wall, resolution, height)
                   for wall in shapes):
                grid[row][col] = 100
    return grid


def main() -> None:
    project_root = Path(__file__).resolve().parents[1]
    for resolution, name in ((RESOLUTION, "building_map.csv"),
                             (0.05, "building_map_fine.csv")):
        output_path = project_root / "maps" / name
        output_path.parent.mkdir(parents=True, exist_ok=True)
        cells = build_grid(resolution)
        with output_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerows(cells)
        print(f"Wrote {len(cells)} x {len(cells[0])} occupancy grid to {output_path}")


if __name__ == "__main__":
    main()

