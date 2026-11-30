"""Occupancy-grid loading, coordinate conversion, and collision inflation."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from math import ceil, hypot, isfinite
from pathlib import Path


def _parse_scalar(value: str):
    value = value.strip().strip('"').strip("'")
    if value.startswith("[") and value.endswith("]"):
        return [float(item.strip()) for item in value[1:-1].split(",")]
    try:
        return int(value)
    except ValueError:
        try:
            return float(value)
        except ValueError:
            return value


def load_simple_yaml(path: Path) -> dict:
    """Read the flat metadata format used by this project without PyYAML."""
    data: dict = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or ":" not in line:
            continue
        key, value = line.split(":", 1)
        data[key.strip()] = _parse_scalar(value)
    return data


@dataclass
class OccupancyGrid:
    cells: list[list[int]]
    resolution: float
    origin_x: float
    origin_y: float
    occupied_value: int = 100
    inflation_radius_m: float = 0.0

    @property
    def height(self) -> int:
        return len(self.cells)

    @property
    def width(self) -> int:
        return len(self.cells[0]) if self.cells else 0

    @classmethod
    def from_files(cls, metadata_path: Path, grid_path: Path | None = None) -> "OccupancyGrid":
        metadata = load_simple_yaml(metadata_path)
        if grid_path is None:
            grid_path = metadata_path.parent / str(metadata["image"])
        with grid_path.open(newline="", encoding="utf-8") as handle:
            cells = [[int(value) for value in row] for row in csv.reader(handle)]
        origin = metadata["origin"]
        grid = cls(
            cells=cells,
            resolution=float(metadata["resolution"]),
            origin_x=float(origin[0]),
            origin_y=float(origin[1]),
            occupied_value=int(metadata.get("occupied_value", 100)),
            inflation_radius_m=float(metadata.get("inflation_radius", 0.0)),
        )
        if grid.width != int(metadata["width"]) or grid.height != int(metadata["height"]):
            raise ValueError("Map dimensions do not match building_map.yaml")
        return grid

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        col = int((x - self.origin_x) // self.resolution)
        row_from_bottom = int((y - self.origin_y) // self.resolution)
        row = self.height - 1 - row_from_bottom
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        x = self.origin_x + (col + 0.5) * self.resolution
        row_from_bottom = self.height - 1 - row
        y = self.origin_y + (row_from_bottom + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def occupied(self, row: int, col: int) -> bool:
        return not self.in_bounds(row, col) or self.cells[row][col] >= self.occupied_value

    def world_occupied(self, x: float, y: float) -> bool:
        return self.occupied(*self.world_to_cell(x, y))


    def footprint_clear(self, x: float, y: float, radius_m: float) -> bool:
        """True only if a circular robot does not intersect any occupied cell.

        Test against cell *rectangles*, not their centers. A robot can occupy
        a free grid cell yet overlap the neighboring wall. Out-of-map space is
        treated as occupied. At radius zero this is a center-only check.
        """
        if radius_m < 0.0:
            raise ValueError("Robot radius must be non-negative")
        if not all(isfinite(v) for v in (x, y, radius_m)):
            return False
        if radius_m == 0.0:
            return not self.world_occupied(x, y)

        r = self.resolution
        if (
            x - radius_m < self.origin_x
            or x + radius_m > self.origin_x + self.width * r
            or y - radius_m < self.origin_y
            or y + radius_m > self.origin_y + self.height * r
        ):
            return False

        # Only nearby cells can intersect the disk, even when the radius is
        # considerably larger than the map resolution.
        min_col = max(0, int((x - radius_m - self.origin_x) // r))
        max_col = min(self.width - 1, int((x + radius_m - self.origin_x) // r))
        min_bottom_row = max(0, int((y - radius_m - self.origin_y) // r))
        max_bottom_row = min(self.height - 1, int((y + radius_m - self.origin_y) // r))
        for bottom_row in range(min_bottom_row, max_bottom_row + 1):
            row = self.height - 1 - bottom_row
            bottom = self.origin_y + bottom_row * r
            for col in range(min_col, max_col + 1):
                if not self.occupied(row, col):
                    continue
                left = self.origin_x + col * r
                dx = max(left - x, 0.0, x - (left + r))
                dy = max(bottom - y, 0.0, y - (bottom + r))
                if dx * dx + dy * dy < radius_m * radius_m:
                    return False
        return True

    def footprint_path_clear(
        self, start_x: float, start_y: float, end_x: float, end_y: float,
        radius_m: float,
    ) -> bool:
        """Check the swept disk along a short particle/odometry motion."""
        distance = hypot(end_x - start_x, end_y - start_y)
        # Sample at <= 1/4 cell; additionally <= 1/2 robot radius so a
        # narrow grazing collision is not missed between sample positions.
        step = min(self.resolution / 4.0, max(radius_m / 2.0, 0.005))
        steps = max(1, ceil(distance / step))
        for index in range(steps + 1):
            fraction = index / steps
            if not self.footprint_clear(
                start_x + fraction * (end_x - start_x),
                start_y + fraction * (end_y - start_y),
                radius_m,
            ):
                return False
        return True

    def inflated(self, radius_m: float) -> "OccupancyGrid":
        radius_cells = ceil(radius_m / self.resolution)
        occupied_cells = [
            (row, col)
            for row in range(self.height)
            for col in range(self.width)
            if self.occupied(row, col)
        ]
        new_cells = [row[:] for row in self.cells]
        for source_row, source_col in occupied_cells:
            for row in range(source_row - radius_cells, source_row + radius_cells + 1):
                for col in range(source_col - radius_cells, source_col + radius_cells + 1):
                    if not self.in_bounds(row, col):
                        continue
                    if hypot(row - source_row, col - source_col) * self.resolution <= radius_m:
                        new_cells[row][col] = self.occupied_value
        return OccupancyGrid(
            new_cells,
            self.resolution,
            self.origin_x,
            self.origin_y,
            self.occupied_value,
            self.inflation_radius_m,
        )

