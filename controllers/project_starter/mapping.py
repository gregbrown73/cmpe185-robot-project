"""LiDAR-only learned occupancy grid, shared by MCL mapping and full SLAM.

This module NEVER loads the supplied building_map.csv and never accepts
Supervisor pose. Unknown cells are distinct from free cells (-1 vs 0).
The supplied OccupancyGrid type is used only as a geometry/data adapter.
"""
from __future__ import annotations

import csv
import json
import math
import os
import time
from pathlib import Path

from occupancy_grid import OccupancyGrid


def _replace_snapshot_with_retry(source, target):
    """Retry a short Windows viewer/file-handle race when publishing snapshots.

    Tk PhotoImage may briefly hold the old PPM open. On Windows, replacing
    that destination can raise PermissionError (WinError 5). A short bounded
    retry keeps the original atomic replace semantics and never changes the
    controller's localization, mapping, or navigation state.
    """
    for attempt in range(4):
        try:
            os.replace(source, target)
            return
        except PermissionError:
            if attempt == 3:
                raise
            time.sleep(0.01 * (attempt + 1))


def _pose(pose):
    if hasattr(pose, 'x'):
        return float(pose.x), float(pose.y), float(pose.theta)
    return tuple(float(v) for v in pose[:3])


def _clip_to_rectangle(x0, y0, x1, y1, xmin, ymin, xmax, ymax):
    """Clip ray to the valid map interior, returning endpoint and clipping flag."""
    dx, dy = x1 - x0, y1 - y0
    t = 1.0
    for start, delta, low, high in ((x0, dx, xmin, xmax), (y0, dy, ymin, ymax)):
        if abs(delta) < 1e-12:
            if start < low or start > high:
                return None
        else:
            t = min(t, (high - start) / delta if delta > 0 else (low - start) / delta)
    if t < 0:
        return None
    return x0 + t * dx, y0 + t * dy, t < (1.0 - 1e-9)


class StudentMapper:
    """Bounded inverse sensor model with independent, UNKNOWN-initialized cells.

    Bounds describe only the experiment workspace, NOT walls/obstacles.
    Measurements are robot-FLU point-cloud coordinates (forward, left).
    A valid return >= max_range is free-space-only, not an obstacle hit.
    """

    def __init__(self, occupancy_grid=None, *, bounds=(-4., -3., 4., 3.),
                 resolution=0.05, hit_log_odds=0.85, miss_log_odds=-0.40,
                 log_odds_limit=4.0, min_range=0.05, max_range=4.0):
        if occupancy_grid is not None:
            # Legacy scaffold supported a grid argument. Borrow only its
            # dimensions; its static occupancy values are NEVER read.
            bounds = (occupancy_grid.origin_x, occupancy_grid.origin_y,
                      occupancy_grid.origin_x + occupancy_grid.width * occupancy_grid.resolution,
                      occupancy_grid.origin_y + occupancy_grid.height * occupancy_grid.resolution)
            resolution = occupancy_grid.resolution
        self.origin_x, self.origin_y, right, top = map(float, bounds)
        self.resolution = float(resolution)
        if self.resolution <= 0 or right <= self.origin_x or top <= self.origin_y:
            raise ValueError('Invalid learned-map bounds/resolution')
        self.width = round((right - self.origin_x) / self.resolution)
        self.height = round((top - self.origin_y) / self.resolution)
        if self.width <= 0 or self.height <= 0:
            raise ValueError('Empty learned map')
        self.hit = float(hit_log_odds)
        self.miss = float(miss_log_odds)
        self.limit = float(log_odds_limit)
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.reset()

    def reset(self):
        self.log_odds = [[0.0] * self.width for _ in range(self.height)]
        self.observations = [[0] * self.width for _ in range(self.height)]
        self.scan_count = 0
        self.version = 0
        # Dynamic candidates: cells seen FREE repeatedly, then observed
        # OCCUPIED. Unknown-first wall observations remain ordinary walls.
        # Never expire by elapsed time; clear when free-ray evidence wins.
        self.dynamic_candidates = set()

    def in_bounds(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        bottom = math.floor((y - self.origin_y) / self.resolution)
        return self.height - 1 - bottom, col

    def cell_to_world(self, row, col):
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (self.height - row - 0.5) * self.resolution)

    def observed(self, row, col):
        return self.in_bounds(row, col) and self.observations[row][col] > 0

    def evidence(self, row, col, delta):
        if not self.in_bounds(row, col):
            return
        self.log_odds[row][col] = max(-self.limit, min(self.limit, self.log_odds[row][col] + delta))
        self.observations[row][col] += 1

    def trace_cells(self, x0, y0, x1, y1):
        """Grid DDA line trace, including both endpoints, with bounded travel."""
        # This clipped segment is valid only when the origin is inside the map.
        row, col = self.world_to_cell(x0, y0)
        if not self.in_bounds(row, col):
            return []
        xmax = self.origin_x + self.width * self.resolution - 1e-8
        ymax = self.origin_y + self.height * self.resolution - 1e-8
        clipped = _clip_to_rectangle(x0, y0, x1, y1,
                                     self.origin_x + 1e-8, self.origin_y + 1e-8,
                                     xmax, ymax)
        if clipped is None:
            return []
        x1, y1, _ = clipped
        # Convert to bottom-based continuous cell coordinates. DDA touches each
        # cell along the ray in order, without skipping long diagonal segments.
        gx0 = (x0 - self.origin_x) / self.resolution
        gy0 = (y0 - self.origin_y) / self.resolution
        gx1 = (x1 - self.origin_x) / self.resolution
        gy1 = (y1 - self.origin_y) / self.resolution
        cx, cy = math.floor(gx0), math.floor(gy0)
        ex, ey = math.floor(gx1), math.floor(gy1)
        dx, dy = gx1 - gx0, gy1 - gy0
        sx, sy = (1 if dx > 0 else -1 if dx < 0 else 0), (1 if dy > 0 else -1 if dy < 0 else 0)
        tdx = abs(1 / dx) if dx else float('inf')
        tdy = abs(1 / dy) if dy else float('inf')
        tmx = ((cx + 1 - gx0) / dx if sx > 0 else (cx - gx0) / dx if sx < 0 else float('inf'))
        tmy = ((cy + 1 - gy0) / dy if sy > 0 else (cy - gy0) / dy if sy < 0 else float('inf'))
        cells = []
        for _ in range(self.width + self.height + 2):
            if not (0 <= cx < self.width and 0 <= cy < self.height):
                break
            cells.append((self.height - 1 - cy, cx))
            if (cx, cy) == (ex, ey):
                break
            if tmx < tmy:
                cx += sx
                tmx += tdx
            elif tmy < tmx:
                cy += sy
                tmy += tdy
            else:
                # Exact corner crossing: conservative occupancy at both sides
                # is not needed for sensor inverse model; diagonal is visited.
                cx += sx
                cy += sy
                tmx += tdx
                tmy += tdy
        return cells

    def update(self, pose, scan_points_robot, *, trusted=True, max_beams=120):
        if not trusted:
            return False
        x, y, theta = _pose(pose)
        if not all(map(math.isfinite, (x, y, theta))) or not self.in_bounds(*self.world_to_cell(x, y)):
            return False
        scan = list(scan_points_robot)
        if not scan:
            return False
        stride = max(1, math.ceil(len(scan) / max(1, int(max_beams))))
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        updates = 0
        for forward, left in scan[::stride]:
            if not math.isfinite(forward) or not math.isfinite(left):
                continue
            radius = math.hypot(forward, left)
            if radius < self.min_range or radius > self.max_range + 0.08:
                continue
            hit = radius < self.max_range - 0.06
            scale = min(1.0, self.max_range / radius)
            end_x = x + scale * (cos_t * forward - sin_t * left)
            end_y = y + scale * (sin_t * forward + cos_t * left)
            xmax = self.origin_x + self.width * self.resolution - 1e-8
            ymax = self.origin_y + self.height * self.resolution - 1e-8
            clipped = _clip_to_rectangle(x, y, end_x, end_y,
                                         self.origin_x + 1e-8, self.origin_y + 1e-8,
                                         xmax, ymax)
            if clipped is None:
                continue
            end_x, end_y, clipped_at_boundary = clipped
            cells = self.trace_cells(x, y, end_x, end_y)
            if not cells:
                continue
            for row, col in cells[:-1]:
                self.evidence(row, col, self.miss)
                if (row, col) in self.dynamic_candidates and self.log_odds[row][col] < -0.7:
                    self.dynamic_candidates.discard((row, col))
            # A max-range or clipped ray is only evidence of free space.
            endpoint = cells[-1]
            is_hit = hit and not clipped_at_boundary
            if (is_hit and self.observations[endpoint[0]][endpoint[1]] >= 4
                    and self.log_odds[endpoint[0]][endpoint[1]] <= -1.6):
                self.dynamic_candidates.add(endpoint)
            self.evidence(*endpoint, self.hit if is_hit else self.miss)
            if (not is_hit and endpoint in self.dynamic_candidates
                    and self.log_odds[endpoint[0]][endpoint[1]] < -0.7):
                self.dynamic_candidates.discard(endpoint)
            updates += 1
        if updates:
            self.scan_count += 1
            self.version += 1
        return updates > 0

    def cell_value(self, row, col):
        if not self.observations[row][col]:
            return -1
        value = self.log_odds[row][col]
        if value >= 0.65:
            return 100
        if value <= -0.20:
            return 0
        return -1  # genuinely ambiguous: NOT free

    def occupancy_grid(self, *, unknown_as_occupied=False):
        cells = [[self.cell_value(r, c) for c in range(self.width)] for r in range(self.height)]
        if unknown_as_occupied:
            cells = [[100 if v == -1 else v for v in row] for row in cells]
        return OccupancyGrid(cells, self.resolution, self.origin_x, self.origin_y)

    def dynamic_world_points(self):
        """Tentative mobile surfaces: previously free cells now occupied.

        This is a temporal classifier, not object recognition. It cannot
        identify a red blocker seen for the first time in unknown space.
        """
        return [self.cell_to_world(r, c) for r, c in sorted(self.dynamic_candidates)
                if self.cell_value(r, c) == 100]

    def occupied_count(self):
        return sum(self.cell_value(r, c) == 100
                   for r in range(self.height) for c in range(self.width))

    def known_count(self):
        return sum(self.cell_value(r, c) != -1
                   for r in range(self.height) for c in range(self.width))

    def rgb(self):
        palette = {-1: (174, 182, 191), 0: (250, 250, 248), 100: (37, 44, 57)}
        pixels = bytearray()
        for r in range(self.height):
            for c in range(self.width):
                pixels.extend(palette[self.cell_value(r, c)])
        return bytes(pixels)

    def save(self, directory: Path, *, basename='learned_map', pose=None, goals=None,
             route=None, status='', include_csv=True, extra_metadata=None):
        """Export inspectable map + metadata + image; never include truth data."""
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        if include_csv:
            with (directory / f'{basename}.csv').open('w', newline='', encoding='utf-8') as handle:
                csv.writer(handle).writerows(self.occupancy_grid().cells)
        metadata = dict(resolution=self.resolution, origin=[self.origin_x, self.origin_y, 0.0],
                        width=self.width, height=self.height, unknown_value=-1,
                        occupied_value=100, free_value=0, scans=self.scan_count,
                        data_source='robot_lidar_and_estimated_pose_only',
                        pose=list(_pose(pose)) if pose is not None else None,
                        goals=goals or [], route=route or [], status=status)
        # Only user-interface annotations. Never add these to the learned cells.
        if extra_metadata:
            metadata.update(extra_metadata)
        destination = directory / f'{basename}.json'
        temp = directory / f'{basename}.json.tmp'
        temp.write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
        _replace_snapshot_with_retry(temp, destination)
        ppm = directory / f'{basename}.ppm'
        temp_ppm = directory / f'{basename}.ppm.tmp'
        temp_ppm.write_bytes(f'P6\n{self.width} {self.height}\n255\n'.encode('ascii') + self.rgb())
        _replace_snapshot_with_retry(temp_ppm, ppm)
        return ppm
