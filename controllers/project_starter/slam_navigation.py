"""Conservative goal-biased frontier navigation on a *learned* map only.

Unknown is NOT free. The planner never reads the instructor occupancy CSV.
Its frontier targets are generated from LiDAR-observed free-space boundaries.
"""
from __future__ import annotations

import heapq
import math

from occupancy_grid import OccupancyGrid
from planning import SUCCESS, plan_world_path


class LearnedMapNavigator:
    def __init__(self, clearance_m=0.12):
        self.clearance_m = max(0.08, float(clearance_m))
        self.visited = {}
        self.target = None
        self.target_kind = ''
        self.last_status = 'WAITING_FOR_MAP'
        self.active_clearance_m = self.clearance_m

    def build_grid(self, mapper, *, clearance_m=None):
        """Inflate measured walls, then block unknown cells (without inflating unknown)."""
        raw = mapper.occupancy_grid()
        offsets = []
        clearance = self.clearance_m if clearance_m is None else float(clearance_m)
        cells_radius = math.ceil(clearance / mapper.resolution)
        for dr in range(-cells_radius, cells_radius + 1):
            for dc in range(-cells_radius, cells_radius + 1):
                if math.hypot(dr, dc) * mapper.resolution <= clearance:
                    offsets.append((dr, dc))
        data = [row[:] for row in raw.cells]
        for r in range(mapper.height):
            for c in range(mapper.width):
                if raw.cells[r][c] != 100:
                    continue
                for dr, dc in offsets:
                    rr, cc = r + dr, c + dc
                    if raw.in_bounds(rr, cc):
                        data[rr][cc] = 100
        for r in range(mapper.height):
            for c in range(mapper.width):
                if raw.cells[r][c] < 0:
                    data[r][c] = 100
        return raw, OccupancyGrid(data, raw.resolution, raw.origin_x, raw.origin_y)

    def _reachable(self, grid, start):
        if grid.occupied(*start):
            return {}, {}
        distance = {start: 0.}
        came_from = {}
        heap = [(0., start)]
        movements = ((1, 0, 1.), (-1, 0, 1.), (0, 1, 1.), (0, -1, 1.),
                     (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
                     (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)))
        while heap:
            cost, cell = heapq.heappop(heap)
            if cost > distance.get(cell, float('inf')) + 1e-9:
                continue
            r, c = cell
            for dr, dc, length in movements:
                rr, cc = r + dr, c + dc
                if grid.occupied(rr, cc):
                    continue
                if dr and dc and (grid.occupied(r + dr, c) or grid.occupied(r, c + dc)):
                    continue
                next_cell = (rr, cc)
                new_cost = cost + length
                if new_cost < distance.get(next_cell, float('inf')):
                    distance[next_cell] = new_cost
                    came_from[next_cell] = cell
                    heapq.heappush(heap, (new_cost, next_cell))
        return distance, came_from

    @staticmethod
    def _frontier_gain(raw, r, c):
        """Count accessible UNKNOWN sectors, not shadows behind walls.

        A naïve square-neighborhood frontier detects unknown space *behind*
        a known divider as reachable exploration. That caused Goal B runs
        to circle the north-room wall indefinitely. Trace rays across the
        raw grid, stopping at learned obstacles; only count directly visible
        unknown sectors which the robot can actually investigate.
        """
        if raw.cells[r][c] != 0:
            return 0
        directions = ((1, 0), (-1, 0), (0, 1), (0, -1),
                      (1, 1), (1, -1), (-1, 1), (-1, -1),
                      (1, 2), (1, -2), (-1, 2), (-1, -2),
                      (2, 1), (2, -1), (-2, 1), (-2, -1))
        gain = 0
        for dr, dc in directions:
            norm = math.hypot(dr, dc)
            for step in range(1, 9):
                rr = r + round(step * dr / norm)
                cc = c + round(step * dc / norm)
                if not raw.in_bounds(rr, cc):
                    break
                value = raw.cells[rr][cc]
                if value == 100:
                    break
                if value == -1:
                    gain += 1
                    break
        return gain

    def _is_frontier(self, raw, r, c):
        return self._frontier_gain(raw, r, c) >= 2

    def record_stalled_target(self):
        if self.target_kind == 'FRONTIER' and self.target is not None:
            key = (round(self.target[0] / .35), round(self.target[1] / .35))
            self.visited[key] = self.visited.get(key, 0) + 3

    def plan(self, mapper, start_xy, goal_xy):
        raw, safe = self.build_grid(mapper)
        start = safe.world_to_cell(*start_xy)
        self.active_clearance_m = self.clearance_m
        if not raw.in_bounds(*start):
            self.target = None
            self.last_status = 'OUTSIDE_LEARNED_MAP'
            return [], self.last_status
        if safe.occupied(*start):
            # Common at a discovered doorway: a *real free start* can lie
            # inside our conservative wall-inflation halo. Do not freeze
            # forever; plan with a physically safe but narrower margin, and
            # let the LiDAR emergency layer guard every wheel command.
            if raw.cells[start[0]][start[1]] == 0:
                _, narrow = self.build_grid(mapper, clearance_m=0.055)
                if not narrow.occupied(*start):
                    safe = narrow
                    self.active_clearance_m = 0.055
            if safe.occupied(*start):
                self.target = None
                self.last_status = 'START_NOT_OBSERVED_FREE'
                return [], self.last_status
        goal = safe.world_to_cell(*goal_xy)
        if not safe.occupied(*goal):
            route, status = plan_world_path(safe, start_xy, goal_xy)
            if status == SUCCESS:
                self.target = tuple(goal_xy)
                self.target_kind = 'GOAL'
                self.last_status = ('NARROW_GOAL_PATH' if self.active_clearance_m < self.clearance_m else 'GOAL_PATH')
                return route, self.last_status
        costs, parents = self._reachable(safe, start)
        winner = None
        winner_score = float('inf')
        for r, c in costs:
            if not self._is_frontier(raw, r, c):
                continue
            point = safe.cell_to_world(r, c)
            travel = costs[(r, c)] * mapper.resolution
            # Don't keep selecting a point already visible at the robot's feet.
            if travel < 0.22:
                continue
            bin_key = (round(point[0] / 0.35), round(point[1] / 0.35))
            seen = self.visited.get(bin_key, 0)
            distance_to_goal = math.hypot(point[0] - goal_xy[0], point[1] - goal_xy[1])
            # Prefer unexplored open regions over narrow sensor shadows near
            # walls. Repeated failed frontiers receive explicit penalties.
            gain = self._frontier_gain(raw, r, c)
            score = 0.45 * travel + distance_to_goal + 2.0 * seen - 0.13 * gain
            if score < winner_score:
                winner = (r, c, point, bin_key)
                winner_score = score
        if winner is None:
            self.target = None
            self.last_status = 'NO_REACHABLE_FRONTIER'
            return [], self.last_status
        r, c, point, key = winner
        self.target = point
        self.target_kind = 'FRONTIER'
        # A* also verifies/collision-checks any simplification.
        route, status = plan_world_path(safe, start_xy, point)
        self.last_status = (('NARROW_FRONTIER_PATH' if self.active_clearance_m < self.clearance_m else 'FRONTIER_PATH') if status == SUCCESS else status)
        return route, self.last_status
