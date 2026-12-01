"""Temporary planning obstacles built from confirmed LiDAR observations."""

# TASK 7: Temporary obstacle confirmation, expiry, and planning-map support.

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, ceil, cos, hypot, isfinite, pi, sin, sqrt

from occupancy_grid import OccupancyGrid


@dataclass
class _PendingCell:
    """Confirmation bookkeeping for one dynamic-obstacle cell."""

    count: int
    last_seen_s: float
    last_vote_s: float = float("-inf")
    last_vote_pose: tuple[float, float, float] | None = None


def _pose_xytheta(pose: object) -> tuple[float, float, float]:
    """Read a project Pose2D or a three-value pose sequence."""
    if hasattr(pose, "x") and hasattr(pose, "y") and hasattr(pose, "theta"):
        return float(pose.x), float(pose.y), float(pose.theta)
    try:
        return float(pose[0]), float(pose[1]), float(pose[2])  # type: ignore[index]
    except (IndexError, KeyError, TypeError) as exc:
        raise TypeError("pose must provide x, y, and theta") from exc


class TemporaryObstacleLayer:
    """Track confirmed dynamic cells without modifying the static map."""

    def __init__(
        self, confirmation_count: int = 3, ttl_s: float = 5.0,
        *, wall_exclusion_base_m: float = 0.15,
        wall_exclusion_range_fraction: float = 0.0,
        extra_static_range_margin_m: float = 0.0,
        independent_vote_interval_s: float = 0.0,
        independent_vote_translation_m: float = 0.0,
        maximum_observation_range_m: float = 4.0,
        wall_heading_uncertainty_rad: float = 0.0,
        single_cluster_mode: bool = False,
        single_cluster_min_cells: int = 3,
        single_cluster_max_span_m: float = 0.75,
        single_cluster_max_cells: int = 24,
    ) -> None:
        # The default parameters reproduce the frozen, trusted T7 detector.
        # During *unconfirmed* MCL localization, small heading errors can
        # shift distant wall endpoints into unmapped free cells. Use an
        # expanded, range-dependent wall exclusion only for that provisional
        # layer; it cannot write to the trusted obstacle map.
        for name, value in (
            ('wall_exclusion_base_m', wall_exclusion_base_m),
            ('wall_exclusion_range_fraction', wall_exclusion_range_fraction),
            ('extra_static_range_margin_m', extra_static_range_margin_m),
            ('independent_vote_interval_s', independent_vote_interval_s),
            ('independent_vote_translation_m', independent_vote_translation_m),
            ('wall_heading_uncertainty_rad', wall_heading_uncertainty_rad),
        ):
            if not isfinite(float(value)) or float(value) < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        self.wall_exclusion_base_m = float(wall_exclusion_base_m)
        self.wall_exclusion_range_fraction = float(wall_exclusion_range_fraction)
        self.extra_static_range_margin_m = float(extra_static_range_margin_m)
        if not isfinite(float(maximum_observation_range_m)) or not 0.10 <= float(maximum_observation_range_m) <= 4.0:
            raise ValueError("maximum_observation_range_m must be between 0.1 and 4.0")
        # Default zero values preserve the original, trusted T7 behavior.
        # Only the global-start provisional layer opts into independent-view
        # voting, since repeated wall echoes at an uncertain heading are NOT
        # independent evidence of an unexpected object.
        self.independent_vote_interval_s = float(independent_vote_interval_s)
        self.independent_vote_translation_m = float(independent_vote_translation_m)
        self.maximum_observation_range_m = float(maximum_observation_range_m)
        if float(wall_heading_uncertainty_rad) > .30:
            raise ValueError('wall_heading_uncertainty_rad must not exceed 0.30')
        self.wall_heading_uncertainty_rad = float(wall_heading_uncertainty_rad)
        self.single_cluster_mode = bool(single_cluster_mode)
        self.single_cluster_min_cells = max(1, int(single_cluster_min_cells))
        self.single_cluster_max_span_m = float(single_cluster_max_span_m)
        self.single_cluster_max_cells = max(1, int(single_cluster_max_cells))
        if not isfinite(self.single_cluster_max_span_m) or self.single_cluster_max_span_m <= 0.0:
            raise ValueError("single_cluster_max_span_m must be finite and positive")
        # Simplified T7 mode keeps one compact unexpected object at a time.
        # This matches the project world (one movable red blocker) and avoids
        # turning every newly visible face cell into a separate planner edit.
        self._cluster_pending_cells: set[tuple[int, int]] = set()
        self._cluster_pending_count = 0
        self._cluster_pending_last_seen_s = float("-inf")
        # Confirmation and expiry are deliberately conservative so one noisy
        # LiDAR return cannot permanently alter the planning map.
        if confirmation_count < 1:
            raise ValueError("confirmation_count must be positive")
        if ttl_s <= 0.0:
            raise ValueError("ttl_s must be positive")
        self.confirmation_count = int(confirmation_count)
        self.ttl_s = float(ttl_s)
        # Confirmations use the normal MCL map; the A* map may have smaller
        # cells. Keep the source grid so confirmed physical surfaces can be
        # projected into the finer planning frame without index confusion.
        self._observation_grid: OccupancyGrid | None = None
        self._pending: dict[tuple[int, int], _PendingCell] = {}
        self._active: dict[tuple[int, int], float] = {}
        self._clear_scan_count: dict[tuple[int, int], int] = {}
        self.version = 0

    @staticmethod
    def _neighboring(a: tuple[int, int], b: tuple[int, int]) -> bool:
        """Return true when cells are the same or directly neighboring."""
        return max(abs(a[0] - b[0]), abs(a[1] - b[1])) <= 1

    @staticmethod
    def _find_neighbor(
        cells: dict[tuple[int, int], object],
        cell: tuple[int, int],
    ) -> tuple[int, int] | None:
        """Find a same/neighboring cell in a pending or active collection."""
        return next((candidate for candidate in cells if TemporaryObstacleLayer._neighboring(candidate, cell)), None)

    @staticmethod
    def _planning_representatives(
        cells: set[tuple[int, int]],
        cluster_radius_cells: int = 3,
    ) -> set[tuple[int, int]]:
        """Compress one obstacle's nearby LiDAR hit cells to one planning seed."""
        representatives: set[tuple[int, int]] = set()
        remaining = set(cells)
        while remaining:
            cluster = {remaining.pop()}
            changed = True
            while changed:
                changed = False
                for candidate in tuple(remaining):
                    if any(
                        max(abs(candidate[0] - member[0]), abs(candidate[1] - member[1]))
                        <= cluster_radius_cells
                        for member in cluster
                    ):
                        remaining.remove(candidate)
                        cluster.add(candidate)
                        changed = True
            mean_row = sum(cell[0] for cell in cluster) / len(cluster)
            mean_col = sum(cell[1] for cell in cluster) / len(cluster)
            representatives.add(
                min(
                    cluster,
                    key=lambda cell: (cell[0] - mean_row) ** 2 + (cell[1] - mean_col) ** 2,
                )
            )
        return representatives

    @staticmethod
    def _connected_components(cells: set[tuple[int, int]]) -> list[set[tuple[int, int]]]:
        """Return 8-connected cell components."""
        remaining = set(cells)
        components: list[set[tuple[int, int]]] = []
        while remaining:
            seed = remaining.pop()
            component = {seed}
            stack = [seed]
            while stack:
                row, col = stack.pop()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        candidate = (row + dr, col + dc)
                        if candidate in remaining:
                            remaining.remove(candidate)
                            component.add(candidate)
                            stack.append(candidate)
            components.append(component)
        return components

    def _select_single_cluster(
        self,
        candidates: dict[tuple[int, int], tuple[float, float, float]],
        grid: OccupancyGrid,
    ) -> set[tuple[int, int]]:
        """Select one compact unexpected object instead of many stray cells.

        The assignment world contains one movable red blocker.  Selecting the
        largest compact connected component rejects isolated projected wall
        echoes and, critically, gives the planner one stable obstacle update
        rather than dozens of cell-by-cell map revisions.
        """
        if not candidates:
            return set()
        valid: list[set[tuple[int, int]]] = []
        for component in self._connected_components(set(candidates)):
            if len(component) < self.single_cluster_min_cells:
                continue
            rows = [cell[0] for cell in component]
            cols = [cell[1] for cell in component]
            span = max(
                (max(rows) - min(rows) + 1) * grid.resolution,
                (max(cols) - min(cols) + 1) * grid.resolution,
            )
            if span <= self.single_cluster_max_span_m + 1e-9:
                valid.append(component)
        if not valid:
            return set()
        # Prefer support first, then the physically nearer cluster.
        chosen = min(
            valid,
            key=lambda component: (
                -len(component),
                sum(candidates[cell][0] for cell in component) / len(component),
            ),
        )
        if len(chosen) <= self.single_cluster_max_cells:
            return chosen
        # Preserve the observed footprint while bounding planner complexity:
        # evenly sample the sorted cells instead of keeping only one centroid.
        ordered = sorted(chosen)
        count = self.single_cluster_max_cells
        if count == 1:
            return {ordered[len(ordered) // 2]}
        indices = {round(i * (len(ordered) - 1) / (count - 1)) for i in range(count)}
        return {ordered[index] for index in indices}

    @staticmethod
    def _clusters_overlap(
        first: set[tuple[int, int]], second: set[tuple[int, int]], radius_cells: int = 2,
    ) -> bool:
        """True when two observations plausibly describe the same object."""
        return any(
            max(abs(a[0] - b[0]), abs(a[1] - b[1])) <= radius_cells
            for a in first for b in second
        )

    @staticmethod
    def _world_point(
        pose: tuple[float, float, float],
        point_robot: tuple[float, float],
    ) -> tuple[float, float]:
        """Transform robot FLU coordinates into the project world frame."""
        x, y, theta = pose
        forward, left = point_robot
        c = cos(theta)
        s = sin(theta)
        return x + c * forward - s * left, y + s * forward + c * left

    @staticmethod
    def _near_static_occupied(
        static_grid: OccupancyGrid,
        world_x: float,
        world_y: float,
        radius_m: float = 0.15,
    ) -> bool:
        """Ignore observations on or immediately beside known static walls."""
        if radius_m > 0.15 + 1e-9:
            # The provisional filter uses a larger, range-dependent radius.
            # OccupancyGrid.footprint_clear tests disk vs. cell rectangles
            # directly and is substantially cheaper than a large nested
            # search over wall-cell centers at every LiDAR observation.
            # Keep the original trusted-T7 0.15 m behavior byte-for-byte.
            return not static_grid.footprint_clear(world_x, world_y, radius_m)
        cell = static_grid.world_to_cell(world_x, world_y)
        if not static_grid.in_bounds(*cell):
            return True
        radius_cells = ceil(radius_m / static_grid.resolution) + 1
        for row in range(cell[0] - radius_cells, cell[0] + radius_cells + 1):
            for col in range(cell[1] - radius_cells, cell[1] + radius_cells + 1):
                if not static_grid.in_bounds(row, col) or not static_grid.occupied(row, col):
                    continue
                center_x, center_y = static_grid.cell_to_world(row, col)
                if hypot(world_x - center_x, world_y - center_y) <= radius_m + sqrt(2.0) * static_grid.resolution / 2.0:
                    return True
        return False

    def _expire(self, time_s: float) -> bool:
        """Remove expired confirmed cells and advance the planning version."""
        expired = [cell for cell, expiry in self._active.items() if time_s >= expiry]
        for cell in expired:
            del self._active[cell]
            self._clear_scan_count.pop(cell, None)
        if expired:
            self.version += 1
        return bool(expired)

    @staticmethod
    def _expected_static_range(
        grid: OccupancyGrid, origin: tuple[float, float],
        direction: tuple[float, float], measured_range: float,
        margin_m: float,
    ) -> float:
        """Ray trace only far enough to distinguish a new hit from mapped walls.

        This is an additional gate on top of the endpoint/wall exclusion. It
        prevents pose/grid discretization error near a static wall from being
        added as a free-space dynamic obstacle. A genuine box surface should
        be measurably *in front of* the predicted static surface.
        """
        step = max(0.0125, grid.resolution * 0.35)
        look_to = measured_range + margin_m
        count = ceil(look_to / step)
        for i in range(1, count + 1):
            distance = min(i * step, look_to)
            x = origin[0] + direction[0] * distance
            y = origin[1] + direction[1] * distance
            if grid.world_occupied(x, y):
                return distance
        return float('inf')

    def observe(
        self,
        scan_points_robot: list[tuple[float, float]],
        pose: object,
        static_grid: OccupancyGrid,
        time_s: float,
        localization_state: str = "TRACKING",
        *, motion_pose: object | None = None,
    ) -> bool:
        """Confirm LiDAR surfaces clearly closer than the static map predicts.

        Only measurements made with a trusted MCL pose update this layer.
        Cell votes are counted once per scan (not once per LiDAR point).
        """
        now = float(time_s)
        self._observation_grid = static_grid
        changed = self._expire(now)
        self._pending = {
            cell: pending for cell, pending in self._pending.items()
            if now - pending.last_seen_s <= self.ttl_s
        }
        if localization_state != "TRACKING":
            return changed

        robot_pose = _pose_xytheta(pose)
        # In uncertain localization, the estimated pose can drift while the
        # physical robot is stationary. Independent-view votes must be based
        # on wheel-encoder odometry, NOT on jumps in the MCL hypothesis.
        vote_pose = _pose_xytheta(motion_pose) if motion_pose is not None else robot_pose
        # A temporary observation is not permanent occupancy. A subsequent
        # LiDAR ray that clearly passes beyond its former surface is evidence
        # that the cell has become free. Require three consecutive clear scans
        # before erasing it to avoid flicker from noisy or grazing rays.
        valid_rays = []
        for point in scan_points_robot:
            try:
                px, py = float(point[0]), float(point[1])
            except (IndexError, TypeError, ValueError):
                continue
            distance = hypot(px, py)
            if isfinite(distance) and .05 <= distance <= self.maximum_observation_range_m:
                valid_rays.append((atan2(py, px), distance))
        for cell in (() if self.single_cluster_mode else tuple(self._active)):
            center_x, center_y = static_grid.cell_to_world(*cell)
            delta_x = center_x - robot_pose[0]
            delta_y = center_y - robot_pose[1]
            distance = hypot(delta_x, delta_y)
            if distance <= 0.15:
                # At very close range, a nearby face can dominate many rays;
                # rely on the expiry or future observations from farther away.
                self._clear_scan_count[cell] = 0
                continue
            bearing = atan2(delta_y, delta_x) - robot_pose[2]
            bearing = (bearing + pi) % (2*pi) - pi
            closest = min(
                valid_rays,
                key=lambda ray: abs((ray[0] - bearing + pi) % (2*pi) - pi),
                default=None,
            )
            if closest is None:
                continue
            bearing_error = abs((closest[0] - bearing + pi) % (2*pi) - pi)
            # Account for a hit's sub-cell position. The stored center can
            # differ by ~half a coarse cell from the actual observed ray.
            angular_tolerance = atan2(static_grid.resolution * .75, distance) + .015
            passed = bearing_error < angular_tolerance and closest[1] > distance + .20
            if passed:
                count = self._clear_scan_count.get(cell, 0) + 1
                if count >= 3:
                    del self._active[cell]
                    self._clear_scan_count.pop(cell, None)
                    self.version += 1
                    changed = True
                else:
                    self._clear_scan_count[cell] = count
            else:
                self._clear_scan_count[cell] = 0
        # One representative LiDAR hit per cell bounds raycasting work and
        # preserves an obstacle's *full width*, not just one cluster center.
        candidates: dict[tuple[int, int], tuple[float, float, float]] = {}
        for point in scan_points_robot:
            try:
                forward, left = float(point[0]), float(point[1])
            except (IndexError, TypeError, ValueError):
                continue
            distance = hypot(forward, left)
            if not isfinite(distance) or not (0.05 <= distance <= self.maximum_observation_range_m):
                continue
            world_x, world_y = self._world_point(robot_pose, (forward, left))
            cell = static_grid.world_to_cell(world_x, world_y)
            # Angular error produces lateral endpoint error proportional to
            # range. The defaults remain exactly the historical T7 values;
            # only cautious/unconfirmed observations widen this exclusion.
            wall_exclusion_m = min(
                0.65, self.wall_exclusion_base_m
                + self.wall_exclusion_range_fraction * distance,
            )
            if (not static_grid.in_bounds(*cell)
                    or self._near_static_occupied(
                        static_grid, world_x, world_y, wall_exclusion_m)):
                continue
            # During unconfirmed global localization a heading error of ~0.2
            # rad was observed before the seed-4 A->B stall. A known wall
            # then projected into free grid cells and repeatedly invalidated
            # A*. Reject an apparent new hit when a *small plausible yaw
            # correction* would place it on a known wall. This filter is used
            # ONLY by the provisional layer: trusted T7 defaults to zero.
            # The range test below remains necessary to retain genuinely
            # nearer obstacles such as the red movable blocker.
            if self.wall_heading_uncertainty_rad:
                theta = robot_pose[2]
                wall_alias = False
                for offset in (-self.wall_heading_uncertainty_rad,
                               self.wall_heading_uncertainty_rad):
                    altered_theta = theta + offset
                    wx = robot_pose[0] + cos(altered_theta)*forward - sin(altered_theta)*left
                    wy = robot_pose[1] + sin(altered_theta)*forward + cos(altered_theta)*left
                    if self._near_static_occupied(static_grid, wx, wy, .12):
                        wall_alias = True
                        break
                if wall_alias:
                    continue
            if cell not in candidates or distance < candidates[cell][0]:
                candidates[cell] = (distance, world_x, world_y)

        # A map endpoint at (roughly) the same range is a wall, not a new
        # obstacle. The 0.20-m discrepancy margin handles scan/pose noise and
        # Webots LiDAR origin offsets without suppressing a nearer cargo box.
        margin = (max(0.20, 2.0 * static_grid.resolution)
                  + self.extra_static_range_margin_m)
        unexpected: dict[tuple[int, int], tuple[float, float, float]] = {}
        for cell, (distance, world_x, world_y) in candidates.items():
            direction = ((world_x - robot_pose[0]) / distance,
                         (world_y - robot_pose[1]) / distance)
            predicted = self._expected_static_range(
                static_grid, robot_pose[:2], direction, distance, margin
            )
            if predicted > distance + margin:
                unexpected[cell] = (distance, world_x, world_y)

        if self.single_cluster_mode:
            selected = self._select_single_cluster(unexpected, static_grid)
            # Once one blocker is confirmed, freeze its shape.  New faces of
            # the same box refresh the TTL but do not increment map version or
            # invalidate the route again. A different cluster is ignored until
            # the first blocker naturally expires/clears.
            if self._active:
                active_cells = set(self._active)
                if selected and self._clusters_overlap(active_cells, selected):
                    expiry = now + self.ttl_s
                    for cell in self._active:
                        self._active[cell] = expiry
                        self._clear_scan_count[cell] = 0
                self._pending.clear()
                self._cluster_pending_cells.clear()
                self._cluster_pending_count = 0
                return changed

            if not selected:
                if now - self._cluster_pending_last_seen_s > self.ttl_s:
                    self._cluster_pending_cells.clear()
                    self._cluster_pending_count = 0
                    self._pending.clear()
                return changed

            if (self._cluster_pending_cells
                    and self._clusters_overlap(self._cluster_pending_cells, selected)):
                self._cluster_pending_count += 1
            else:
                self._cluster_pending_count = 1
            self._cluster_pending_cells = set(selected)
            self._cluster_pending_last_seen_s = now
            self._pending = {
                cell: _PendingCell(self._cluster_pending_count, now)
                for cell in selected
            }
            if self._cluster_pending_count >= self.confirmation_count:
                expiry = now + self.ttl_s
                self._active = {cell: expiry for cell in selected}
                self._clear_scan_count = {cell: 0 for cell in selected}
                self._pending.clear()
                self._cluster_pending_cells.clear()
                self._cluster_pending_count = 0
                self.version += 1
                changed = True
            return changed

        for cell, (distance, world_x, world_y) in unexpected.items():
            if cell in self._active:
                self._active[cell] = now + self.ttl_s
                self._clear_scan_count[cell] = 0
                continue
            if cell not in self._pending:
                self._pending[cell] = _PendingCell(0, now)
            pending = self._pending[cell]
            pending.last_seen_s = now
            if now - pending.last_vote_s < self.independent_vote_interval_s:
                continue
            if (pending.last_vote_pose is not None
                    and hypot(vote_pose[0] - pending.last_vote_pose[0],
                              vote_pose[1] - pending.last_vote_pose[1])
                    < self.independent_vote_translation_m):
                continue
            pending.count += 1
            pending.last_vote_s = now
            pending.last_vote_pose = vote_pose
            if pending.count >= self.confirmation_count:
                self._active[cell] = now + self.ttl_s
                del self._pending[cell]
                self.version += 1
                changed = True
        return changed

    def build_planning_grid(
        self,
        static_grid: OccupancyGrid,
        inflation_radius_m: float = 0.20,
        time_s: float = 0.0,
        start_xy: tuple[float, float] | None = None,
        *,
        dynamic_inflation_radius_m: float | None = None,
    ) -> OccupancyGrid:
        """Use full static-wall clearance, independent dynamic clearance.

        Unlike inflating the union by 0.20 m, separate dynamic clearance does
        not invent a passage-closing wall for a small movable object. A start
        already within dynamic padding may escape *only through physically
        clear cells*; the static 0.20-m wall clearance is never carved away.
        """
        self._expire(float(time_s))
        static_clear = static_grid.inflated(float(inflation_radius_m))
        cells = [row[:] for row in static_clear.cells]
        dyn_clearance = (float(inflation_radius_m) if dynamic_inflation_radius_m is None
                         else float(dynamic_inflation_radius_m))
        if dyn_clearance < 0.0:
            raise ValueError('dynamic inflation must not be negative')
        radius_cells = ceil(dyn_clearance / static_grid.resolution)
        observation_grid = self._observation_grid or static_grid
        for observed_row, observed_col in self._active:
            source_x, source_y = observation_grid.cell_to_world(observed_row, observed_col)
            source_row, source_col = static_grid.world_to_cell(source_x, source_y)
            for row in range(source_row - radius_cells, source_row + radius_cells + 1):
                for col in range(source_col - radius_cells, source_col + radius_cells + 1):
                    if (static_grid.in_bounds(row, col)
                            and hypot(row-source_row, col-source_col) * static_grid.resolution
                            <= dyn_clearance + 1e-9):
                        cells[row][col] = static_grid.occupied_value
        planning = OccupancyGrid(
            cells, static_grid.resolution, static_grid.origin_x,
            static_grid.origin_y, static_grid.occupied_value,
            inflation_radius_m=static_grid.inflation_radius_m,
        )
        if start_xy is None:
            return planning
        start = static_grid.world_to_cell(*start_xy)
        if not static_grid.in_bounds(*start) or not planning.occupied(*start):
            return planning

        # A robot may have been pushed or steered inside the *clearance padding*
        # of a wall, while its actual circular footprint remains collision-free.
        # Previously such a start returned INVALID_START forever; an already
        # parked temporary blocker then caused dozens of futile replans.
        # Search only for a short, physically traversable escape to the *full*
        # planning clearance.  The goal and every ordinary route segment still
        # require the configured 0.20 m static and dynamic planning clearances.
        # Neither actual static obstacles nor occupied dynamic footprints can
        # be carved, and a robot inside either one still remains stopped.
        # A start inside dynamic padding gets a slightly larger search budget,
        # while the older bounded static-margin escape stays available. Both
        # are short, physically checked exceptions, not ordinary A* routes.
        # Body radius ~.037 m; dynamic padding may trap an otherwise safe
        # start when a hit lies one 5-cm cell away. Preserve a 5-mm buffer
        # rather than wrongly declaring the robot to occupy the hit cell.
        # Static-wall escapes keep the more conservative 0.075-m margin.
        static_margin_escape = static_clear.occupied(*start)
        safe_radius = 0.075 if static_margin_escape else 0.042
        physically_free = static_grid.inflated(safe_radius)
        for observed_row, observed_col in self._active:
            source_x, source_y = observation_grid.cell_to_world(observed_row, observed_col)
            sr, sc = static_grid.world_to_cell(source_x, source_y)
            radius = ceil(safe_radius / static_grid.resolution)
            for r in range(sr-radius, sr+radius+1):
                for c in range(sc-radius, sc+radius+1):
                    if (static_grid.in_bounds(r,c) and
                            hypot(r-sr,c-sc)*static_grid.resolution <= safe_radius+1e-9):
                        physically_free.cells[r][c] = static_grid.occupied_value

        if (not static_grid.footprint_clear(*start_xy, safe_radius)
                or physically_free.occupied(*start)):
            return planning

        # Cardinal shortest-path search avoids diagonal corner cutting.  We
        # leave unrelated inflated cells intact, opening only the path from
        # this particular start to the closest fully-clear cell.  A five-cell
        # cap keeps escape motion bounded and never creates a global shortcut.
        from collections import deque
        max_steps = 5 if static_margin_escape else 12
        queue = deque([start])
        parents = {start: None}
        depths = {start: 0}
        exit_cell = None
        while queue:
            current = queue.popleft()
            if not planning.occupied(*current):
                exit_cell = current
                break
            if depths[current] >= max_steps:
                continue
            for dr, dc in ((0,1),(0,-1),(1,0),(-1,0)):
                candidate = (current[0]+dr, current[1]+dc)
                if (candidate in parents or physically_free.occupied(*candidate)
                        or (not static_margin_escape and static_clear.occupied(*candidate))):
                    continue
                parents[candidate] = current
                depths[candidate] = depths[current]+1
                queue.append(candidate)
        if exit_cell is None:
            return planning
        cell = exit_cell
        while cell is not None:
            cells[cell[0]][cell[1]] = 0
            cell = parents[cell]
        return planning

    def active_world_points(self, time_s: float) -> list[tuple[float, float]]:
        """Confirmed, non-expired LiDAR obstacle *surfaces* in world meters.

        Read-only snapshot for the mapping popup. Coordinates come only from
        the robot's trusted localization and the T7 observation grid. Neither
        planning clearance nor Supervisor truth is added to these points.
        """
        self._expire(float(time_s))
        if self._observation_grid is None:
            return []
        return [self._observation_grid.cell_to_world(row, col)
                for row, col in sorted(self._active)]

    def pending_world_points(self, time_s: float) -> list[tuple[float, float]]:
        """Early candidate hits for *display only*; not trusted for planning.

        A cell is shown after the first discrepant LiDAR observation, while
        only fully confirmed cells can enter the A* occupancy overlay.
        """
        if self._observation_grid is None:
            return []
        now = float(time_s)
        return [self._observation_grid.cell_to_world(row, col)
                for (row, col), pending in sorted(self._pending.items())
                if (row, col) not in self._active
                and now - pending.last_seen_s <= self.ttl_s]

    def active_count(self, time_s: float) -> int:
        """Return the number of active confirmed temporary cells."""
        self._expire(float(time_s))
        return len(self._active)


__all__ = ["TemporaryObstacleLayer"]


class PersistentObstacleLayer(TemporaryObstacleLayer):
    """Evidence-cleared occupancy for the T11 known-map extension.

    In contrast to the short-lived T7 layer, confirmed cells remain occupied
    until subsequent LiDAR rays pass beyond them on three separate scans.
    Cells hidden from view remain occupied; we cannot infer they moved.
    The detector still excludes geometry already in the known static map.
    """

    def _expire(self, time_s: float) -> bool:
        # Retain confirmed cells in occupancy_mapping mode. Pending votes
        # still age out in observe(); only positive clear evidence removes
        # occupied cells and advances the planner version.
        return False
