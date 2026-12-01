"""Webots Display visualization for map, path, scan, and pose."""

from __future__ import annotations

from math import cos, sin, pi, hypot


class DisplayVisualizer:
    def __init__(self, display, occupancy_grid) -> None:
        self.display = display
        self.grid = occupancy_grid
        self.width = display.getWidth()
        self.height = display.getHeight()
        self.scale = min(self.width / self.grid.width, self.height / self.grid.height)
        self.map_width = int(self.grid.width * self.scale)
        self.map_height = int(self.grid.height * self.scale)
        self.offset_x = (self.width - self.map_width) // 2
        self.offset_y = (self.height - self.map_height) // 2
        # A single display now contains both navigation and localization.
        # Reserve the top strip for labels instead of drawing over the map.
        self.header_height = min(102, max(64, self.height // 4))
        self.scale = min(self.width / self.grid.width,
                         (self.height - self.header_height) / self.grid.height)
        self.map_width = int(self.grid.width * self.scale)
        self.map_height = int(self.grid.height * self.scale)
        self.offset_x = (self.width - self.map_width) // 2
        self.offset_y = self.header_height + (self.height - self.header_height - self.map_height) // 2

    def world_to_pixel(self, x: float, y: float) -> tuple[int, int]:
        row, col = self.grid.world_to_cell(x, y)
        px = int(self.offset_x + (col + 0.5) * self.scale)
        py = int(self.offset_y + (row + 0.5) * self.scale)
        return px, py

    def _draw_heading_arrow(self, px: int, py: int, theta: float, length: int = 17) -> None:
        """Black shaft plus two arrowhead strokes, pointing along local +x."""
        tip_x = px + round(length * cos(theta))
        tip_y = py - round(length * sin(theta))
        head_size = 5
        wing_angle = 0.55
        self.display.setColor(0x000000)
        self.display.drawLine(px, py, tip_x, tip_y)
        for wing in (-wing_angle, wing_angle):
            angle = theta + pi + wing
            wing_x = tip_x + round(head_size * cos(angle))
            wing_y = tip_y - round(head_size * sin(angle))
            self.display.drawLine(tip_x, tip_y, wing_x, wing_y)

    def _draw_route_connector(self, start: tuple[int, int], end: tuple[int, int]) -> None:
        """Dashed current-pose-to-target indicator, NOT a newly planned path.

        Actual A* segments are rendered solid. The follower heads toward the
        active target between replans; that direct connector is only visual and
        need not itself be collision-free when avoidance is steering around a
        temporary obstacle.
        """
        distance = hypot(end[0] - start[0], end[1] - start[1])
        if distance < 2.0:
            return
        self.display.setColor(0x60A5FA)
        dash_length = 6.0
        spacing = 5.0
        pos = 0.0
        while pos < distance:
            stop = min(pos + dash_length, distance)
            a = pos / distance
            b = stop / distance
            self.display.drawLine(
                round(start[0] + a * (end[0] - start[0])),
                round(start[1] + a * (end[1] - start[1])),
                round(start[0] + b * (end[0] - start[0])),
                round(start[1] + b * (end[1] - start[1])),
            )
            pos += dash_length + spacing

    def draw(
        self,
        pose,
        scan_points_robot: list[tuple[float, float]],
        path: list[tuple[float, float]],
        goals: list[dict],
        active_waypoint: int,
        mode: str,
        controller_state: str,
        safety_state: str,
        *,
        route_version: int | None = None,
        planning_mode: str = "",
        route_active: bool = True,
        particles=None,
        hypotheses=None,
        localization_state: str = "TRACKING",
        confidence: float | None = None,
        cautious_navigation: bool = False,
    ) -> None:
        self.display.setColor(0xF8FAFC)
        self.display.fillRectangle(0, 0, self.width, self.height)
        cell_size = max(1, int(self.scale + 0.5))
        for row, values in enumerate(self.grid.cells):
            for col, value in enumerate(values):
                if value >= self.grid.occupied_value:
                    self.display.setColor(0x334155)
                    self.display.fillRectangle(
                        int(self.offset_x + col * self.scale),
                        int(self.offset_y + row * self.scale),
                        cell_size,
                        cell_size,
                    )

        # Keep the A* route itself unchanged. Only show the remaining points:
        # old legs are not a current route, and otherwise appear disconnected
        # from the moving robot. A dashed line links the current pose to the
        # *active follower target* (not an additional A* plan).
        next_index = max(0, min(active_waypoint, len(path)))
        remaining = path[next_index:] if route_active else []
        if remaining:
            self.display.setColor(0x2563EB)
            for first, second in zip(remaining, remaining[1:]):
                x1, y1 = self.world_to_pixel(*first)
                x2, y2 = self.world_to_pixel(*second)
                self.display.drawLine(x1, y1, x2, y2)
            self._draw_route_connector(
                self.world_to_pixel(pose.x, pose.y),
                self.world_to_pixel(*remaining[0]),
            )

        goal_colors = {"A": 0x1D4ED8, "B": 0x16A34A, "C": 0xEA580C, "HOME": 0x64748B}
        for goal in goals:
            px, py = self.world_to_pixel(*goal["position"])
            self.display.setColor(goal_colors.get(goal["name"], 0x7C3AED))
            self.display.fillOval(px - 5, py - 5, 10, 10)

        # Transform a decimated LiDAR scan from robot to map coordinates.
        self.display.setColor(0x06B6D4)
        c = cos(pose.theta)
        s = sin(pose.theta)
        for x_forward, y_left in scan_points_robot[::3]:
            world_x = pose.x + c * x_forward - s * y_left
            world_y = pose.y + s * x_forward + c * y_left
            px, py = self.world_to_pixel(world_x, world_y)
            if 0 <= px < self.width and 0 <= py < self.height:
                self.display.fillOval(px - 1, py - 1, 2, 2)

        # One combined display: orange MCL particles, then the red *selected*
        # navigation pose and its single heading arrow. Recovery hypotheses
        # are already represented by the particle distribution; do not add
        # duplicate black arrows or larger, distracting cluster markers.
        if mode == "mcl":
            self.display.setColor(0xF59E0B)
            all_particles = particles or ()
            # This is ONLY a visualization simplification. A confident,
            # verified TRACKING belief still retains all MCL particles for
            # uncertainty estimation, resampling, and kidnapped detection.
            # Keep all modes visible during ambiguous/cautious localization.
            stride = 1
            if (localization_state == "TRACKING" and confidence is not None
                    and confidence >= 0.95):
                stride = max(1, len(all_particles) // 60)
            for particle in all_particles[::stride]:
                p_x, p_y = self.world_to_pixel(particle.x, particle.y)
                if (0 <= p_x < self.width and
                        self.header_height <= p_y < self.height):
                    self.display.fillOval(p_x, p_y, 1, 1)

        px, py = self.world_to_pixel(pose.x, pose.y)
        self.display.setColor(0xDC2626)
        # A six-pixel marker is close to the e-puck footprint at this map
        # resolution, and no longer hides several nearby LiDAR returns.
        self.display.fillOval(px - 3, py - 3, 6, 6)
        self._draw_heading_arrow(px, py, pose.theta, length=12)

        self.display.setColor(0x0F172A)
        self.display.setFont("Arial", 14, True)
        if planning_mode == "astar" and route_version is not None:
            self.display.drawText(f"mode: {mode} | A* route v{route_version}", 8, 8)
        else:
            self.display.drawText(f"mode: {mode}", 8, 8)
        if route_active and path:
            self.display.drawText(f"route target: {next_index + 1}/{len(path)}", 8, 26)
        elif path:
            self.display.drawText("route: paused (localization)", 8, 26)
        else:
            self.display.drawText("route: none", 8, 26)
        self.display.drawText(f"control: {controller_state}", 8, 44)
        self.display.drawText(f"safety: {safety_state}", 8, 62)
        if mode == "slam":
            # Unlike MCL, scan-matching SLAM has no particle cloud.
            self.display.drawText("SLAM: scan matching; particles n/a", 8, 80)
        if mode == "mcl":
            label = "CAUTIOUS (unconfirmed)" if cautious_navigation else localization_state
            conf = "?" if confidence is None else f"{confidence:.2f}"
            self.display.drawText(
                f"MCL: {label} conf={conf} particles={len(particles or ())}", 8, 80
            )


class MCLDebugVisualizer(DisplayVisualizer):
    """Separate Webots display for localization diagnostics.

    The display accepts optional particle/state data and is intentionally
    separate from the student route display.  It has no effect on robot
    control.
    """

    def __init__(self, display, occupancy_grid) -> None:
        super().__init__(display, occupancy_grid)
        self.header_height = 130
        self.scale = min(
            self.width / self.grid.width,
            (self.height - self.header_height) / self.grid.height,
        )
        self.map_width = int(self.grid.width * self.scale)
        self.map_height = int(self.grid.height * self.scale)
        self.offset_x = (self.width - self.map_width) // 2
        self.offset_y = self.header_height + (self.height - self.header_height - self.map_height) // 2

    def _draw_map(self) -> None:
        cell_size = max(1, int(self.scale + 0.5))
        for row, values in enumerate(self.grid.cells):
            for col, value in enumerate(values):
                if value >= self.grid.occupied_value:
                    self.display.setColor(0x334155)
                    self.display.fillRectangle(
                        int(self.offset_x + col * self.scale),
                        int(self.offset_y + row * self.scale),
                        cell_size,
                        cell_size,
                    )

    def draw(
        self,
        pose,
        odometry_pose=None,
        particles=None,
        state: str = "MCL_PENDING",
        confidence: float | None = None,
        diagnostics: dict | None = None,
        hypotheses=None,
    ) -> None:
        """Draw localization state without exposing it to navigation."""
        particles = particles or []
        diagnostics = diagnostics or {}
        hypotheses = hypotheses or []
        # Show the full particle cloud.  The filter uses 300 particles by
        # default, which is small enough for this diagnostic display and makes
        # multimodal recovery easier to interpret visually.
        display_particles = particles

        self.display.setColor(0xF8FAFC)
        self.display.fillRectangle(0, 0, self.width, self.height)
        self._draw_map()

        if odometry_pose is not None:
            odom_x, odom_y = self.world_to_pixel(odometry_pose.x, odometry_pose.y)
            self.display.setColor(0x7C3AED)
            self.display.fillOval(odom_x - 3, odom_y - 3, 6, 6)

        pose_x, pose_y = self.world_to_pixel(pose.x, pose.y)
        # A single red MCL pose is meaningful only after the filter has reached
        # TRACKING.  During LOST/LOCALIZING recovery, the amber hypotheses and
        # particle clusters are the belief; drawing one arbitrary best mode in
        # red made multimodal recovery look falsely certain.
        if state == "TRACKING":
            self.display.setColor(0xDC2626)
            self.display.fillOval(pose_x - 3, pose_y - 3, 6, 6)

        # Draw particles over the markers so a concentrated cloud remains
        # visible. Higher weight particles are brighter.
        maximum_weight = max(
            (particle.weight for particle in display_particles),
            default=0.0,
        )
        for particle in display_particles:
            relative_weight = (
                particle.weight / maximum_weight if maximum_weight > 0.0 else 0.0
            )
            red = int(80 + 175 * relative_weight)
            green = int(35 + 100 * relative_weight)
            self.display.setColor((red << 16) | (green << 8))
            px, py = self.world_to_pixel(particle.x, particle.y)
            if 0 <= px < self.width and self.header_height <= py < self.height:
                self.display.fillOval(px - 1, py - 1, 2, 2)

        # Draw scan-match alternatives after the particles so they remain
        # visible even when a particle cloud is concentrated on one mode.
        # Very weak alternatives remain in the localizer/debug log but are
        # omitted from this compact view once their posterior probability is
        # below 3 percent.
        visible_hypotheses = [
            item for item in hypotheses if item[0] >= 0.03
        ]
        for rank, (score, hypothesis) in enumerate(visible_hypotheses):
            hypothesis_x, hypothesis_y = self.world_to_pixel(
                hypothesis.x,
                hypothesis.y,
            )
            color = 0xF59E0B if rank == 0 else 0xFB923C
            size = 6 if rank == 0 else (5 if score >= 0.10 else 4)
            half_size = size // 2
            self.display.setColor(color)
            self.display.fillOval(
                hypothesis_x - half_size,
                hypothesis_y - half_size,
                size,
                size,
            )
            self.display.drawLine(
                hypothesis_x - half_size - 2,
                hypothesis_y,
                hypothesis_x + half_size + 2,
                hypothesis_y,
            )
            self.display.drawLine(
                hypothesis_x,
                hypothesis_y - half_size - 2,
                hypothesis_x,
                hypothesis_y + half_size + 2,
            )

        # Magenta X markers show rejected *proposals* for this update only.
        # They are never retained as particles or recovery hypotheses.
        for rejected_x, rejected_y in diagnostics.get("wall_rejected_positions", ()):
            px, py = self.world_to_pixel(rejected_x, rejected_y)
            if 0 <= px < self.width and self.header_height <= py < self.height:
                self.display.setColor(0xBE185D)
                self.display.drawLine(px - 4, py - 4, px + 4, py + 4)
                self.display.drawLine(px - 4, py + 4, px + 4, py - 4)

        # Crosshairs keep both estimates identifiable even when particles
        # overlap them.
        if odometry_pose is not None:
            self.display.setColor(0x7C3AED)
            self.display.drawLine(odom_x - 4, odom_y, odom_x + 4, odom_y)
            self.display.drawLine(odom_x, odom_y - 4, odom_x, odom_y + 4)
        if state == "TRACKING":
            self.display.setColor(0xDC2626)
            self.display.drawLine(pose_x - 4, pose_y, pose_x + 4, pose_y)
            self.display.drawLine(pose_x, pose_y - 4, pose_x, pose_y + 4)

        # Arrows are rendered last, on top of particles/crosshairs. Each
        # hypothesis has its own theta; they need not point in the same direction.
        if odometry_pose is not None:
            self._draw_heading_arrow(odom_x, odom_y, odometry_pose.theta, length=12)
        if state == "TRACKING":
            self._draw_heading_arrow(pose_x, pose_y, pose.theta, length=12)
        for _, hypothesis in visible_hypotheses:
            hypothesis_x, hypothesis_y = self.world_to_pixel(hypothesis.x, hypothesis.y)
            self._draw_heading_arrow(hypothesis_x, hypothesis_y, hypothesis.theta, length=11)

        self.display.setColor(0x0F172A)
        self.display.setFont("Arial", 14, True)
        confidence_text = "pending" if confidence is None else f"{confidence:.2f}"
        ess_text = diagnostics.get("ess", "pending")
        spread_text = diagnostics.get("position_spread_m", "pending")
        score_text = diagnostics.get("measurement_score", "pending")
        self.display.drawText(
            "MCL: red=pose, purple=odom, amber=alts; arrows=heading",
            8,
            8,
        )
        if diagnostics.get("cautious_navigation_active", False):
            self.display.drawText("state: LOCALIZING / CAUTIOUS (unconfirmed)", 8, 26)
        else:
            self.display.drawText(f"state: {state}", 8, 26)
        self.display.drawText(f"confidence: {confidence_text}", 8, 44)
        particle_text = f"particles: {len(particles)}"
        self.display.drawText(
            f"{particle_text}  ESS: {ess_text}",
            8,
            62,
        )
        self.display.drawText(
            f"spread: {spread_text}  score: {score_text}",
            8,
            80,
        )
        recovery_active = "yes" if diagnostics.get("recovery_active", False) else "no"
        recovery_count = diagnostics.get("recovery_count", 0)
        self.display.drawText(
            f"recovery: {recovery_active} count: {recovery_count} "
            f"wall rejects: {diagnostics.get('wall_rejected_total', 0)}",
            8,
            98,
        )
        translation = diagnostics.get("recovery_translation_m", 0.0)
        observations = diagnostics.get("recovery_observation_count", 0)
        ambiguous = "yes" if diagnostics.get("recovery_ambiguous", False) else "no"
        top_probability = hypotheses[0][0] if hypotheses else 0.0
        second_probability = hypotheses[1][0] if len(hypotheses) > 1 else 0.0
        strong_modes = sum(probability >= 0.10 for probability, _ in hypotheses)
        evidence_ready = diagnostics.get("recovery_evidence_ready", False)
        phase = (
            "cautious" if diagnostics.get("cautious_navigation_active", False)
            else "ambiguous" if diagnostics.get("recovery_ambiguous", False)
            else "compare" if evidence_ready else "collect"
        ) if diagnostics.get("recovery_active", False) else "inactive"
        self.display.drawText(
            f"alts:{len(hypotheses)} strong:{strong_modes} "
            f"p1:{top_probability:.2f} p2:{second_probability:.2f} "
            f"move:{translation:.2f}m/{observations} {phase}",
            8,
            116,
        )
