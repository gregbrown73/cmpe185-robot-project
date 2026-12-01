"""Monte Carlo localization for the CMPE 185 delivery robot."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, exp, hypot, isfinite, log, pi, sin, sqrt
from random import Random

from odometry import Pose2D, wrap_angle


@dataclass
class Particle:
    x: float
    y: float
    theta: float
    weight: float


@dataclass
class RecoveryHypothesis:
    pose: Pose2D
    log_weight: float
    measurement_score: float
    score_sum: float = 0.0
    score_count: int = 0

    def mean_measurement_score(self) -> float:
        if self.score_count > 0:
            return self.score_sum / self.score_count
        return self.measurement_score


def select_localization_pose(odometry_pose, localizer, localization_mode: str):
    """Return the pose used by navigation without changing baseline behavior."""
    if localization_mode == "mcl":
        return localizer.get_estimate()
    if localization_mode in {"odometry", "odometry_baseline"}:
        return odometry_pose
    raise ValueError(
        "localization.mode must be 'odometry_baseline', 'odometry', or 'mcl'"
    )


class StudentLocalizer:
    """Particle-filter localization with LiDAR/map weighting and global recovery.

    Recovery uses a small set of scan-match hypotheses only while the normal
    particle belief is lost or globally uncertain.  Multi-view LiDAR evidence
    updates those hypotheses, and the 300-particle cloud is rebuilt from their
    posterior so the MCL visualization reflects which modes are actually
    gaining or losing probability.
    """

    TRACKING_POSITION_SPREAD_M = 0.20
    TRACKING_HEADING_SPREAD_RAD = 0.30
    LOST_POSITION_SPREAD_M = 0.75
    LOST_HEADING_QUALITY_SCALE_RAD = 0.80

    RECOVERY_EVIDENCE_TRANSLATION_M = 0.035
    # Keep the existing nominal/uncertain-start acceptance behavior. After a
    # *kidnapping*, however, one early cluster can win on a small corridor
    # alias despite a high LiDAR score. Do not irrevocably collapse modes until
    # the robot has gathered observations across a meaningful translation.
    # Cautious low-speed A* remains available before confirmed TRACKING.
    RECOVERY_RESOLVE_TRANSLATION_M = 0.18
    RECOVERY_RESOLVE_OBSERVATIONS = 3
    # Global (unknown) starts need multi-view spatial evidence before TRACKING.
    GLOBAL_START_RESOLVE_TRANSLATION_M = 0.65
    GLOBAL_START_RESOLVE_OBSERVATIONS = 15
    KIDNAPPED_RESOLVE_TRANSLATION_M = 0.65
    KIDNAPPED_RESOLVE_OBSERVATIONS = 15
    # Do not let the normal 0.05 competing-mode score margin strand a robot
    # forever after a kidnapping when many meters / many independent views
    # have overwhelmingly selected one mode.  This is deliberately much more
    # mature than the ordinary kidnapped gate and therefore cannot recreate
    # the historical six-view false-convergence failure.
    KIDNAPPED_MATURE_RESOLVE_TRANSLATION_M = 3.0
    KIDNAPPED_MATURE_RESOLVE_OBSERVATIONS = 80
    KIDNAPPED_MATURE_TOP_PROBABILITY = 0.995
    KIDNAPPED_MATURE_MAX_SECOND_PROBABILITY = 0.005
    KIDNAPPED_MATURE_MIN_MEAN_SCORE_MARGIN = 0.035
    KIDNAPPED_MATURE_MIN_MEAN_SCORE = 0.90
    # Late recovery rescue for the case where the robot has genuinely reached
    # an asymmetric region and one hypothesis remains overwhelmingly dominant,
    # but long corridor/wall views keep the average score margin below the
    # historical 0.035 mature gate. results(20261201-084959) kidnapped seed 3
    # was already back to ~5-8 cm pose error after ~3.9 m / 109 translated views
    # and multiple crate observations, yet remained LOCALIZING until the motion
    # budget exhausted because the mean-score margin stabilized near 0.007.
    # This gate is deliberately late and requires repeated distinctive static
    # observations, so the earlier 180-degree mirrored corridor hypothesis (zero
    # distinctive observations) still cannot be promoted.
    KIDNAPPED_DISTINCTIVE_MATURE_TRANSLATION_M = 3.0
    KIDNAPPED_DISTINCTIVE_MATURE_OBSERVATIONS = 80
    KIDNAPPED_DISTINCTIVE_MATURE_MIN_MEAN_SCORE = 0.80
    KIDNAPPED_DISTINCTIVE_MATURE_TOP_PROBABILITY = 0.999
    KIDNAPPED_DISTINCTIVE_MATURE_MAX_SECOND_PROBABILITY = 0.001
    KIDNAPPED_DISTINCTIVE_MATURE_MIN_MEAN_SCORE_MARGIN = 0.005
    KIDNAPPED_DISTINCTIVE_MATURE_MIN_DISTINCTIVE_OBSERVATIONS = 3
    # Intermediate kidnapped recovery gate. results(10) showed a physically
    # recovered pose at ~0.438 m / 12 translated observations, with a 0.937
    # mean static-map scan score, +0.0278 competitor margin and 99.992% of the
    # posterior on one mode.  Waiting for 0.50 m / 15 views stranded the robot
    # beside a wall where information-seeking could mostly rotate in place.
    # Allow that very strong evidence to resume navigation earlier, while
    # tightening posterior/scan-quality requirements so the historical
    # ~0.22 m / 6-view corridor alias still cannot pass this shortcut.
    KIDNAPPED_STRONG_RESOLVE_TRANSLATION_M = 0.40
    KIDNAPPED_STRONG_RESOLVE_OBSERVATIONS = 12
    KIDNAPPED_STRONG_TOP_PROBABILITY = 0.999
    KIDNAPPED_STRONG_MAX_SECOND_PROBABILITY = 0.001
    KIDNAPPED_STRONG_MIN_MEAN_SCORE_MARGIN = 0.025
    KIDNAPPED_STRONG_MIN_MEAN_SCORE = 0.92
    # The fast kidnapped shortcut is only safe after a genuinely asymmetric
    # static feature has been observed. Long walls/corridors in this building
    # admit strong 180-degree aliases; the small isolated static components
    # (wooden crates in the supplied map) break that symmetry. Identify those
    # components generically from occupancy connectivity rather than hardcoding
    # their coordinates. This gate is used ONLY by the early kidnapped shortcut;
    # ordinary/mature recovery remains available without seeing a crate.
    KIDNAPPED_STRONG_MIN_DISTINCTIVE_OBSERVATIONS = 1
    DISTINCTIVE_STATIC_MIN_COMPONENT_CELLS = 4
    DISTINCTIVE_STATIC_MAX_COMPONENT_CELLS = 25
    DISTINCTIVE_STATIC_MIN_HITS_PER_VIEW = 2
    DISTINCTIVE_STATIC_NEIGHBOR_CELLS = 1
    RECOVERY_RESOLVE_TOP_PROBABILITY = 0.80
    RECOVERY_RESOLVE_MAX_SECOND_PROBABILITY = 0.20
    RECOVERY_RESOLVE_MIN_MEAN_SCORE_MARGIN = 0.05
    # An uncertain/global start can remain in provisional recovery forever in
    # the nearly symmetric building even after one mode has accumulated
    # essentially all posterior mass.  The strict 0.05 *mean* score margin is
    # still useful early on (and remains mandatory for kidnapped recovery),
    # but it should not veto hundreds of translated observations forever.
    # Permit a second, much more mature GLOBAL-START-only confirmation path.
    # These numbers are intentionally above the cautious-navigation entry
    # requirements: this is full TRACKING promotion, not an early shortcut.
    GLOBAL_START_MATURE_RESOLVE_TRANSLATION_M = 2.0
    GLOBAL_START_MATURE_RESOLVE_OBSERVATIONS = 60
    GLOBAL_START_MATURE_TOP_PROBABILITY = 0.995
    GLOBAL_START_MATURE_MAX_SECOND_PROBABILITY = 0.005
    GLOBAL_START_MATURE_MIN_MEAN_SCORE_MARGIN = 0.020
    GLOBAL_START_MATURE_MIN_MEAN_SCORE = 0.70

    # Once a pose has already passed the full recovery confirmation gate, a
    # movable obstacle should be treated as a minority LiDAR outlier rather
    # than as evidence that the static-map pose is wrong.  Keep the best 75%
    # of endpoint-consistent beams for normal TRACKING updates.  This mask is
    # NEVER used during the initial global scan search or while competing
    # recovery modes are unresolved, so map symmetry still has to be resolved
    # using the complete scan evidence.
    TRACKING_ROBUST_SCAN_KEEP_FRACTION = 0.75
    TRACKING_ROBUST_SCAN_MIN_BEAMS = 16
    TRACKING_DYNAMIC_POINT_MASK_RADIUS_M = 0.12
    TRACKING_DYNAMIC_STATIC_DISTANCE_M = 0.12
    RECOVERY_AMBIGUOUS_TRANSLATION_M = 0.35
    RECOVERY_AMBIGUOUS_OBSERVATIONS = 10
    RECOVERY_AMBIGUOUS_MIN_STRONG_MASS = 0.80
    RECOVERY_AMBIGUOUS_STRONG_RATIO = 0.60
    RECOVERY_WEAK_MODE_PROBABILITY = 0.005
    RECOVERY_WEAK_MODE_MIN_OBSERVATIONS = 10
    RECOVERY_EFFECTIVE_BEAMS_PER_VIEW = 8.0
    SCAN_MATCH_HEADING_COUNT = 16
    SCAN_MATCH_REFINE_COUNT = 64
    SCAN_MATCH_MAX_CANDIDATES = 12
    # A kidnapped belief may incorrectly lose the true map mode. Revisit the
    # entire map a bounded number of times after enough *new* translated views.
    # Never treat the resulting candidate as uniquely localized by itself.
    RECOVERY_REFRESH_MIN_TRANSLATION_M = 0.80
    RECOVERY_REFRESH_MIN_OBSERVATIONS = 18
    RECOVERY_REFRESH_MAX_EVENTS = 2
    RECOVERY_REFRESH_MAX_NEW_MODES = 4
    # Do not throw away the entire global-start belief when a sub-cell
    # encoder increment grazes a discretized wall boundary. The real e-puck
    # can be slightly closer to a wall than the map's cell-centre footprint
    # model permits. This is NOT permission to pass through an occupied cell:
    # the old modes remain at their last valid locations and the budget is
    # bounded by the accumulated unmodelled translation.
    RECOVERY_BOUNDARY_HOLD_MAX_STEP_M = 0.02
    RECOVERY_BOUNDARY_HOLD_TOTAL_M = 0.08
    # The same cell-boundary artifact can occur after localization is already
    # confirmed: all tightly clustered TRACKING particles can be rejected by
    # a millimetre-scale encoder step even though their previous poses are map
    # valid.  Hold the last valid cloud for only a small accumulated distance
    # instead of triggering an unrelated global search.  This does not mask a
    # kidnapping because a teleport does not move the odometry particles into
    # a wall; scan disagreement still drives the normal loss detector.
    TRACKING_BOUNDARY_HOLD_MAX_STEP_M = 0.02
    TRACKING_BOUNDARY_HOLD_TOTAL_M = 0.08

    # Normal TRACKING can accumulate a small encoder/yaw bias even when the
    # particle position is correct.  A 0.02 rad heading error moves a 2 m
    # LiDAR endpoint by ~4 cm, which is very visible on the student display.
    # Correct only this small residual yaw: never x/y, never during recovery,
    # and never while a confirmed dynamic obstacle is contaminating the static
    # map scan.
    TRACKING_HEADING_REFINE_PERIOD_UPDATES = 8
    TRACKING_HEADING_REFINE_OFFSETS_RAD = (-0.03, -0.015, 0.0, 0.015, 0.03)
    TRACKING_HEADING_REFINE_MAX_STEP_RAD = 0.015
    TRACKING_HEADING_REFINE_MIN_IMPROVEMENT = 0.005
    TRACKING_HEADING_REFINE_MIN_BASE_SCORE = 0.55
    TRACKING_HEADING_REFINE_MIN_CONFIDENCE = 0.75
    TRACKING_HEADING_REFINE_MAX_POSITION_SPREAD_M = 0.08
    TRACKING_HEADING_REFINE_MAX_HEADING_SPREAD_RAD = 0.12

    def __init__(
        self,
        initial_pose: tuple[float, float, float],
        particle_count: int = 300,
        initial_position_std_m: float = 0.45,
        initial_heading_std_rad: float = 0.50,
        inflation_radius_m: float | None = None,
        robot_radius_m: float = 0.037,
        motion_distance_noise_fraction: float = 0.05,
        motion_heading_noise_fraction: float = 0.05,
        ess_resample_fraction: float = 0.50,
        lost_measurement_threshold: float = 0.45,
        recovery_measurement_threshold: float = 0.70,
        lost_measurement_updates: int = 3,
        recovery_reinjection_fraction: float = 0.25,
        maximum_lidar_beams: int = 60,
        measurement_sigma_m: float = 0.12,
        measurement_outlier_weight: float = 0.05,
        lidar_min_range_m: float = 0.05,
        lidar_max_range_m: float = 4.0,
        random_seed: int = 185,
        recovery_global_refresh_enabled: bool = True,
        recovery_local_scan_alignment_enabled: bool = True,
        tracking_heading_refinement_enabled: bool = False,
        dynamic_obstacle_severe_mismatch_threshold: float = 0.50,
    ) -> None:
        if particle_count <= 0:
            raise ValueError("particle_count must be positive")
        if initial_position_std_m < 0.0 or initial_heading_std_rad < 0.0:
            raise ValueError("initialization standard deviations must be non-negative")
        if inflation_radius_m is not None and inflation_radius_m < 0.0:
            raise ValueError("inflation_radius_m must be non-negative")
        if robot_radius_m <= 0.0:
            raise ValueError("robot_radius_m must be positive")
        if motion_distance_noise_fraction < 0.0 or motion_heading_noise_fraction < 0.0:
            raise ValueError("motion noise fractions must be non-negative")
        if not 0.0 < ess_resample_fraction <= 1.0:
            raise ValueError("ess_resample_fraction must be in (0, 1]")
        if not 0.0 <= lost_measurement_threshold <= 1.0:
            raise ValueError("lost_measurement_threshold must be in [0, 1]")
        if not 0.0 <= recovery_measurement_threshold <= 1.0:
            raise ValueError("recovery_measurement_threshold must be in [0, 1]")
        if lost_measurement_updates <= 0:
            raise ValueError("lost_measurement_updates must be positive")
        if not 0.0 <= recovery_reinjection_fraction <= 1.0:
            raise ValueError("recovery_reinjection_fraction must be in [0, 1]")
        if maximum_lidar_beams <= 0:
            raise ValueError("maximum_lidar_beams must be positive")
        if measurement_sigma_m <= 0.0:
            raise ValueError("measurement_sigma_m must be positive")
        if not 0.0 < measurement_outlier_weight < 1.0:
            raise ValueError("measurement_outlier_weight must be in (0, 1)")
        if lidar_min_range_m < 0.0 or lidar_max_range_m <= lidar_min_range_m:
            raise ValueError("LiDAR range limits are invalid")
        if not 0.0 <= dynamic_obstacle_severe_mismatch_threshold <= 1.0:
            raise ValueError("dynamic_obstacle_severe_mismatch_threshold must be in [0, 1]")

        self.initial_pose = initial_pose
        self.particle_count = particle_count
        self.initial_position_std_m = initial_position_std_m
        self.initial_heading_std_rad = initial_heading_std_rad
        self.inflation_radius_m = inflation_radius_m
        self.robot_radius_m = float(robot_radius_m)
        self.recovery_global_refresh_enabled = bool(recovery_global_refresh_enabled)
        self.recovery_local_scan_alignment_enabled = bool(recovery_local_scan_alignment_enabled)
        self.tracking_heading_refinement_enabled = bool(tracking_heading_refinement_enabled)
        self.dynamic_obstacle_severe_mismatch_threshold = float(
            dynamic_obstacle_severe_mismatch_threshold
        )
        self._raw_grid = None
        self._wall_rejected_total = 0
        self._wall_rejected_particles_step = 0
        self._wall_rejected_modes_step = 0
        self._wall_rejected_recent = []
        self._update_index = 0
        self.motion_distance_noise_fraction = motion_distance_noise_fraction
        self.motion_heading_noise_fraction = motion_heading_noise_fraction
        self.ess_resample_fraction = ess_resample_fraction
        self.lost_measurement_threshold = lost_measurement_threshold
        self.recovery_measurement_threshold = recovery_measurement_threshold
        self.lost_measurement_updates = lost_measurement_updates
        self.recovery_reinjection_fraction = recovery_reinjection_fraction
        self.maximum_lidar_beams = maximum_lidar_beams
        self.measurement_sigma_m = measurement_sigma_m
        self.measurement_outlier_weight = measurement_outlier_weight
        self.lidar_min_range_m = lidar_min_range_m
        self.lidar_max_range_m = lidar_max_range_m

        self.random = Random(random_seed)
        self.particles: list[Particle] = []
        self._distance_field_grid = None
        self._distance_field: list[list[float]] | None = None
        self._distinctive_static_grid = None
        self._distinctive_static_cells: set[tuple[int, int]] = set()

        self._particle_estimate = Pose2D(*initial_pose)
        self._state = "LOCALIZING"
        self._confidence = 0.0
        self._ess = 0.0
        self._position_spread_m = 0.0
        self._heading_spread_rad = 0.0
        self._measurement_score = 0.0
        self._just_recovered = False

        self._recovery_count = 0
        self._recovery_hypotheses: list[RecoveryHypothesis] = []
        self._reset_runtime_state(global_pending=False)

    def _reset_runtime_state(self, *, global_pending: bool) -> None:
        """Reset transient localization/recovery state without changing particles."""
        self._just_recovered = False
        self._bad_measurement_count = 0
        self._recovery_active = False
        self._recovery_started_from_loss = False
        self._initialization_mode = "nominal"  # also safe for pre-initialize diagnostics
        self._recovery_ambiguous = False
        self._global_initialization_pending = global_pending
        self._recovery_finishing = False
        self._recovery_translation_m = 0.0
        self._recovery_translation_since_evidence_m = 0.0
        self._recovery_observation_count = 0
        self._recovery_distinctive_observation_count = 0
        self._recovery_distinctive_total_hits = 0
        self._recovery_distinctive_last_hits = 0
        self._recovery_scan_alignment_count = 0
        self._tracking_robust_scan_input_beams = 0
        self._tracking_robust_scan_used_beams = 0
        self._recovery_boundary_hold_distance_m = 0.0
        self._tracking_boundary_hold_distance_m = 0.0
        self._tracking_boundary_hold_count = 0
        self._tracking_robust_scan_active = False
        self._tracking_heading_refinement_count = 0
        self._tracking_heading_refinement_total_rad = 0.0
        self._tracking_heading_refinement_last_rad = 0.0
        self._tracking_heading_refinement_last_improvement = 0.0
        self._recovery_refresh_count = 0
        self._recovery_refresh_new_modes = 0
        self._recovery_last_refresh_translation_m = 0.0
        self._recovery_last_refresh_observations = 0
        self._good_tracking_updates = 0
        self._low_confidence_updates = 0

    def _reset_tracking_counters(self) -> None:
        self._good_tracking_updates = 0
        self._low_confidence_updates = 0

    # ------------------------------------------------------------------
    # Initialization and map helpers
    # ------------------------------------------------------------------

    def _free_space_grid(self, occupancy_grid):
        if self.inflation_radius_m is None:
            self.inflation_radius_m = float(
                getattr(occupancy_grid, "inflation_radius_m", 0.0)
            )
        if self.inflation_radius_m < 0.0:
            raise ValueError("occupancy-grid inflation radius must be non-negative")
        free_grid = occupancy_grid.inflated(self.inflation_radius_m)
        free_cells = [
            (row, col)
            for row in range(free_grid.height)
            for col in range(free_grid.width)
            if not free_grid.occupied(row, col)
            and occupancy_grid.footprint_clear(
                *free_grid.cell_to_world(row, col), self.robot_radius_m
            )
        ]
        if not free_cells:
            raise ValueError("occupancy grid has no valid free cells")
        return free_grid, free_cells

    def _random_free_pose(self, free_grid, free_cells) -> Particle:
        row, col = self.random.choice(free_cells)
        x, y = free_grid.cell_to_world(row, col)
        return Particle(x, y, self.random.uniform(-pi, pi), 0.0)

    def _nominal_particle(self, free_grid, free_cells) -> Particle:
        for _ in range(100):
            x = self.random.gauss(self.initial_pose[0], self.initial_position_std_m)
            y = self.random.gauss(self.initial_pose[1], self.initial_position_std_m)
            theta = wrap_angle(
                self.random.gauss(self.initial_pose[2], self.initial_heading_std_rad)
            )
            if (not free_grid.world_occupied(x, y)
                    and self._raw_grid.footprint_clear(x, y, self.robot_radius_m)):
                return Particle(x, y, theta, 0.0)
        return self._random_free_pose(free_grid, free_cells)

    def initialize(self, occupancy_grid, initialization_mode: str = "nominal") -> None:
        if initialization_mode not in {"nominal", "global_free_space"}:
            raise ValueError(
                "initialization_mode must be 'nominal' or 'global_free_space'"
            )

        self._initialization_mode = initialization_mode
        self._raw_grid = occupancy_grid
        self._wall_rejected_total = 0
        self._wall_rejected_particles_step = 0
        self._wall_rejected_modes_step = 0
        self._wall_rejected_recent = []
        self._update_index = 0
        free_grid, free_cells = self._free_space_grid(occupancy_grid)
        if initialization_mode == "nominal":
            samples = [
                self._nominal_particle(free_grid, free_cells)
                for _ in range(self.particle_count)
            ]
        else:
            samples = [
                self._random_free_pose(free_grid, free_cells)
                for _ in range(self.particle_count)
            ]

        weight = 1.0 / self.particle_count
        self.particles = [
            Particle(sample.x, sample.y, wrap_angle(sample.theta), weight)
            for sample in samples
        ]
        self._state = "LOCALIZING"
        self._confidence = 0.0
        self._measurement_score = 0.0
        self._recovery_count = 0
        self._recovery_hypotheses = []
        self._reset_runtime_state(
            global_pending=initialization_mode == "global_free_space"
        )
        # The transient reset must not erase the actual initialization prior.
        # Keep the recorded global-start flag authoritative for recovery gates.
        self._initialization_mode = initialization_mode
        self._refresh_diagnostics(advance_state=False)
        self._particle_estimate = self._weighted_pose(self.particles)

    def _build_distance_field(self, occupancy_grid) -> list[list[float]]:
        occupied_cells = [
            (row, col)
            for row in range(occupancy_grid.height)
            for col in range(occupancy_grid.width)
            if occupancy_grid.occupied(row, col)
        ]
        if not occupied_cells:
            return [
                [float("inf") for _ in range(occupancy_grid.width)]
                for _ in range(occupancy_grid.height)
            ]
        resolution = occupancy_grid.resolution
        return [
            [
                min(
                    hypot(row - obstacle_row, col - obstacle_col) * resolution
                    for obstacle_row, obstacle_col in occupied_cells
                )
                for col in range(occupancy_grid.width)
            ]
            for row in range(occupancy_grid.height)
        ]

    def _ensure_distance_field(self, occupancy_grid) -> None:
        if self._distance_field_grid is not occupancy_grid:
            self._distance_field_grid = occupancy_grid
            self._distance_field = self._build_distance_field(occupancy_grid)

    def _distance_to_obstacle(self, occupancy_grid, x: float, y: float) -> float:
        row, col = occupancy_grid.world_to_cell(x, y)
        if not occupancy_grid.in_bounds(row, col):
            # An endpoint outside the map is not a valid obstacle hit.  Returning
            # zero here would incorrectly give it the maximum likelihood.
            return float("inf")
        assert self._distance_field is not None
        return self._distance_field[row][col]

    def _ensure_distinctive_static_cells(self, occupancy_grid) -> None:
        """Cache small isolated occupied components that break map symmetry.

        The assignment-provided static map contains its walls as one connected
        occupied component and the wooden crates as small disconnected
        components. Detecting components by topology keeps this generic and
        avoids hard-coded crate coordinates or any Supervisor information.
        """
        if self._distinctive_static_grid is occupancy_grid:
            return
        self._distinctive_static_grid = occupancy_grid
        self._distinctive_static_cells = set()
        if occupancy_grid is None:
            return

        seen: set[tuple[int, int]] = set()
        for row in range(occupancy_grid.height):
            for col in range(occupancy_grid.width):
                cell = (row, col)
                if cell in seen or not occupancy_grid.occupied(row, col):
                    continue
                stack = [cell]
                seen.add(cell)
                component: list[tuple[int, int]] = []
                touches_boundary = False
                while stack:
                    current_row, current_col = stack.pop()
                    component.append((current_row, current_col))
                    if (current_row in (0, occupancy_grid.height - 1)
                            or current_col in (0, occupancy_grid.width - 1)):
                        touches_boundary = True
                    for drow, dcol in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        neighbor = (current_row + drow, current_col + dcol)
                        nr, nc = neighbor
                        if (neighbor in seen
                                or not occupancy_grid.in_bounds(nr, nc)
                                or not occupancy_grid.occupied(nr, nc)):
                            continue
                        seen.add(neighbor)
                        stack.append(neighbor)

                if (not touches_boundary
                        and self.DISTINCTIVE_STATIC_MIN_COMPONENT_CELLS
                            <= len(component)
                            <= self.DISTINCTIVE_STATIC_MAX_COMPONENT_CELLS):
                    self._distinctive_static_cells.update(component)

    def _count_distinctive_static_hits(
        self, pose: Pose2D, scan_points_robot, occupancy_grid
    ) -> int:
        """Count LiDAR endpoints that agree with an isolated static feature.

        A candidate endpoint may land within one grid cell of the component to
        tolerate the 10-cm occupancy discretization. The measured free ray must
        also stay clear until shortly before the endpoint, preventing a distant
        wall return from being credited as a crate hit through another wall.
        """
        self._ensure_distinctive_static_cells(occupancy_grid)
        if not self._distinctive_static_cells or not scan_points_robot:
            return 0

        c, s = cos(pose.theta), sin(pose.theta)
        ray_step = min(0.075, 0.75 * occupancy_grid.resolution)
        endpoint_margin = max(0.14, 1.4 * occupancy_grid.resolution)
        hits = 0
        for forward, left in scan_points_robot:
            observed_distance = hypot(forward, left)
            if observed_distance <= endpoint_margin:
                continue
            world_x = pose.x + c * forward - s * left
            world_y = pose.y + s * forward + c * left
            row, col = occupancy_grid.world_to_cell(world_x, world_y)
            near_distinctive = any(
                (row + drow, col + dcol) in self._distinctive_static_cells
                for drow in range(-self.DISTINCTIVE_STATIC_NEIGHBOR_CELLS,
                                  self.DISTINCTIVE_STATIC_NEIGHBOR_CELLS + 1)
                for dcol in range(-self.DISTINCTIVE_STATIC_NEIGHBOR_CELLS,
                                  self.DISTINCTIVE_STATIC_NEIGHBOR_CELLS + 1)
            )
            if not near_distinctive:
                continue

            direction_x = (c * forward - s * left) / observed_distance
            direction_y = (s * forward + c * left) / observed_distance
            distance = 0.20
            blocked_early = False
            while distance < observed_distance - endpoint_margin:
                sample_row, sample_col = occupancy_grid.world_to_cell(
                    pose.x + distance * direction_x,
                    pose.y + distance * direction_y,
                )
                if occupancy_grid.occupied(sample_row, sample_col):
                    blocked_early = True
                    break
                distance += ray_step
            if not blocked_early:
                hits += 1
        return hits

    # ------------------------------------------------------------------
    # LiDAR likelihood and particle-filter update
    # ------------------------------------------------------------------

    def _select_scan_points(self, scan_points_robot) -> list[tuple[float, float]]:
        valid_points = []
        for x_forward, y_left in scan_points_robot:
            if not isfinite(x_forward) or not isfinite(y_left):
                continue
            range_m = hypot(x_forward, y_left)
            if range_m < self.lidar_min_range_m:
                continue
            if range_m >= 0.99 * self.lidar_max_range_m:
                continue
            valid_points.append((x_forward, y_left))

        if len(valid_points) <= self.maximum_lidar_beams:
            return valid_points
        if self.maximum_lidar_beams == 1:
            return [valid_points[len(valid_points) // 2]]

        last = len(valid_points) - 1
        return [
            valid_points[round(index * last / (self.maximum_lidar_beams - 1))]
            for index in range(self.maximum_lidar_beams)
        ]

    def _endpoint_likelihood(self, distance_to_obstacle: float) -> float:
        gaussian = exp(-0.5 * (distance_to_obstacle / self.measurement_sigma_m) ** 2)
        return self.measurement_outlier_weight + (
            1.0 - self.measurement_outlier_weight
        ) * gaussian

    def _particle_measurement(self, particle, scan_points_robot, occupancy_grid):
        if not scan_points_robot or not occupancy_grid.footprint_clear(
            particle.x, particle.y, self.robot_radius_m
        ):
            floor = self.measurement_outlier_weight
            return floor, len(scan_points_robot) * log(floor)

        c = cos(particle.theta)
        s = sin(particle.theta)
        total_score = 0.0
        total_log_likelihood = 0.0
        for x_forward, y_left in scan_points_robot:
            world_x = particle.x + c * x_forward - s * y_left
            world_y = particle.y + s * x_forward + c * y_left
            distance = self._distance_to_obstacle(occupancy_grid, world_x, world_y)
            likelihood = self._endpoint_likelihood(distance)
            total_score += likelihood
            total_log_likelihood += log(max(likelihood, 1.0e-12))
        return total_score / len(scan_points_robot), total_log_likelihood

    def _particle_measurement_score(
        self, particle, scan_points_robot, occupancy_grid
    ) -> float:
        """Compatibility helper used by tests and recovery scan matching."""
        return self._particle_measurement(
            particle, scan_points_robot, occupancy_grid
        )[0]

    def _robust_tracking_scan(
        self, pose, scan_points_robot, occupancy_grid,
        dynamic_points_world=None,
    ):
        """Mask only beams that agree with confirmed unexpected geometry.

        Earlier revisions dropped the worst 25 percent of a TRACKING scan
        whenever *any* temporary obstacle existed.  That could let a slightly
        drifting pose cherry-pick the beams that happened to agree with the
        static map, creating a feedback loop near the red blocker.

        The temporary-obstacle layer already stores the world locations of
        LiDAR surfaces that were independently confirmed as absent from the
        static map.  Use those points directly: a beam is eligible for masking
        only when its endpoint lands near one of those confirmed points *and*
        remains clearly away from known static occupancy.  At most the same
        25 percent cap is removed, so widespread disagreement (for example a
        kidnapping) still reaches the normal MCL loss detector.
        """
        self._tracking_robust_scan_input_beams = len(scan_points_robot)
        self._tracking_robust_scan_used_beams = len(scan_points_robot)
        points = list(dynamic_points_world or ())
        if (
            occupancy_grid is None
            or pose is None
            or not points
            or len(scan_points_robot) < self.TRACKING_ROBUST_SCAN_MIN_BEAMS
            or not occupancy_grid.footprint_clear(
                pose.x, pose.y, self.robot_radius_m
            )
        ):
            return scan_points_robot

        c = cos(pose.theta)
        s = sin(pose.theta)
        eligible = []
        for index, (x_forward, y_left) in enumerate(scan_points_robot):
            world_x = pose.x + c * x_forward - s * y_left
            world_y = pose.y + s * x_forward + c * y_left
            # Never hide a beam that already agrees with known static
            # geometry.  This is the important anti-feedback guard.
            static_distance = self._distance_to_obstacle(
                occupancy_grid, world_x, world_y
            )
            if static_distance <= self.TRACKING_DYNAMIC_STATIC_DISTANCE_M:
                continue
            nearest_dynamic = min(
                hypot(world_x - px, world_y - py) for px, py in points
            )
            if nearest_dynamic <= self.TRACKING_DYNAMIC_POINT_MASK_RADIUS_M:
                eligible.append((nearest_dynamic, index))

        maximum_drop = min(
            len(scan_points_robot) - self.TRACKING_ROBUST_SCAN_MIN_BEAMS,
            int(round(
                (1.0 - self.TRACKING_ROBUST_SCAN_KEEP_FRACTION)
                * len(scan_points_robot)
            )),
        )
        if maximum_drop <= 0 or not eligible:
            return scan_points_robot
        drop_indices = {
            index for _, index in sorted(eligible)[:maximum_drop]
        }
        filtered = [
            point for index, point in enumerate(scan_points_robot)
            if index not in drop_indices
        ]
        self._tracking_robust_scan_used_beams = len(filtered)
        return filtered

    def _maybe_refine_tracking_heading(
        self, selected_scan, occupancy_grid, *, dynamic_obstacle_active: bool
    ) -> float:
        """Apply a tiny static-map yaw correction to an already trusted cloud.

        This is intentionally much narrower than recovery scan alignment: it
        leaves x/y untouched, searches only +/-0.03 rad, and applies at most
        0.015 rad per event.  It is disabled whenever a confirmed dynamic
        obstacle can contaminate the static-map LiDAR score.
        """
        self._tracking_heading_refinement_last_rad = 0.0
        self._tracking_heading_refinement_last_improvement = 0.0
        if (
            not self.tracking_heading_refinement_enabled
            or self._recovery_active
            or self._state != "TRACKING"
            or dynamic_obstacle_active
            or occupancy_grid is None
            or len(selected_scan) < self.TRACKING_ROBUST_SCAN_MIN_BEAMS
            or self._update_index % self.TRACKING_HEADING_REFINE_PERIOD_UPDATES != 0
            or self._confidence < self.TRACKING_HEADING_REFINE_MIN_CONFIDENCE
            or self._position_spread_m > self.TRACKING_HEADING_REFINE_MAX_POSITION_SPREAD_M
            or self._heading_spread_rad > self.TRACKING_HEADING_REFINE_MAX_HEADING_SPREAD_RAD
        ):
            return 0.0

        reference = self._weighted_pose(self.particles)
        scored = []
        for offset in self.TRACKING_HEADING_REFINE_OFFSETS_RAD:
            candidate = Particle(
                reference.x, reference.y, wrap_angle(reference.theta + offset), 1.0
            )
            score = self._particle_measurement_score(
                candidate, selected_scan, occupancy_grid
            )
            scored.append((score, offset))

        base_score = next(score for score, offset in scored if offset == 0.0)
        best_score, best_offset = max(scored, key=lambda item: item[0])
        improvement = best_score - base_score
        self._tracking_heading_refinement_last_improvement = improvement
        if (
            best_offset == 0.0
            or base_score < self.TRACKING_HEADING_REFINE_MIN_BASE_SCORE
            or improvement < self.TRACKING_HEADING_REFINE_MIN_IMPROVEMENT
        ):
            return 0.0

        # Damped application avoids chasing one quantized map cell. Repeated
        # independent scans can finish a real correction over subsequent cycles.
        correction = max(
            -self.TRACKING_HEADING_REFINE_MAX_STEP_RAD,
            min(
                self.TRACKING_HEADING_REFINE_MAX_STEP_RAD,
                0.5 * best_offset,
            ),
        )
        if abs(correction) < 1.0e-9:
            return 0.0
        for particle in self.particles:
            particle.theta = wrap_angle(particle.theta + correction)
        self._tracking_heading_refinement_count += 1
        self._tracking_heading_refinement_total_rad += correction
        self._tracking_heading_refinement_last_rad = correction
        return correction

    def _recovery_measurement(self, particle, scan_points_robot, occupancy_grid):
        """Score observed hits AND free space for global pose hypotheses.

        Endpoint-only likelihood is unable to reject an incorrect mirror pose
        that predicts an extra crate *before* the observed LiDAR endpoint.
        Real hits are measured in the robot FLU frame; checking the free ray
        against the supplied occupancy map is ordinary LiDAR map matching,
        not Supervisor-based localization or a map-specific waypoint rule.

        Keep this more expensive ray test on the limited global hypotheses,
        rather than adding it to every normal MCL particle at every step.
        """
        score, log_likelihood = self._particle_measurement(
            particle, scan_points_robot, occupancy_grid
        )
        if occupancy_grid is None or not scan_points_robot:
            return score, log_likelihood
        if not occupancy_grid.footprint_clear(
            particle.x, particle.y, self.robot_radius_m
        ):
            return score, log_likelihood

        ray_step = min(0.075, 0.75 * occupancy_grid.resolution)
        # Ignore the final ~2 cells near a measured hit to tolerate map
        # discretization, LiDAR range noise and small sensor offsets.
        endpoint_margin = max(0.22, 2.2 * occupancy_grid.resolution)
        contradictory_rays = 0
        c = cos(particle.theta)
        s = sin(particle.theta)
        for forward, left in scan_points_robot:
            observed_distance = hypot(forward, left)
            free_length = observed_distance - endpoint_margin
            if free_length <= 0.25:
                continue
            world_dx = (c * forward - s * left) / observed_distance
            world_dy = (s * forward + c * left) / observed_distance
            distance = 0.20
            while distance < free_length:
                if occupancy_grid.world_occupied(
                    particle.x + distance * world_dx,
                    particle.y + distance * world_dy,
                ):
                    contradictory_rays += 1
                    break
                distance += ray_step

        if contradictory_rays:
            # Outlier-tolerant evidence: unknown movable blockers can create
            # *shorter* returns, but cannot explain rays passing through a
            # static crate/wall predicted by an incorrect global pose.
            penalty = 0.15
            fraction = contradictory_rays / len(scan_points_robot)
            score *= 1.0 - (1.0 - penalty) * fraction
            log_likelihood += contradictory_rays * log(penalty)
        return score, log_likelihood

    def _robust_recovery_alignment_score(self, pose, scan_points, occupancy_grid):
        """Map agreement robust to a minority of unexpected obstacle returns.

        Keep the best 70% of endpoint likelihoods. A temporary box can cause
        shorter-than-map returns, but should not drag a sound wall alignment
        away. This is an *alignment score*, not global pose confidence.
        """
        if not occupancy_grid.footprint_clear(
            pose.x, pose.y, self.robot_radius_m
        ):
            return 0.0
        c, si = cos(pose.theta), sin(pose.theta)
        scores = []
        for forward, left in scan_points:
            wx = pose.x + c * forward - si * left
            wy = pose.y + si * forward + c * left
            scores.append(self._endpoint_likelihood(
                self._distance_to_obstacle(occupancy_grid, wx, wy)))
        if len(scores) < 16:
            return 0.0
        scores.sort(reverse=True)
        keep = max(12, int(0.70 * len(scores)))
        return sum(scores[:keep]) / keep

    def _refine_dominant_recovery_pose(self, selected_scan, occupancy_grid):
        """Correct *small* odometry drift using local LiDAR-wall alignment.

        Unlike the earlier recovery mode, which propagated candidate poses
        solely by encoder delta after global initialization, this allows a
        bounded local correction from real wall returns. It does not invent
        candidates, resolve symmetric aliases, or change TRACKING criteria.

        Do not run during initial global search: wait for a strongly dominant
        pose supported by many independent translated views. Only search a
        2.5 cm / 0.05 rad neighborhood, at most every third evidence view.
        """
        if (not self.recovery_local_scan_alignment_enabled
                or len(selected_scan) < 16
                or self._recovery_observation_count < 18
                or self._recovery_observation_count % 3 != 0
                or not self._recovery_hypotheses):
            return False
        probs = self._recovery_probabilities()
        if not probs or probs[0] < 0.97 or (
            len(probs) > 1 and probs[1] > 0.03
        ):
            return False
        winner = self._recovery_hypotheses[0]
        prior = winner.pose
        baseline = self._robust_recovery_alignment_score(
            prior, selected_scan, occupancy_grid)
        if baseline < 0.55:
            # Not enough consistent static returns to trust a local match.
            return False
        best = prior
        best_adjusted = baseline
        best_raw = baseline
        for dx in (-0.025, 0.0, 0.025):
            for dy in (-0.025, 0.0, 0.025):
                for dtheta in (-0.05, 0.0, 0.05):
                    if dx == 0.0 and dy == 0.0 and dtheta == 0.0:
                        continue
                    candidate = Pose2D(
                        prior.x + dx, prior.y + dy,
                        wrap_angle(prior.theta + dtheta))
                    if not occupancy_grid.footprint_clear(
                        candidate.x, candidate.y, self.robot_radius_m
                    ):
                        continue
                    if (dx or dy) and not occupancy_grid.footprint_path_clear(
                        prior.x, prior.y, candidate.x, candidate.y,
                        self.robot_radius_m,
                    ):
                        continue
                    raw = self._robust_recovery_alignment_score(
                        candidate, selected_scan, occupancy_grid)
                    # Resist drifting toward a single nearby wall on otherwise
                    # ambiguous scans. A meaningful improvement must pay for
                    # each small departure from the encoder prediction.
                    penalty = 0.012 * (
                        abs(dx) / 0.025 + abs(dy) / 0.025
                        + abs(dtheta) / 0.05)
                    adjusted = raw - penalty
                    if adjusted > best_adjusted:
                        best_adjusted = adjusted
                        best_raw = raw
                        best = candidate
        if best is prior or best_raw - baseline < 0.025 or best_adjusted - baseline < 0.015:
            return False
        winner.pose = best
        self._recovery_scan_alignment_count += 1
        return True

    def _apply_measurement_update(self, selected_scan, occupancy_grid) -> None:
        scores = []
        log_likelihoods = []
        prior_weights = [max(particle.weight, 1.0e-300) for particle in self.particles]
        prior_total = sum(prior_weights)

        for particle in self.particles:
            score, log_likelihood = self._particle_measurement(
                particle, selected_scan, occupancy_grid
            )
            scores.append(score)
            log_likelihoods.append(log_likelihood)

        self._measurement_score = sum(
            prior * score for prior, score in zip(prior_weights, scores)
        ) / prior_total

        # A simple mean likelihood is useful as a diagnostic, but using that
        # mean directly as the particle weight throws away most of the evidence
        # in a multi-beam scan.  Combine beam likelihoods in log space.  Temper
        # the product to roughly 20 independent beams so an unexpected obstacle
        # does not make one scan excessively sharp.
        likelihood_scale = min(1.0, 20.0 / len(selected_scan))
        log_weights = [
            log(prior) + likelihood_scale * measurement_log
            for prior, measurement_log in zip(prior_weights, log_likelihoods)
        ]
        maximum_log_weight = max(log_weights)
        for particle, log_weight in zip(self.particles, log_weights):
            particle.weight = exp(log_weight - maximum_log_weight)
        self._normalize_weights()

    def _normalize_weights(self) -> None:
        if not self.particles:
            return
        total = sum(particle.weight for particle in self.particles)
        if not isfinite(total) or total <= 1.0e-300:
            equal_weight = 1.0 / len(self.particles)
            for particle in self.particles:
                particle.weight = equal_weight
            return
        for particle in self.particles:
            particle.weight /= total

    def _effective_sample_size(self) -> float:
        self._normalize_weights()
        denominator = sum(particle.weight * particle.weight for particle in self.particles)
        return 0.0 if denominator <= 0.0 else 1.0 / denominator

    def _systematic_resample(self) -> None:
        if not self.particles:
            return
        self._normalize_weights()
        cumulative = []
        running = 0.0
        for particle in self.particles:
            running += particle.weight
            cumulative.append(running)

        spacing = 1.0 / len(self.particles)
        sample = self.random.uniform(0.0, spacing)
        source_index = 0
        resampled = []
        for _ in self.particles:
            while source_index < len(cumulative) - 1 and sample > cumulative[source_index]:
                source_index += 1
            source = self.particles[source_index]
            resampled.append(Particle(source.x, source.y, source.theta, spacing))
            sample += spacing
        self.particles = resampled

    def _propagate_particle(self, particle, delta_motion) -> Particle:
        delta_distance, delta_heading = delta_motion
        distance_std = abs(delta_distance) * self.motion_distance_noise_fraction
        heading_std = abs(delta_heading) * self.motion_heading_noise_fraction
        noisy_distance = delta_distance + self.random.gauss(0.0, distance_std)
        noisy_heading = delta_heading + self.random.gauss(0.0, heading_std)
        midpoint_heading = particle.theta + 0.5 * noisy_heading
        return Particle(
            particle.x + noisy_distance * cos(midpoint_heading),
            particle.y + noisy_distance * sin(midpoint_heading),
            wrap_angle(particle.theta + noisy_heading),
            particle.weight,
        )

    def _record_rejected_position(self, x: float, y: float) -> None:
        """Display attempted invalid poses briefly without keeping them as belief."""
        self._wall_rejected_recent.append((x, y, self._update_index + 8))
        self._wall_rejected_recent = self._wall_rejected_recent[-20:]

    def _propagate_valid_particles(self, delta_motion, occupancy_grid) -> int:
        """Reject wall-crossing particle motion without creating invalid poses.

        Rejected trajectories remain at their last valid position with zero
        posterior weight, allowing valid particles to dominate. When *all*
        hypotheses are blocked, a confirmed TRACKING cloud gets one bounded
        grid-boundary hold before the caller restarts global localization.
        """
        free_grid = free_cells = None
        original_particles = [
            Particle(p.x, p.y, p.theta, p.weight) for p in self.particles
        ]
        accepted = []
        valid_count = 0
        for particle in self.particles:
            if not occupancy_grid.footprint_clear(
                particle.x, particle.y, self.robot_radius_m
            ):
                if free_cells is None:
                    free_grid, free_cells = self._free_space_grid(occupancy_grid)
                replacement = self._random_free_pose(free_grid, free_cells)
                accepted.append(Particle(replacement.x, replacement.y,
                                         replacement.theta, 0.0))
                self._wall_rejected_particles_step += 1
                self._record_rejected_position(particle.x, particle.y)
                continue

            proposal = self._propagate_particle(particle, delta_motion)
            if occupancy_grid.footprint_path_clear(
                particle.x, particle.y, proposal.x, proposal.y, self.robot_radius_m
            ):
                accepted.append(proposal)
                valid_count += 1
            else:
                accepted.append(Particle(particle.x, particle.y,
                                         particle.theta, 0.0))
                self._wall_rejected_particles_step += 1
                self._record_rejected_position(proposal.x, proposal.y)
        self.particles = accepted
        self._wall_rejected_total += self._wall_rejected_particles_step

        # Saved nominal seeds 1/4 showed all 200 tightly clustered, accurate
        # particles rejected in one tiny step near a discretized wall edge.
        # Recovery hypotheses already have the same bounded protection. Apply
        # it to established TRACKING only, keeping the previous valid cloud
        # rather than manufacturing a map-wide localization loss.
        delta_distance = abs(float(delta_motion[0]))
        can_hold_boundary = (
            valid_count == 0
            and self._state == "TRACKING"
            and delta_distance <= self.TRACKING_BOUNDARY_HOLD_MAX_STEP_M
            and self._tracking_boundary_hold_distance_m + delta_distance
                <= self.TRACKING_BOUNDARY_HOLD_TOTAL_M
            and original_particles
            and all(occupancy_grid.footprint_clear(
                p.x, p.y, self.robot_radius_m
            ) for p in original_particles)
        )
        if can_hold_boundary:
            self.particles = original_particles
            self._tracking_boundary_hold_distance_m += delta_distance
            self._tracking_boundary_hold_count += 1
            return len(original_particles)

        if valid_count > 0:
            self._tracking_boundary_hold_distance_m = 0.0
        return valid_count

    # ------------------------------------------------------------------
    # Kidnapped-robot recovery
    # ------------------------------------------------------------------

    def _scan_match_candidates(
        self,
        occupancy_grid,
        free_grid,
        free_cells,
        scan_points_robot,
        maximum_candidates: int | None = None,
    ) -> list[tuple[float, Particle]]:
        """Return several distinct map-wide LiDAR pose proposals.

        This is used only to initialize global/losing recovery modes.  Later
        translated observations update those modes and rebuild the ordinary
        particle representation from their posterior probabilities.
        """
        if not scan_points_robot:
            return []

        if len(scan_points_robot) > 24:
            last = len(scan_points_robot) - 1
            coarse_scan = [
                scan_points_robot[round(index * last / 23)]
                for index in range(24)
            ]
        else:
            coarse_scan = scan_points_robot

        # Recovery must not permanently lose the true pose because the coarse
        # proposal grid skipped its cell.  The map is only 60 x 80, so checking
        # every valid free cell is still inexpensive enough for the occasional
        # global-recovery event and is much more reliable than striding through
        # the free-cell list.
        maximum_candidates = maximum_candidates or self.SCAN_MATCH_MAX_CANDIDATES
        heading_count = self.SCAN_MATCH_HEADING_COUNT
        coarse = []
        for row, col in free_cells:
            x, y = free_grid.cell_to_world(row, col)
            for heading_index in range(heading_count):
                theta = -pi + 2.0 * pi * heading_index / heading_count
                particle = Particle(x, y, theta, 0.0)
                score = self._particle_measurement_score(
                    particle, coarse_scan, occupancy_grid
                )
                coarse.append((score, particle))

        coarse.sort(key=lambda item: item[0], reverse=True)
        half_cell = 0.5 * occupancy_grid.resolution
        heading_step = pi / 16.0
        refined = []
        for _, source in coarse[: self.SCAN_MATCH_REFINE_COUNT]:
            for dx in (-half_cell, 0.0, half_cell):
                for dy in (-half_cell, 0.0, half_cell):
                    for dtheta in (-heading_step, 0.0, heading_step):
                        particle = Particle(
                            source.x + dx,
                            source.y + dy,
                            wrap_angle(source.theta + dtheta),
                            0.0,
                        )
                        if (free_grid.world_occupied(particle.x, particle.y)
                                or not occupancy_grid.footprint_clear(
                                    particle.x, particle.y, self.robot_radius_m)):
                            continue
                        score = self._particle_measurement_score(
                            particle, scan_points_robot, occupancy_grid
                        )
                        refined.append((score, particle))

        ranked = sorted(refined or coarse, key=lambda item: item[0], reverse=True)
        # Keep geographically distinct candidates before applying the more
        # expensive free-ray check. Otherwise endpoint ties can promote a
        # mirror pose that predicts a visible but unobserved wooden crate.
        shortlist: list[tuple[float, Particle]] = []
        for score, particle in ranked:
            if all(
                hypot(particle.x - other.x, particle.y - other.y) >= 0.40
                or abs(wrap_angle(particle.theta - other.theta)) >= 0.40
                for _, other in shortlist
            ):
                shortlist.append((score, particle))
                if len(shortlist) >= 3 * maximum_candidates:
                    break
        rescored = []
        # Resolve the coarse grid/heading quantization *before* comparing
        # hypotheses. Otherwise a genuine pose can lose simply because the
        # candidate heading lies ~0.1 rad between sampling bins.
        for _, source in shortlist:
            best_endpoint_score = -1.0
            best_particle = source
            for dx in (-half_cell, 0.0, half_cell):
                for dy in (-half_cell, 0.0, half_cell):
                    for dtheta in (-pi / 32.0, 0.0, pi / 32.0):
                        proposal = Particle(
                            source.x + dx,
                            source.y + dy,
                            wrap_angle(source.theta + dtheta),
                            0.0,
                        )
                        if not occupancy_grid.footprint_clear(
                            proposal.x, proposal.y, self.robot_radius_m
                        ):
                            continue
                        endpoint_score = self._particle_measurement_score(
                            proposal, scan_points_robot, occupancy_grid
                        )
                        if endpoint_score > best_endpoint_score:
                            best_endpoint_score = endpoint_score
                            best_particle = proposal
            score, _ = self._recovery_measurement(
                best_particle, scan_points_robot, occupancy_grid
            )
            rescored.append((score, best_particle))
        rescored.sort(key=lambda item: item[0], reverse=True)
        return rescored[:maximum_candidates]

    def _sample_near_candidate(self, candidate, free_grid) -> Particle:
        position_std = max(0.04, 0.75 * free_grid.resolution)
        for _ in range(50):
            particle = Particle(
                candidate.x + self.random.gauss(0.0, position_std),
                candidate.y + self.random.gauss(0.0, position_std),
                wrap_angle(candidate.theta + self.random.gauss(0.0, 0.12)),
                0.0,
            )
            if (not free_grid.world_occupied(particle.x, particle.y)
                    and self._raw_grid.footprint_clear(
                        particle.x, particle.y, self.robot_radius_m)):
                return particle
        # The mode must already be a valid collision-free pose. Do not
        # manufacture a particle inside a wall if jitter sampling fails.
        if self._raw_grid.footprint_clear(candidate.x, candidate.y, self.robot_radius_m):
            return Particle(candidate.x, candidate.y, candidate.theta, 0.0)
        free_grid, free_cells = self._free_space_grid(self._raw_grid)
        return self._random_free_pose(free_grid, free_cells)

    @staticmethod
    def _allocate_counts(probabilities: list[float], total: int) -> list[int]:
        """Allocate ``total`` samples proportionally without losing particles."""
        if not probabilities or total <= 0:
            return [0 for _ in probabilities]
        raw = [probability * total for probability in probabilities]
        counts = [int(value) for value in raw]
        remainder = total - sum(counts)
        order = sorted(
            range(len(raw)),
            key=lambda index: raw[index] - counts[index],
            reverse=True,
        )
        for index in order[:remainder]:
            counts[index] += 1
        return counts

    def _rebuild_recovery_particles(
        self,
        occupancy_grid,
        *,
        global_fraction: float = 0.0,
    ) -> None:
        """Rebuild the particle cloud from the recovery posterior.

        Broad random particles are useful only when a global search is first
        seeded.  After translated observations begin, particles are allocated
        directly from the hypothesis probabilities so weak modes visibly shrink
        instead of being kept alive artificially.
        """
        self._raw_grid = occupancy_grid
        free_grid, free_cells = self._free_space_grid(occupancy_grid)
        probabilities = self._recovery_probabilities()

        if not self._recovery_hypotheses or not probabilities:
            samples = [
                self._random_free_pose(free_grid, free_cells)
                for _ in range(self.particle_count)
            ]
        else:
            global_count = min(
                self.particle_count,
                max(0, round(global_fraction * self.particle_count)),
            )
            mode_count = self.particle_count - global_count
            counts = self._allocate_counts(probabilities, mode_count)
            samples = [
                self._random_free_pose(free_grid, free_cells)
                for _ in range(global_count)
            ]
            for count, hypothesis in zip(counts, self._recovery_hypotheses):
                candidate = Particle(
                    hypothesis.pose.x,
                    hypothesis.pose.y,
                    hypothesis.pose.theta,
                    0.0,
                )
                samples.extend(
                    self._sample_near_candidate(candidate, free_grid)
                    for _ in range(count)
                )

        equal_weight = 1.0 / self.particle_count
        self.particles = [
            Particle(sample.x, sample.y, wrap_angle(sample.theta), equal_weight)
            for sample in samples[: self.particle_count]
        ]

    def _start_global_search(
        self,
        occupancy_grid,
        selected_scan,
        *,
        started_from_loss: bool,
    ) -> None:
        """Seed several map-wide hypotheses from the current LiDAR scan.

        The same search is used for an uncertain start and for kidnapped-robot
        recovery.  The only difference is the public state while evidence is
        still incomplete: an uncertain start is LOCALIZING, while a confirmed
        kidnapped mismatch is LOST until one or more scan-consistent modes are
        established.
        """
        self._raw_grid = occupancy_grid
        free_grid, free_cells = self._free_space_grid(occupancy_grid)
        candidates = self._scan_match_candidates(
            occupancy_grid, free_grid, free_cells, selected_scan
        )

        if candidates:
            best_score = candidates[0][0]
            self._recovery_hypotheses = [
                RecoveryHypothesis(
                    Pose2D(particle.x, particle.y, particle.theta),
                    8.0 * (score - best_score),
                    score,
                    score_sum=score,
                    score_count=1,
                )
                for score, particle in candidates
            ]
        else:
            self._recovery_hypotheses = []

        self._rebuild_recovery_particles(
            occupancy_grid,
            global_fraction=self.recovery_reinjection_fraction,
        )
        self._bad_measurement_count = 0
        self._recovery_active = True
        self._recovery_started_from_loss = started_from_loss
        self._recovery_ambiguous = False
        self._global_initialization_pending = False
        self._recovery_finishing = False
        if started_from_loss:
            self._recovery_count += 1
        self._recovery_translation_m = 0.0
        self._recovery_translation_since_evidence_m = 0.0
        self._recovery_observation_count = 0
        self._recovery_distinctive_observation_count = 0
        self._recovery_distinctive_total_hits = 0
        self._recovery_distinctive_last_hits = 0
        self._recovery_boundary_hold_distance_m = 0.0
        self._tracking_boundary_hold_distance_m = 0.0
        self._tracking_boundary_hold_count = 0
        self._tracking_robust_scan_active = False
        self._tracking_heading_refinement_count = 0
        self._tracking_heading_refinement_total_rad = 0.0
        self._tracking_heading_refinement_last_rad = 0.0
        self._tracking_heading_refinement_last_improvement = 0.0
        self._recovery_refresh_count = 0
        self._recovery_refresh_new_modes = 0
        self._recovery_last_refresh_translation_m = 0.0
        self._recovery_last_refresh_observations = 0
        self._reset_tracking_counters()
        self._state = "LOST" if started_from_loss else "LOCALIZING"
        self._refresh_diagnostics(advance_state=False)
        self._particle_estimate = self._best_recovery_pose()

    @staticmethod
    def _propagate_pose(pose: Pose2D, delta_motion) -> Pose2D:
        delta_distance, delta_heading = delta_motion
        midpoint_heading = pose.theta + 0.5 * delta_heading
        return Pose2D(
            pose.x + delta_distance * cos(midpoint_heading),
            pose.y + delta_distance * sin(midpoint_heading),
            wrap_angle(pose.theta + delta_heading),
        )

    def _recovery_probabilities(self) -> list[float]:
        if not self._recovery_hypotheses:
            return []
        maximum = max(hypothesis.log_weight for hypothesis in self._recovery_hypotheses)
        unnormalized = [
            exp(hypothesis.log_weight - maximum)
            for hypothesis in self._recovery_hypotheses
        ]
        total = sum(unnormalized)
        return [weight / total for weight in unnormalized]

    def _best_recovery_pose(self) -> Pose2D:
        if not self._recovery_hypotheses:
            return self._weighted_pose(self.particles)
        best = max(self._recovery_hypotheses, key=lambda hypothesis: hypothesis.log_weight)
        return Pose2D(best.pose.x, best.pose.y, best.pose.theta)

    def _score_recovery_view(self, selected_scan, occupancy_grid) -> list[float]:
        """Accumulate one translated LiDAR view into recovery-mode weights."""
        likelihood_scale = min(
            1.0, self.RECOVERY_EFFECTIVE_BEAMS_PER_VIEW / len(selected_scan)
        )
        for hypothesis in self._recovery_hypotheses:
            score, log_likelihood = self._recovery_measurement(
                Particle(
                    hypothesis.pose.x,
                    hypothesis.pose.y,
                    hypothesis.pose.theta,
                    1.0,
                ),
                selected_scan,
                occupancy_grid,
            )
            hypothesis.measurement_score = score
            hypothesis.score_sum += score
            hypothesis.score_count += 1
            hypothesis.log_weight += likelihood_scale * log_likelihood

        self._recovery_hypotheses.sort(
            key=lambda hypothesis: hypothesis.log_weight,
            reverse=True,
        )
        return self._recovery_probabilities()

    def _prune_negligible_recovery_modes(
        self, probabilities: list[float]
    ) -> list[float]:
        """Drop only modes that are negligible after several independent views."""
        if (
            self._recovery_observation_count < self.RECOVERY_WEAK_MODE_MIN_OBSERVATIONS
            or len(probabilities) <= 2
        ):
            return probabilities

        best_mean_score = max(
            hypothesis.mean_measurement_score()
            for hypothesis in self._recovery_hypotheses
        )
        keep = [
            index
            for index, (probability, hypothesis) in enumerate(
                zip(probabilities, self._recovery_hypotheses)
            )
            if (
                probability >= self.RECOVERY_WEAK_MODE_PROBABILITY
                or hypothesis.mean_measurement_score()
                >= best_mean_score - self.RECOVERY_RESOLVE_MIN_MEAN_SCORE_MARGIN
            )
        ]
        if len(keep) < 2 or len(keep) == len(self._recovery_hypotheses):
            return probabilities

        self._recovery_hypotheses = [
            self._recovery_hypotheses[index] for index in keep
        ]
        return self._recovery_probabilities()

    def _classify_recovery(self, probabilities: list[float]) -> str:
        """Classify the current posterior as searching, resolved, or ambiguous."""
        if not probabilities or not self._recovery_hypotheses:
            return "searching"

        ranked = self._recovery_hypotheses
        top_probability = probabilities[0]
        second_probability = probabilities[1] if len(probabilities) > 1 else 0.0
        top_mean_score = ranked[0].mean_measurement_score()
        # Important: hypotheses are ordered by posterior mass, NOT by scan
        # agreement.  A plausible alias can have tiny posterior mass after
        # many mildly biased scans and still fit the LiDAR as well as the
        # winner.  Comparing only the runner-up probability can therefore
        # incorrectly declare TRACKING in an observationally symmetric map.
        best_competing_score = max(
            (mode.mean_measurement_score() for mode in ranked[1:]),
            default=0.0,
        )
        score_margin = top_mean_score - best_competing_score
        score_separates_modes = (
            len(ranked) == 1
            or score_margin >= self.RECOVERY_RESOLVE_MIN_MEAN_SCORE_MARGIN
        )
        # The gate is intentionally stricter only for loss-triggered recovery.
        # The false-TRACKING regression entered this block after 0.215 m and
        # 6 views, then threw away a correct, geographically distant mode.
        # Initial global localization has no trusted prior pose. Treat it
        # like kidnapped recovery for the minimum *evidence* requirement,
        # while still allowing unconfirmed cautious information gathering.
        global_uncertain = self._initialization_mode == "global_free_space"
        min_translation = (
            self.KIDNAPPED_RESOLVE_TRANSLATION_M
            if self._recovery_started_from_loss
            else (self.GLOBAL_START_RESOLVE_TRANSLATION_M
                  if global_uncertain else self.RECOVERY_RESOLVE_TRANSLATION_M)
        )
        min_views = (
            self.KIDNAPPED_RESOLVE_OBSERVATIONS
            if self._recovery_started_from_loss
            else (self.GLOBAL_START_RESOLVE_OBSERVATIONS
                  if global_uncertain else self.RECOVERY_RESOLVE_OBSERVATIONS)
        )
        # Saved uncertain-start seed 3/4 runs both produced the same pattern:
        # after 2+ m and ~60 translated views, the correct mode held >99.5%
        # posterior mass and a positive ~0.03 mean-score advantage, but the
        # strict 0.05 historical margin kept MCL in LOCALIZING indefinitely.
        # This exception is intentionally unavailable to loss/kidnap recovery.
        mature_global_resolution = (
            global_uncertain
            and not self._recovery_started_from_loss
            and self._recovery_translation_m
                >= self.GLOBAL_START_MATURE_RESOLVE_TRANSLATION_M
            and self._recovery_observation_count
                >= self.GLOBAL_START_MATURE_RESOLVE_OBSERVATIONS
            and top_mean_score >= self.GLOBAL_START_MATURE_MIN_MEAN_SCORE
            and top_probability >= self.GLOBAL_START_MATURE_TOP_PROBABILITY
            and second_probability
                <= self.GLOBAL_START_MATURE_MAX_SECOND_PROBABILITY
            and (
                len(ranked) == 1
                or score_margin
                    >= self.GLOBAL_START_MATURE_MIN_MEAN_SCORE_MARGIN
            )
        )
        mature_kidnapped_resolution = (
            self._recovery_started_from_loss
            and self._recovery_translation_m
                >= self.KIDNAPPED_MATURE_RESOLVE_TRANSLATION_M
            and self._recovery_observation_count
                >= self.KIDNAPPED_MATURE_RESOLVE_OBSERVATIONS
            and top_mean_score >= self.KIDNAPPED_MATURE_MIN_MEAN_SCORE
            and top_probability >= self.KIDNAPPED_MATURE_TOP_PROBABILITY
            and second_probability
                <= self.KIDNAPPED_MATURE_MAX_SECOND_PROBABILITY
            and (
                len(ranked) == 1
                or score_margin
                    >= self.KIDNAPPED_MATURE_MIN_MEAN_SCORE_MARGIN
            )
        )
        strong_kidnapped_resolution = (
            self._recovery_started_from_loss
            and self._recovery_translation_m
                >= self.KIDNAPPED_STRONG_RESOLVE_TRANSLATION_M
            and self._recovery_observation_count
                >= self.KIDNAPPED_STRONG_RESOLVE_OBSERVATIONS
            and top_mean_score >= self.KIDNAPPED_STRONG_MIN_MEAN_SCORE
            and top_probability >= self.KIDNAPPED_STRONG_TOP_PROBABILITY
            and second_probability
                <= self.KIDNAPPED_STRONG_MAX_SECOND_PROBABILITY
            and self._recovery_distinctive_observation_count
                >= self.KIDNAPPED_STRONG_MIN_DISTINCTIVE_OBSERVATIONS
            and (
                len(ranked) == 1
                or score_margin
                    >= self.KIDNAPPED_STRONG_MIN_MEAN_SCORE_MARGIN
            )
        )
        distinctive_mature_kidnapped_resolution = (
            self._recovery_started_from_loss
            and self._recovery_translation_m
                >= self.KIDNAPPED_DISTINCTIVE_MATURE_TRANSLATION_M
            and self._recovery_observation_count
                >= self.KIDNAPPED_DISTINCTIVE_MATURE_OBSERVATIONS
            and top_mean_score
                >= self.KIDNAPPED_DISTINCTIVE_MATURE_MIN_MEAN_SCORE
            and top_probability
                >= self.KIDNAPPED_DISTINCTIVE_MATURE_TOP_PROBABILITY
            and second_probability
                <= self.KIDNAPPED_DISTINCTIVE_MATURE_MAX_SECOND_PROBABILITY
            and self._recovery_distinctive_observation_count
                >= self.KIDNAPPED_DISTINCTIVE_MATURE_MIN_DISTINCTIVE_OBSERVATIONS
            and (
                len(ranked) == 1
                or score_margin
                    >= self.KIDNAPPED_DISTINCTIVE_MATURE_MIN_MEAN_SCORE_MARGIN
            )
        )
        standard_evidence_ready = (
            self._recovery_translation_m >= min_translation
            and self._recovery_observation_count >= min_views
        )
        resolved = (
            (standard_evidence_ready or strong_kidnapped_resolution)
            and top_mean_score >= self.recovery_measurement_threshold
            and top_probability >= self.RECOVERY_RESOLVE_TOP_PROBABILITY
            and second_probability <= self.RECOVERY_RESOLVE_MAX_SECOND_PROBABILITY
            and (score_separates_modes or mature_global_resolution
                 or mature_kidnapped_resolution or strong_kidnapped_resolution
                 or distinctive_mature_kidnapped_resolution)
        )
        if resolved:
            self._recovery_ambiguous = False
            return "resolved"

        strong_floor = self.RECOVERY_AMBIGUOUS_STRONG_RATIO * top_probability
        strong_mass = sum(
            probability for probability in probabilities if probability >= strong_floor
        )
        score_tied = (
            len(ranked) > 1
            and best_competing_score
            >= top_mean_score - self.RECOVERY_RESOLVE_MIN_MEAN_SCORE_MARGIN
        )
        probability_multimodal = (
            top_probability < 0.75
            and sum(
                probability >= strong_floor for probability in probabilities
            )
            >= 2
            and strong_mass >= self.RECOVERY_AMBIGUOUS_MIN_STRONG_MASS
        )
        multimodal = (
            self._recovery_translation_m >= self.RECOVERY_AMBIGUOUS_TRANSLATION_M
            and self._recovery_observation_count
            >= self.RECOVERY_AMBIGUOUS_OBSERVATIONS
            and top_mean_score >= self.recovery_measurement_threshold
            and (probability_multimodal or score_tied)
        )
        # A former ambiguity must not remain latched if later scans reveal
        # poor map agreement; that is an unresolved/lost belief, not a safe
        # multi-modal localization.  Re-evaluate on each independent view.
        self._recovery_ambiguous = bool(multimodal)
        return "ambiguous" if multimodal else "searching"

    def _maybe_refresh_global_modes(self, selected_scan, occupancy_grid) -> int:
        """Conservatively reintroduce scan-consistent globally searched modes.

        The original global scan match runs on the first LOST observation.
        Re-running it at most twice prevents irreversible exclusion of a real
        pose during long multi-modal exploration. Existing modes and their
        accumulated evidence are kept. New modes start at low posterior weight
        and must survive *future* translated LiDAR views. No ground truth,
        map-specific destination, or confidence-threshold shortcut is used.
        """
        if (not self.recovery_global_refresh_enabled
                or self._recovery_refresh_count >= self.RECOVERY_REFRESH_MAX_EVENTS
                or not self._recovery_hypotheses
                or len(self._recovery_hypotheses) >= self.SCAN_MATCH_MAX_CANDIDATES
                or self._recovery_translation_m - self._recovery_last_refresh_translation_m
                    < self.RECOVERY_REFRESH_MIN_TRANSLATION_M
                or self._recovery_observation_count - self._recovery_last_refresh_observations
                    < self.RECOVERY_REFRESH_MIN_OBSERVATIONS):
            return 0
        self._recovery_refresh_count += 1
        self._recovery_last_refresh_translation_m = self._recovery_translation_m
        self._recovery_last_refresh_observations = self._recovery_observation_count
        free_grid, free_cells = self._free_space_grid(occupancy_grid)
        candidates = self._scan_match_candidates(
            occupancy_grid, free_grid, free_cells, selected_scan
        )
        if not candidates:
            return 0
        best_score = candidates[0][0]
        best_existing_log_weight = max(
            mode.log_weight for mode in self._recovery_hypotheses
        )
        added = 0
        for score, candidate in candidates:
            if (added >= self.RECOVERY_REFRESH_MAX_NEW_MODES
                    or len(self._recovery_hypotheses) >= self.SCAN_MATCH_MAX_CANDIDATES):
                break
            if score < max(self.recovery_measurement_threshold, best_score - 0.04):
                continue
            if not occupancy_grid.footprint_clear(
                candidate.x, candidate.y, self.robot_radius_m
            ):
                continue
            if any(
                hypot(candidate.x - mode.pose.x, candidate.y - mode.pose.y) < 0.40
                and abs(wrap_angle(candidate.theta - mode.pose.theta)) < 0.40
                for mode in self._recovery_hypotheses
            ):
                continue
            self._recovery_hypotheses.append(RecoveryHypothesis(
                Pose2D(candidate.x, candidate.y, candidate.theta),
                best_existing_log_weight - 3.0,
                score,
                score_sum=score,
                score_count=1,
            ))
            added += 1
        self._recovery_refresh_new_modes += added
        if added:
            self._recovery_hypotheses.sort(
                key=lambda mode: mode.log_weight, reverse=True
            )
        return added

    def _update_recovery_hypotheses(
        self, delta_motion, selected_scan, occupancy_grid
    ) -> str:
        """Propagate recovery modes and add evidence after translated views."""
        delta_distance = abs(delta_motion[0])
        self._recovery_translation_m += delta_distance
        self._recovery_translation_since_evidence_m += delta_distance
        valid_modes = []
        for hypothesis in self._recovery_hypotheses:
            proposal = self._propagate_pose(hypothesis.pose, delta_motion)
            if occupancy_grid.footprint_path_clear(
                hypothesis.pose.x, hypothesis.pose.y,
                proposal.x, proposal.y, self.robot_radius_m,
            ):
                hypothesis.pose = proposal
                valid_modes.append(hypothesis)
            else:
                self._wall_rejected_modes_step += 1
                self._record_rejected_position(proposal.x, proposal.y)
        if self._wall_rejected_modes_step:
            self._wall_rejected_total += self._wall_rejected_modes_step
            # The seed-4 Webots trace at t=103.648 s lost *both* formerly
            # accurate mirrored hypotheses in one ~1 mm drive increment:
            # each path's swept footprint touched a 5/10 cm grid boundary.
            # Replacing them with an unrelated global hypothesis turned a
            # 4 cm pose error into ~3 m. For a tiny, bounded contact with the
            # discrete boundary, keep the last valid poses instead of falsely
            # interpreting this as kidnapping. No mode is moved into a wall.
            can_hold_boundary = (
                not valid_modes
                and abs(float(delta_motion[0])) <= self.RECOVERY_BOUNDARY_HOLD_MAX_STEP_M
                and self._recovery_boundary_hold_distance_m + abs(float(delta_motion[0]))
                    <= self.RECOVERY_BOUNDARY_HOLD_TOTAL_M
                and all(occupancy_grid.footprint_clear(
                    mode.pose.x, mode.pose.y, self.robot_radius_m
                ) for mode in self._recovery_hypotheses)
            )
            if can_hold_boundary:
                self._recovery_boundary_hold_distance_m += abs(float(delta_motion[0]))
                # Keep previous map-valid poses; continue collecting scan
                # evidence without silently transporting them through a wall.
            else:
                self._recovery_boundary_hold_distance_m = 0.0
                self._recovery_hypotheses = valid_modes
                # Elimination is real when motion is larger or prior poses
                # are already invalid; use the existing global search then.
                self._rebuild_recovery_particles(occupancy_grid)
        else:
            self._recovery_boundary_hold_distance_m = 0.0
        if not self._recovery_hypotheses:
            # All map-relative poses became physically impossible. Start a
            # new search from the current LiDAR scan; do not trust the old one.
            self._start_global_search(
                occupancy_grid, selected_scan, started_from_loss=True
            )
            return "searching"
        if not selected_scan:
            return "searching"
        if (
            self._recovery_translation_since_evidence_m
            < self.RECOVERY_EVIDENCE_TRANSLATION_M
        ):
            return "searching"

        self._recovery_translation_since_evidence_m = 0.0
        self._recovery_observation_count += 1
        self._refine_dominant_recovery_pose(selected_scan, occupancy_grid)
        probabilities = self._score_recovery_view(selected_scan, occupancy_grid)
        probabilities = self._prune_negligible_recovery_modes(probabilities)
        self._recovery_distinctive_last_hits = 0
        if (probabilities and self._recovery_hypotheses
                and probabilities[0] >= self.RECOVERY_RESOLVE_TOP_PROBABILITY):
            self._recovery_distinctive_last_hits = self._count_distinctive_static_hits(
                self._recovery_hypotheses[0].pose, selected_scan, occupancy_grid
            )
            self._recovery_distinctive_total_hits += self._recovery_distinctive_last_hits
            if (self._recovery_distinctive_last_hits
                    >= self.DISTINCTIVE_STATIC_MIN_HITS_PER_VIEW):
                self._recovery_distinctive_observation_count += 1
        status = self._classify_recovery(probabilities)
        if status != "resolved":
            added = self._maybe_refresh_global_modes(selected_scan, occupancy_grid)
            if added:
                probabilities = self._recovery_probabilities()
                status = self._classify_recovery(probabilities)
        self._rebuild_recovery_particles(occupancy_grid)
        return status


    def _finish_recovery(self, occupancy_grid) -> None:
        """Collapse the particle cloud around a uniquely supported pose."""
        winner = self._best_recovery_pose()
        free_grid, _ = self._free_space_grid(occupancy_grid)
        candidate = Particle(winner.x, winner.y, winner.theta, 0.0)
        equal_weight = 1.0 / self.particle_count
        self.particles = [
            Particle(sample.x, sample.y, wrap_angle(sample.theta), equal_weight)
            for sample in (
                self._sample_near_candidate(candidate, free_grid)
                for _ in range(self.particle_count)
            )
        ]
        self._recovery_active = False
        self._recovery_started_from_loss = False
        self._recovery_ambiguous = False
        self._recovery_finishing = True
        self._recovery_hypotheses = []
        self._reset_tracking_counters()
        self._state = "LOCALIZING"
        self._particle_estimate = winner

    # ------------------------------------------------------------------
    # State, confidence, and estimates
    # ------------------------------------------------------------------

    def _weighted_pose(self, particles) -> Pose2D:
        if not particles:
            return self._particle_estimate
        total = sum(max(0.0, particle.weight) for particle in particles)
        if total <= 0.0:
            return self._particle_estimate
        x = sum(max(0.0, p.weight) * p.x for p in particles) / total
        y = sum(max(0.0, p.weight) * p.y for p in particles) / total
        sin_heading = sum(max(0.0, p.weight) * sin(p.theta) for p in particles)
        cos_heading = sum(max(0.0, p.weight) * cos(p.theta) for p in particles)
        return Pose2D(x, y, atan2(sin_heading, cos_heading))

    def _update_loss_detection(self, *, dynamic_obstacle_active: bool = False) -> None:
        # A confirmed temporary obstacle can lower agreement with the static
        # map, but it must NEVER disable kidnapping detection completely.
        # results(20261201-074641) showed the exact failure mode: after a
        # teleport, the old pose projected wall returns into free space, those
        # hits became "temporary obstacles", and bad_measurement_count stayed
        # at zero forever while the full-scan score sat near 0.28-0.35.
        #
        # Treat a moderate mismatch as explainable by a known blocker, but a
        # severe whole-scan mismatch still counts toward LOST. This uses only
        # LiDAR + the static map + the independently confirmed obstacle layer;
        # no Supervisor truth or oracle obstacle position is involved.
        if self._recovery_active:
            self._bad_measurement_count = 0
        elif dynamic_obstacle_active:
            if self._measurement_score < self.dynamic_obstacle_severe_mismatch_threshold:
                self._bad_measurement_count += 1
            else:
                self._bad_measurement_count = 0
        elif self._measurement_score < self.lost_measurement_threshold:
            self._bad_measurement_count += 1
        else:
            self._bad_measurement_count = 0

    def _refresh_diagnostics(self, *, advance_state: bool = True) -> None:
        if not self.particles:
            self._ess = 0.0
            self._position_spread_m = 0.0
            self._heading_spread_rad = 0.0
            self._confidence = 0.0
            if advance_state:
                self._state = "LOCALIZING"
            return

        self._normalize_weights()
        self._ess = self._effective_sample_size()
        mean_pose = self._weighted_pose(self.particles)
        position_variance = sum(
            particle.weight
            * ((particle.x - mean_pose.x) ** 2 + (particle.y - mean_pose.y) ** 2)
            for particle in self.particles
        )
        heading_variance = sum(
            particle.weight * wrap_angle(particle.theta - mean_pose.theta) ** 2
            for particle in self.particles
        )
        self._position_spread_m = sqrt(max(0.0, position_variance))
        self._heading_spread_rad = sqrt(max(0.0, heading_variance))

        position_quality = max(
            0.0, min(1.0, 1.0 - self._position_spread_m / self.LOST_POSITION_SPREAD_M)
        )
        heading_quality = max(
            0.0,
            min(
                1.0,
                1.0
                - self._heading_spread_rad / self.LOST_HEADING_QUALITY_SCALE_RAD,
            ),
        )
        self._confidence = (
            0.40 * position_quality
            + 0.30 * heading_quality
            + 0.30 * self._measurement_score
        )

        if not advance_state:
            return

        good_tracking_update = (
            self._confidence >= 0.65
            and self._position_spread_m <= self.TRACKING_POSITION_SPREAD_M
            and self._heading_spread_rad <= self.TRACKING_HEADING_SPREAD_RAD
        )
        if good_tracking_update:
            self._good_tracking_updates += 1
        else:
            self._good_tracking_updates = 0

        if self._confidence < 0.25:
            self._low_confidence_updates += 1
        else:
            self._low_confidence_updates = 0

        previous_state = self._state
        if self._bad_measurement_count >= self.lost_measurement_updates:
            self._state = "LOST"
        elif self._position_spread_m > self.LOST_POSITION_SPREAD_M:
            self._state = "LOST"
        elif self._low_confidence_updates >= 10:
            self._state = "LOST"
        elif self._good_tracking_updates >= 3:
            self._state = "TRACKING"
        else:
            self._state = "LOCALIZING"

        if self._recovery_finishing and self._state == "TRACKING":
            self._just_recovered = previous_state != "TRACKING"
            self._recovery_finishing = False

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def update(
        self,
        odometry_pose: Pose2D,
        delta_motion: tuple[float, float],
        scan_points_robot: list[tuple[float, float]],
        occupancy_grid,
        dynamic_obstacle_active: bool = False,
        dynamic_obstacle_points_world=None,
    ) -> Pose2D:
        self._just_recovered = False
        self._wall_rejected_particles_step = 0
        self._wall_rejected_modes_step = 0
        self._update_index += 1
        self._wall_rejected_recent = [
            item for item in self._wall_rejected_recent if item[2] > self._update_index
        ]
        selected_scan = self._select_scan_points(scan_points_robot)
        if occupancy_grid is not None and self.particles:
            self._raw_grid = occupancy_grid
            valid_count = self._propagate_valid_particles(delta_motion, occupancy_grid)
            if valid_count == 0 and not self._recovery_active:
                if selected_scan:
                    self._ensure_distance_field(occupancy_grid)
                    self._start_global_search(
                        occupancy_grid, selected_scan, started_from_loss=True
                    )
                else:
                    self.initialize(occupancy_grid, initialization_mode="global_free_space")
                    self._state = "LOST"
                return self.get_estimate()
        else:
            self.particles = [
                self._propagate_particle(particle, delta_motion)
                for particle in self.particles
            ]

        if selected_scan and occupancy_grid is not None and self.particles:
            self._ensure_distance_field(occupancy_grid)

            if self._global_initialization_pending:
                self._start_global_search(
                    occupancy_grid,
                    selected_scan,
                    started_from_loss=False,
                )

            if self._recovery_active:
                recovery_status = self._update_recovery_hypotheses(
                    delta_motion, selected_scan, occupancy_grid
                )
                if recovery_status == "ambiguous" or self._recovery_ambiguous:
                    self._state = "LOCALIZING"
                elif self._recovery_started_from_loss:
                    self._state = "LOST"
                else:
                    self._state = "LOCALIZING"
                self._measurement_score = (
                    self._recovery_hypotheses[0].measurement_score
                    if self._recovery_hypotheses
                    else 0.0
                )
                self._refresh_diagnostics(advance_state=False)
                self._particle_estimate = self._best_recovery_pose()
                if recovery_status == "resolved":
                    self._finish_recovery(occupancy_grid)
                return self.get_estimate()

            measurement_scan = selected_scan
            # Do not let an already-drifting pose choose the 75% of beams that
            # happen to agree with itself.  The robust subset is useful only
            # when a separate LiDAR obstacle layer has *already confirmed* an
            # object absent from the static map.  Otherwise all selected beams
            # remain available to pull MCL back toward the static geometry.
            trusted_pose = self._state == "TRACKING" or self._recovery_finishing
            dynamic_points = list(dynamic_obstacle_points_world or ())
            if trusted_pose and dynamic_obstacle_active and dynamic_points:
                # Particles have already received this step's encoder motion.
                # Mask only scan endpoints that coincide with the independent
                # confirmed dynamic layer, rather than ranking all beams by
                # agreement with the current pose.
                robust_reference_pose = self._weighted_pose(self.particles)
                measurement_scan = self._robust_tracking_scan(
                    robust_reference_pose, selected_scan, occupancy_grid,
                    dynamic_points_world=dynamic_points,
                )
                self._tracking_robust_scan_active = (
                    len(measurement_scan) < len(selected_scan)
                )
            else:
                self._tracking_robust_scan_active = False
                self._tracking_robust_scan_input_beams = len(selected_scan)
                self._tracking_robust_scan_used_beams = len(selected_scan)

            # Small heading-only correction from the STATIC map.  Use the full
            # selected scan and only while no confirmed dynamic obstacle is
            # active; this cannot move the robot estimate in x/y.
            self._maybe_refine_tracking_heading(
                selected_scan, occupancy_grid,
                dynamic_obstacle_active=bool(dynamic_obstacle_active),
            )
            self._apply_measurement_update(measurement_scan, occupancy_grid)
            self._update_loss_detection(
                dynamic_obstacle_active=bool(dynamic_obstacle_active)
            )

            if (
                self._bad_measurement_count >= self.lost_measurement_updates
            ):
                self._start_global_search(
                    occupancy_grid,
                    selected_scan,
                    started_from_loss=True,
                )
                return self.get_estimate()

            self._ess = self._effective_sample_size()
            if self._ess < self.ess_resample_fraction * len(self.particles):
                self._systematic_resample()

        self._refresh_diagnostics()
        self._particle_estimate = self._weighted_pose(self.particles)
        return self.get_estimate()

    def get_state(self) -> str:
        return self._state

    def get_confidence(self) -> float:
        return self._confidence

    def get_estimate(self) -> Pose2D:
        return Pose2D(
            self._particle_estimate.x,
            self._particle_estimate.y,
            self._particle_estimate.theta,
        )

    def get_recovery_hypotheses(self) -> list[tuple[float, Pose2D]]:
        probabilities = self._recovery_probabilities()
        return [
            (probability, Pose2D(hypothesis.pose.x, hypothesis.pose.y, hypothesis.pose.theta))
            for probability, hypothesis in zip(probabilities, self._recovery_hypotheses)
        ]

    def get_diagnostics(self) -> dict:
        return {
            "ess": self._ess,
            "position_spread_m": self._position_spread_m,
            "heading_spread_rad": self._heading_spread_rad,
            "measurement_score": self._measurement_score,
            "just_recovered": self._just_recovered,
        }

    def _dominant_cluster_statistics(self) -> tuple[float, float, float]:
        """Local RMS dispersion and particle mass near the leading recovery pose.

        The ordinary global spread intentionally includes tiny, distant pose
        alternatives. It is appropriate for *confirmed* MCL TRACKING but can
        prevent provisional navigation even when >99.5% of the recovery belief
        is in a tight, stable cluster. This measure excludes remote aliases;
        the cautious gate *separately* requires posterior dominance and many
        translated LiDAR observations before using it.
        """
        if not self._recovery_active or not self._recovery_hypotheses or not self.particles:
            return 999.0, 999.0, 0.0
        pose = self._recovery_hypotheses[0].pose
        total = sum(max(0.0, particle.weight) for particle in self.particles)
        if total <= 0.0:
            return 999.0, 999.0, 0.0
        local_mass = 0.0
        position_square_sum = 0.0
        heading_square_sum = 0.0
        for particle in self.particles:
            weight = max(0.0, particle.weight)
            distance = hypot(particle.x - pose.x, particle.y - pose.y)
            angle = abs(wrap_angle(particle.theta - pose.theta))
            if distance > 0.28 or angle > 0.45:
                continue
            local_mass += weight
            position_square_sum += weight * distance * distance
            heading_square_sum += weight * angle * angle
        if local_mass <= 0.0:
            return 999.0, 999.0, 0.0
        return (
            sqrt(position_square_sum / local_mass),
            sqrt(heading_square_sum / local_mass),
            local_mass / total,
        )

    def get_debug_diagnostics(self) -> dict:
        """Extra fields kept separate from the fixed Task 1 diagnostics API."""
        diagnostics = self.get_diagnostics()
        dominant_position, dominant_heading, dominant_fraction = (
            self._dominant_cluster_statistics()
        )
        diagnostics.update({
            "dominant_position_spread_m": dominant_position,
            "dominant_heading_spread_rad": dominant_heading,
            "dominant_particle_fraction": dominant_fraction,
        })
        diagnostics.update(
            {
                "bad_measurement_count": self._bad_measurement_count,
                "recovery_count": self._recovery_count,
                "recovery_hypothesis_count": len(self._recovery_hypotheses),
                "recovery_translation_m": self._recovery_translation_m,
                "recovery_observation_count": self._recovery_observation_count,
                "recovery_distinctive_observation_count": self._recovery_distinctive_observation_count,
                "recovery_distinctive_total_hits": self._recovery_distinctive_total_hits,
                "recovery_distinctive_last_hits": self._recovery_distinctive_last_hits,
                "recovery_scan_alignment_count": self._recovery_scan_alignment_count,
                "tracking_robust_scan_input_beams": self._tracking_robust_scan_input_beams,
                "tracking_robust_scan_used_beams": self._tracking_robust_scan_used_beams,
            "tracking_robust_scan_active": self._tracking_robust_scan_active,
            "tracking_boundary_hold_distance_m": self._tracking_boundary_hold_distance_m,
            "tracking_boundary_hold_count": self._tracking_boundary_hold_count,
            "tracking_heading_refinement_count": self._tracking_heading_refinement_count,
            "tracking_heading_refinement_total_rad": self._tracking_heading_refinement_total_rad,
            "tracking_heading_refinement_last_rad": self._tracking_heading_refinement_last_rad,
            "tracking_heading_refinement_last_improvement": self._tracking_heading_refinement_last_improvement,
                "recovery_top_mean_score": (
                    self._recovery_hypotheses[0].mean_measurement_score()
                    if self._recovery_hypotheses else None
                ),
                "recovery_best_competing_mean_score": (
                    max(
                        h.mean_measurement_score()
                        for h in self._recovery_hypotheses[1:]
                    )
                    if len(self._recovery_hypotheses) > 1 else None
                ),
                "recovery_global_refresh_count": self._recovery_refresh_count,
                "recovery_global_new_modes": self._recovery_refresh_new_modes,
                "recovery_started_from_loss": self._recovery_started_from_loss,
                "recovery_initial_global_start": self._initialization_mode == "global_free_space",
                # Use exactly the recovery-mode posterior exposed to MCL logs.
                # Without this field the provisional handoff reads 0.0 even
                # while the actual dominant hypothesis has probability 1.0.
                "top_hypothesis_probability": max(
                    self._recovery_probabilities(), default=0.0
                ),
                "recovery_active": self._recovery_active,
                "recovery_ambiguous": self._recovery_ambiguous,
                "wall_rejected_particles_step": self._wall_rejected_particles_step,
                "wall_rejected_modes_step": self._wall_rejected_modes_step,
                "wall_rejected_total": self._wall_rejected_total,
                # These positions are diagnostic-only, not live particles.
                "wall_rejected_positions": tuple(
                    (x, y) for x, y, _ in self._wall_rejected_recent
                ),
                # Extra debug-only fields, not part of the fixed T1/T5 API.
                "recovery_competitor_score_margin": (
                    self._recovery_hypotheses[0].mean_measurement_score()
                    - max(
                        h.mean_measurement_score()
                        for h in self._recovery_hypotheses[1:]
                    )
                    if len(self._recovery_hypotheses) > 1
                    else None
                ),
                "recovery_evidence_ready": (
                    self._recovery_translation_m >= self.RECOVERY_AMBIGUOUS_TRANSLATION_M
                    and self._recovery_observation_count >= self.RECOVERY_AMBIGUOUS_OBSERVATIONS
                ),
            }
        )
        return diagnostics
