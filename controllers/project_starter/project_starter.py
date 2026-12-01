"""Runnable CMPE 185 controller with MCL, A* planning, and diagnostics.

The controller keeps the original baseline waypoint route in
``maps/waypoints.json`` for comparison. The default full_student_method uses
MCL, Task 6 route management, and Task 7 dynamic obstacle avoidance while
retaining Task 5 active kidnapped-robot recovery and Task 3 logs.
"""

from __future__ import annotations

import json
import math
import os
import sys
import traceback
from pathlib import Path

from controller import Robot

from active_exploration import ActiveExplorationPlanner, ActiveLocalizationRecoveryMotion
from cautious_navigation import (
    CautiousNavigationGate, ExhaustedRouteGoalHandoff,
    advance_intermediate_goal_if_ready, provisional_goal_blockers,
    student_goal_tolerance,
    occlusion_adjusted_lidar_score,
)
from coordinate_frames import lidar_point_to_robot_xy
from experiment_logging import StudentRunLogger
from localization import StudentLocalizer, select_localization_pose
from mcl_debug import MCLDebugLogger
from mapping import StudentMapper
from map_popup import MapPopupPublisher
from navigation import (
    LocalizationRecoveryMotion,
    SafetyLayer,
    WaypointFollower,
    unicycle_to_wheels,
)
from occupancy_grid import OccupancyGrid
from odometry import DifferentialDriveOdometry
from run_storage import create_run_directory
from route_manager import RouteManager, BlockedRouteRetryPacer
from temporary_obstacles import TemporaryObstacleLayer, PersistentObstacleLayer
from planning_debug import write_failed_plan_snapshot
from console_output import ConsoleRateLimiter
from planning import (
    SUCCESS,
    plan_world_path,
    remaining_route_length,
    simplify_world_path,
    remaining_route_is_clear,
)
from visualization import DisplayVisualizer


PROJECT_ROOT = Path(__file__).resolve().parents[2]
PLANNING_MODES = {"provided_waypoints", "astar"}
EXPERIMENT_METHODS = {"odometry_baseline", "mcl_only", "full_student_method"}


# Runtime references used only for fail-safe shutdown/diagnostics.  Keeping this
# outside the control loop means an unhandled controller exception can still
# stop the wheels and leave a durable traceback even if Webots does not forward
# the child controller's stderr to the matrix runner.
_FATAL_RUNTIME: dict[str, object] = {}


def _remember_fatal_runtime(**items) -> None:
    _FATAL_RUNTIME.update({key: value for key, value in items.items() if value is not None})


def _record_fatal_controller_error(exc: BaseException) -> None:
    """Best-effort emergency stop plus durable controller-side traceback."""
    tb = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__))
    for name in ("left_motor", "right_motor"):
        motor = _FATAL_RUNTIME.get(name)
        if motor is not None:
            try:
                motor.setVelocity(0.0)
            except Exception:
                pass

    robot = _FATAL_RUNTIME.get("robot")
    try:
        time_s = float(robot.getTime()) if robot is not None else -1.0
    except Exception:
        time_s = -1.0

    logger = _FATAL_RUNTIME.get("logger")
    if logger is not None:
        try:
            # Preserve the project's fixed Task-3 event vocabulary; the
            # dedicated fatal JSON/TXT files below are the authoritative marker.
            logger.write(
                time_s,
                event_details=f"CONTROLLER_FATAL_ERROR: {type(exc).__name__}: {exc}",
            )
        except Exception:
            pass

    run_dir = _FATAL_RUNTIME.get("run_dir")
    if run_dir is not None:
        try:
            run_dir = Path(run_dir)
            (run_dir / "controller_fatal_error.txt").write_text(tb, encoding="utf-8")
            (run_dir / "controller_fatal_error.json").write_text(
                json.dumps({
                    "time_s": time_s,
                    "exception_type": type(exc).__name__,
                    "message": str(exc),
                }, indent=2) + "\n",
                encoding="utf-8",
            )
        except Exception:
            pass

    for name in ("debug_logger", "logger"):
        output = _FATAL_RUNTIME.get(name)
        if output is not None:
            try:
                if hasattr(output, "flush"):
                    output.flush()
                output.close()
            except Exception:
                pass
    print("[CONTROLLER-FATAL] Unhandled robot-controller exception; wheels commanded to zero.",
          file=sys.stderr, flush=True)
    print(tb, file=sys.stderr, flush=True)


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def lidar_points_in_robot_frame(lidar) -> list[tuple[float, float]]:
    """Return LiDAR point-cloud samples as FLU ``(forward, left)`` pairs."""
    converted: list[tuple[float, float]] = []
    for point in lidar.getPointCloud():
        planar_point = lidar_point_to_robot_xy(point.x, point.y, point.z)
        if planar_point is not None:
            converted.append(planar_point)
    return converted


def plan_route_from_pose(
    planning_grid,
    pose,
    goal_xy: tuple[float, float],
    minimum_spacing_m: float,
) -> tuple[list[tuple[float, float]], str]:
    """Plan one metric route from the supplied localization pose to a goal."""
    route, status = plan_world_path(
        planning_grid,
        (float(pose.x), float(pose.y)),
        goal_xy,
    )
    # plan_world_path already performs collision-checked path simplification.
    # A second *distance-only* reduction can erase a critical turn (particularly
    # a short, safe exit from wall-clearance padding) and create an unverified
    # straight segment into a wall. Preserve the planner-verified corners.
    return route, status


def plan_adaptive_route(
    fine_grid, obstacle_layer, start_xy, goal_xy, *,
    nominal_clearance_m: float, narrow_clearance_m: float,
    dynamic_clearance_m: float, time_s: float,
    minimum_saving_m: float = 0.60,
):
    """Prefer full wall clearance; use a narrower verified grid only if useful.

    Both candidates are generated by A* and collision-checked against their
    *own* inflated static + observed-dynamic grids. No via-points or corridor
    preferences are hardcoded. A reduced margin is explicitly reported and
    may only be considered above the physical robot-footprint safety margin.
    """
    def candidate(clearance):
        grid = obstacle_layer.build_planning_grid(
            fine_grid, inflation_radius_m=clearance, time_s=time_s,
            start_xy=start_xy, dynamic_inflation_radius_m=dynamic_clearance_m,
        )
        route, status = plan_world_path(grid, start_xy, goal_xy)
        return route, status, grid

    standard_route, standard_status, standard_grid = candidate(nominal_clearance_m)
    selected = (standard_route, standard_status, nominal_clearance_m, standard_grid)
    if narrow_clearance_m >= nominal_clearance_m:
        return selected
    # The candidate is still inflated substantially beyond the 3.7-cm robot
    # radius; a tight corridor is not an excuse to drive through walls.
    if narrow_clearance_m < 0.075:
        raise ValueError('narrow passage clearance must be >= 0.075 m')
    narrow_route, narrow_status, narrow_grid = candidate(narrow_clearance_m)
    if narrow_status != SUCCESS:
        return selected
    if standard_status != SUCCESS:
        return (narrow_route, narrow_status, narrow_clearance_m, narrow_grid)
    length_standard = remaining_route_length(start_xy, standard_route)
    length_narrow = remaining_route_length(start_xy, narrow_route)
    if length_standard - length_narrow >= minimum_saving_m:
        return (narrow_route, narrow_status, narrow_clearance_m, narrow_grid)
    return selected


def normalized_mapping_mode(config: dict) -> str:
    """Validate/normalize mapping mode, including Windows CMD env whitespace.

    For example ``set CMPE185_MAPPING_MODE=slam && ...`` can put a trailing
    space into the environment value. The popup/SLAM choice must not depend
    on that formatting accident.
    """
    raw = config.get("mapping", {}).get("mode", "off")
    mode = str(raw).strip().lower()
    if mode not in {"off", "occupancy_mapping", "slam"}:
        raise ValueError("mapping.mode must be 'off', 'occupancy_mapping', or 'slam'")
    config.setdefault("mapping", {})["mode"] = mode
    return mode


def select_experiment_modes(config: dict) -> tuple[str, str, str, str]:
    """Resolve the fixed Task 8 experiment, localization, planning, and avoidance modes."""
    # TASK 8: Keep one explicit mode table so baseline and student runs cannot
    # accidentally mix localization, planning, and avoidance implementations.
    experiment_method = config.get("experiment", {}).get("method")
    if experiment_method is None:
        # Accept the pre-T8 configuration names while users transition configs.
        legacy_planning = config.get("controller", {}).get(
            "planning_mode", "provided_waypoints"
        )
        legacy_localization = config.get("localization", {}).get("mode", "mcl")
        if legacy_planning == "provided_waypoints":
            experiment_method = (
                "odometry_baseline"
                if legacy_localization in {"odometry", "odometry_baseline"}
                else "mcl_only"
            )
        else:
            experiment_method = "full_student_method"
    if experiment_method not in EXPERIMENT_METHODS:
        raise ValueError(
            "experiment.method must be one of "
            f"{sorted(EXPERIMENT_METHODS)}"
        )
    selection = {
        "odometry_baseline": ("odometry", "provided_waypoints", "starter_safety"),
        "mcl_only": ("mcl", "provided_waypoints", "starter_safety"),
        "full_student_method": ("mcl", "astar", "student_avoidance"),
    }
    localization_mode, planning_mode, avoidance_mode = selection[experiment_method]
    normalized_mapping_mode(config)
    return experiment_method, localization_mode, planning_mode, avoidance_mode


def main() -> None:
    config = load_json(PROJECT_ROOT / "config" / "project_config.json")
    # Trial configuration is passed through the process environment; never
    # modify a shared file while simultaneous Webots sessions are starting.
    if os.environ.get("CMPE185_EXPERIMENT_METHOD"):
        config.setdefault("experiment", {})["method"] = os.environ["CMPE185_EXPERIMENT_METHOD"]
    if os.environ.get("CMPE185_RANDOM_SEED"):
        config.setdefault("experiment", {})["random_seed"] = int(os.environ["CMPE185_RANDOM_SEED"])
    if os.environ.get("CMPE185_TRIAL_NUMBER"):
        config.setdefault("experiment", {})["trial_number"] = int(os.environ["CMPE185_TRIAL_NUMBER"])
    if os.environ.get("CMPE185_AUTO_SCENARIO"):
        config.setdefault("experiment", {})["scenario_name"] = os.environ["CMPE185_AUTO_SCENARIO"]
    if os.environ.get("CMPE185_MAPPING_MODE"):
        config.setdefault("mapping", {})["mode"] = os.environ["CMPE185_MAPPING_MODE"]
    selected_mapping_mode = normalized_mapping_mode(config)
    waypoints_data = load_json(PROJECT_ROOT / "maps" / "waypoints.json")
    # Crucial map isolation: when SLAM is on, do not even LOAD the supplied
    # static occupancy map or instantiate the pre-mapped MCL controller.
    if selected_mapping_mode == "slam":
        from slam_runtime import run_slam_mission
        # A full SLAM run may know only its HOME anchor and delivery
        # destinations. Do not even pass the provided 23-point baseline
        # route (which could implicitly encode hidden walls) to SLAM.
        goals_only = {
            "home": {
                "name": "HOME",
                "position": list(waypoints_data["home"]["position"]),
            },
            "delivery_goals": [
                {"name": goal["name"], "position": list(goal["position"])}
                for goal in waypoints_data["delivery_goals"]
            ],
        }
        run_slam_mission(config, goals_only, PROJECT_ROOT, Robot)
        return
    grid = OccupancyGrid.from_files(PROJECT_ROOT / "maps" / "building_map.yaml")
    fine_grid = OccupancyGrid.from_files(PROJECT_ROOT / "maps" / "building_map_fine.yaml")
    (experiment_method, localization_mode, planning_mode, avoidance_mode) = (
        select_experiment_modes(config)
    )

    robot = Robot()
    time_step = int(robot.getBasicTimeStep())

    left_motor = robot.getDevice("left wheel motor")
    right_motor = robot.getDevice("right wheel motor")
    left_encoder = robot.getDevice("left wheel sensor")
    right_encoder = robot.getDevice("right wheel sensor")
    lidar = robot.getDevice("lidar")
    display = robot.getDevice("student display")
    emitter = robot.getDevice("emitter")

    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    _remember_fatal_runtime(robot=robot, left_motor=left_motor, right_motor=right_motor)
    motor_acceleration = float(config["robot"].get("motor_acceleration_rad_s2", -1.0))
    if motor_acceleration > 0.0:
        left_motor.setAcceleration(motor_acceleration)
        right_motor.setAcceleration(motor_acceleration)
    left_encoder.enable(time_step)
    right_encoder.enable(time_step)
    lidar.enable(time_step)
    lidar.enablePointCloud()

    robot_config = config["robot"]
    controller_config = config["controller"]
    astar_enabled = planning_mode == "astar"
    inflation_radius_m = float(grid.inflation_radius_m)
    planning_grid = fine_grid.inflated(inflation_radius_m)
    route_spacing_m = float(controller_config.get("planning_waypoint_spacing_m", 0.15))

    # Offline development scenario only: start at delivery Goal C and request
    # HOME immediately. Both the controller and test Supervisor receive the
    # same launch setting; there is no ground-truth telemetry to the robot.
    home_leg_test = os.environ.get("CMPE185_TEST_HOME_LEG") == "1"
    initial_pose = tuple(config["coordinate_frame"]["initial_pose"])
    if home_leg_test:
        last_delivery = waypoints_data["delivery_goals"][-1]["position"]
        initial_pose = (float(last_delivery[0]), float(last_delivery[1]), math.pi)
    odometry = DifferentialDriveOdometry(
        robot_config["wheel_radius_m"],
        robot_config["effective_track_width_m"],
        initial_pose,
    )
    # Record and use the same MCL RNG seed; 185 preserves the historical default.
    configured_seed = config.get("experiment", {}).get("random_seed")
    mcl_seed = 185 if configured_seed is None else int(configured_seed)
    localizer = StudentLocalizer(
        initial_pose=initial_pose,
        particle_count=config["localization"]["particle_count_recommendation"],
        initial_position_std_m=config["localization"]["initial_position_std_m"],
        initial_heading_std_rad=config["localization"]["initial_heading_std_rad"],
        # Localization pose validity is intentionally center-cell based.
        # The map metadata carries a 0.20 m *planning* inflation radius and
        # the physical robot radius is used by A*/navigation safety, but using
        # either here biases MCL away from legitimate near-wall poses and can
        # erase an otherwise-correct particle cloud in one update.
        inflation_radius_m=float(
            config["localization"].get("validity_inflation_radius_m", 0.0)
        ),
        robot_radius_m=float(
            config["localization"].get("validity_robot_radius_m", 0.01)
        ),
        motion_distance_noise_fraction=config["localization"]["motion_distance_noise_fraction"],
        motion_heading_noise_fraction=config["localization"]["motion_heading_noise_fraction"],
        ess_resample_fraction=config["localization"]["ess_resample_fraction"],
        lost_measurement_threshold=config["localization"]["lost_measurement_threshold"],
        recovery_measurement_threshold=config["localization"]["recovery_measurement_threshold"],
        lost_measurement_updates=config["localization"]["lost_measurement_updates"],
        recovery_reinjection_fraction=config["localization"]["recovery_reinjection_fraction"],
        maximum_lidar_beams=config["localization"]["maximum_lidar_beams"],
        measurement_sigma_m=config["localization"]["measurement_sigma_m"],
        measurement_outlier_weight=config["localization"]["measurement_outlier_weight"],
        lidar_min_range_m=config["localization"]["lidar_min_range_m"],
        lidar_max_range_m=config["localization"]["lidar_max_range_m"],
        random_seed=mcl_seed,
        recovery_global_refresh_enabled=bool(
            config["localization"].get("recovery_global_refresh_enabled", False)
        ),
        recovery_local_scan_alignment_enabled=(
            bool(config["localization"].get("recovery_local_scan_alignment_enabled", True))
            and os.environ.get("CMPE185_DISABLE_RECOVERY_SCAN_ALIGNMENT", "0") != "1"
        ),
        tracking_heading_refinement_enabled=bool(
            config["localization"].get("tracking_heading_refinement_enabled", True)
        ),
        dynamic_obstacle_severe_mismatch_threshold=float(
            config["localization"].get("dynamic_obstacle_severe_mismatch_threshold", 0.50)
        ),
    )
    initialization_mode = os.environ.get(
        "CMPE185_MCL_INITIALIZATION_MODE",
        config["localization"].get("initialization_mode", "nominal"),
    )
    localizer.initialize(grid, initialization_mode=initialization_mode)
    follower = WaypointFollower(
        robot_config["cruise_speed_m_s"],
        controller_config["waypoint_slowdown_distance_m"],
        controller_config["minimum_drive_speed_m_s"],
        controller_config["rotate_enter_heading_error_rad"],
        (float(controller_config.get("student_rotate_exit_heading_error_rad", 0.12))
         if astar_enabled else controller_config["rotate_exit_heading_error_rad"]),
        controller_config["heading_gain"],
        controller_config["maximum_angular_speed_rad_s"],
        bool(controller_config.get("max_speed_when_traveling", False)),
    )
    safety = SafetyLayer(
        controller_config["emergency_stop_distance_m"],
        controller_config["emergency_release_distance_m"],
        controller_config["avoidance_distance_m"],
        controller_config["emergency_turn_speed_rad_s"],
        controller_config["emergency_minimum_turn_steps"],
        controller_config["emergency_clear_steps"],
        controller_config["escape_forward_speed_m_s"],
        controller_config["escape_forward_steps"],
        controller_config["maximum_recoveries_per_waypoint"],
        control_period_s=time_step / 1000.0,
        student_avoidance=avoidance_mode == "student_avoidance",
    )
    visualizer = DisplayVisualizer(display, fine_grid)
    run_dir = create_run_directory(PROJECT_ROOT)
    _remember_fatal_runtime(run_dir=run_dir)
    print(f"Run outputs: {run_dir}")
    selected_mapping_mode = config.get("mapping", {}).get("mode", "off")
    # Interactive sessions default to occupancy mapping, but the odometry
    # baseline remains an unmodified baseline: never require MCL or launch
    # a mapping process when the baseline method is chosen.
    mapping_enabled = selected_mapping_mode == "occupancy_mapping" and localization_mode == "mcl"
    mapper = None
    map_popup = None
    mapping_last_export_s = -1e5
    if selected_mapping_mode == "occupancy_mapping" and not mapping_enabled:
        print('[MAPPING] Occupancy mapping skipped for odometry_baseline.', flush=True)
    if mapping_enabled:
        mapping_config = config["mapping"]
        mapper = StudentMapper(
            bounds=mapping_config.get("bounds_m", [-4., -3., 4., 3.]),
            resolution=float(mapping_config.get("resolution_m", 0.05)),
            max_range=float(config["localization"]["lidar_max_range_m"]),
        )
        map_popup = MapPopupPublisher(
            run_dir / "mapping", enabled=mapping_config.get("popup_enabled", True),
            title="CMPE185 Dynamic Occupancy - LiDAR Detections",
            view_mode='static_dynamic',
        )
        # DISPLAY-ONLY backdrop: static building walls are drawn under red
        # LiDAR-confirmed cells. No learned map is fed to the original MCL+A*.
        map_popup.set_static_map(fine_grid)
        map_popup.launch()
    debug_logger = MCLDebugLogger(
        PROJECT_ROOT,
        enabled=bool(config["localization"].get("debug_log_enabled", True)),
        output_path=run_dir / "mcl.csv",
    )

    # Task 3 logging is additive; the production evaluation Supervisor remains
    # unchanged and the original MCL debug log remains available.
    logger = StudentRunLogger(
        run_dir / "student.csv",
        experiment_method=experiment_method,
        scenario_name=os.environ.get(
            "CMPE185_AUTO_SCENARIO",
            config.get("experiment", {}).get("scenario_name", "default"),
        ),
        trial_number=int(config.get("experiment", {}).get("trial_number", 1)),
        random_seed=mcl_seed,
        configuration=config,
    )
    _remember_fatal_runtime(logger=logger, debug_logger=debug_logger)

    # Keep the supplied route permanently available for baseline comparison.
    baseline_route = [tuple(point) for point in waypoints_data["baseline_waypoints"]]
    goals = list(waypoints_data["delivery_goals"])
    goals.append({"name": "HOME", "position": waypoints_data["home"]["position"]})
    route_manager = RouteManager(
        goals,
        route_point_tolerance=float(controller_config["waypoint_tolerance_m"]),
        # The official evaluator accepts 0.20 m of ground-truth error. The
        # estimator has its own uncertainty, so the student must aim closer
        # before it *reports* a goal. Baseline scoring remains untouched.
        goal_tolerance=float(controller_config.get(
            "student_goal_acceptance_tolerance_m", 0.10)),
    )
    if home_leg_test:
        route_manager.active_goal_index = len(goals) - 1
        print("[T67-TEST] Starting at Goal C; planning only HOME (A* waypoints remain automatic)", flush=True)
    simple_dynamic_obstacle_mode = bool(
        controller_config.get("simple_dynamic_obstacle_mode", True)
    )
    if simple_dynamic_obstacle_mode and not mapping_enabled:
        print(
            "[T7] Simplified dynamic obstacles: one compact trusted cluster; "
            "no provisional map writes while localization is unconfirmed.",
            flush=True,
        )

    if mapping_enabled:
        temporary_obstacles = PersistentObstacleLayer(
            confirmation_count=int(config.get('mapping', {}).get(
                'persistent_obstacle_confirmation_count', 2)),
            ttl_s=float(controller_config.get("temporary_obstacle_ttl_s", 5.0)),
        )
    else:
        if bool(controller_config.get("legacy_t7_obstacle_confirmation", True)):
            # The older dc04f5d snapshot confirmed the blocker from consecutive
            # LiDAR scans. In the new traces the 3-cm translated-view gate
            # painted the same red box one strip at a time, repeatedly
            # invalidating routes. Restore the simple trusted T7 detector by
            # default while retaining the newer detector below for A/B tests.
            temporary_obstacles = TemporaryObstacleLayer(
                confirmation_count=int(controller_config.get(
                    "temporary_obstacle_confirmation_count", 3)),
                ttl_s=float(controller_config.get("temporary_obstacle_ttl_s", 5.0)),
                single_cluster_mode=simple_dynamic_obstacle_mode,
                single_cluster_min_cells=int(controller_config.get(
                    "simple_dynamic_cluster_min_cells", 3)),
                single_cluster_max_span_m=float(controller_config.get(
                    "simple_dynamic_cluster_max_span_m", 0.75)),
                single_cluster_max_cells=int(controller_config.get(
                    "simple_dynamic_cluster_max_cells", 24)),
            )
        else:
            temporary_obstacles = TemporaryObstacleLayer(
                confirmation_count=int(controller_config.get(
                    "temporary_obstacle_confirmation_count", 3)),
                ttl_s=float(controller_config.get("temporary_obstacle_ttl_s", 5.0)),
                wall_exclusion_base_m=float(controller_config.get(
                    "temporary_obstacle_wall_exclusion_base_m", 0.18)),
                wall_exclusion_range_fraction=float(controller_config.get(
                    "temporary_obstacle_wall_exclusion_range_fraction", 0.04)),
                extra_static_range_margin_m=float(controller_config.get(
                    "temporary_obstacle_extra_static_range_margin_m", 0.02)),
                independent_vote_interval_s=float(controller_config.get(
                    "temporary_obstacle_vote_interval_s", 0.0)),
                independent_vote_translation_m=float(controller_config.get(
                    "temporary_obstacle_vote_translation_m", 0.03)),
                maximum_observation_range_m=float(controller_config.get(
                    "temporary_obstacle_max_range_m", 2.0)),
            )
    # A cautious kidnapped pose is not allowed to write into the persistent
    # world obstacle memory. Keep a separate short-lived provisional layer
    # for routing while a single stable hypothesis is being tested. It is
    # discarded on demotion/promotion, never shared with verified TRACKING.
    def fresh_provisional_obstacles():
        if bool(controller_config.get("legacy_t7_obstacle_confirmation", True)):
            return TemporaryObstacleLayer(
                confirmation_count=int(controller_config.get(
                    "temporary_obstacle_confirmation_count", 3)),
                ttl_s=1.5,
            )
        # Newer provisional filtering remains available for A/B diagnosis.
        return TemporaryObstacleLayer(
            confirmation_count=int(controller_config.get(
                "temporary_obstacle_confirmation_count", 3)),
            ttl_s=1.5,
            wall_exclusion_base_m=float(controller_config.get(
                "provisional_wall_exclusion_base_m", 0.20)),
            wall_exclusion_range_fraction=float(controller_config.get(
                "provisional_wall_exclusion_range_fraction", 0.10)),
            extra_static_range_margin_m=float(controller_config.get(
                "provisional_extra_static_range_margin_m", 0.16)),
            independent_vote_interval_s=0.0,
            independent_vote_translation_m=0.0,
            maximum_observation_range_m=float(controller_config.get(
                "provisional_obstacle_max_range_m", 1.60)),
            wall_heading_uncertainty_rad=float(controller_config.get(
                "provisional_wall_heading_uncertainty_rad", 0.22)),
        )

    provisional_obstacles = fresh_provisional_obstacles()
    route = [] if astar_enabled else baseline_route[:]
    active_waypoint = 0
    mission_goal_index = 0
    mission_complete = False
    step_count = 0
    route_version = 0
    blocked_route_retry = BlockedRouteRetryPacer(interval_s=0.75)
    last_checked_obstacle_version = None
    provisional_obstacle_announced = False
    last_provisional_debug_s = -100.0
    last_trusted_obstacle_debug_s = -100.0
    replan_count = 0
    last_shorter_route_check_s = -100.0
    last_replan_reason = ""
    console_plan_limiter = ConsoleRateLimiter()
    last_plan_status = "PENDING" if astar_enabled else "BASELINE"
    next_plan_step = 0
    previous_localization_state = "LOCALIZING"
    last_cautious_route_pose = None
    localization_loss_pending_recovery = False
    previous_safety_state = safety.state
    last_global_refresh_count = 0
    cautious_encoder_travel_m = 0.0
    recovery_continuations_used = 0
    mission_complete_logged = False
    last_goal_handoff_report = None
    exhausted_goal_handoff = ExhaustedRouteGoalHandoff(hold_s=2.0)
    estimated_path_length_m = 0.0
    previous_estimate = None
    cautious_gate = CautiousNavigationGate(
        enabled=localization_mode == "mcl" and bool(
            controller_config.get("localization_cautious_navigation_enabled", True)
        ),
        min_views=int(controller_config.get("localization_cautious_min_views", 15)),
        min_translation_m=float(controller_config.get("localization_cautious_min_translation_m", 0.65)),
        stable_views=int(controller_config.get("localization_cautious_stable_views", 6)),
    )
    dynamic_clearance_m = float(controller_config.get("temporary_obstacle_inflation_m", 0.12))
    narrow_clearance_m = float(controller_config.get("narrow_passage_static_clearance_m", inflation_radius_m))
    narrow_minimum_saving_m = float(controller_config.get("narrow_passage_minimum_saving_m", 0.60))
    active_route_clearance_m = inflation_radius_m
    last_failed_snapshot_key = None
    fixed_recovery_motion = LocalizationRecoveryMotion(
        turn_speed=controller_config.get(
            "localization_recovery_turn_speed_rad_s", 0.35
        ),
        forward_speed=controller_config.get(
            "localization_recovery_forward_speed_m_s", 0.045
        ),
        translation_steps=controller_config.get(
            "localization_recovery_translation_steps", 120
        ),
        translation_bursts=controller_config.get(
            "localization_recovery_translation_bursts", 2
        ),
        sensing_steps=controller_config.get("recovery_sensing_steps", 90),
        avoidance_distance=controller_config.get("avoidance_distance_m", 0.23),
        maximum_cycles=controller_config.get(
            "localization_recovery_max_cycles", 12
        ),
    )

    active_recovery_enabled = (
        localization_mode == "mcl"
        and bool(controller_config.get("localization_active_exploration_enabled", True))
    )
    active_safety_grid = grid.inflated(
        max(float(robot_config["body_radius_m"]) + 0.035, 0.075)
    ) if active_recovery_enabled else None
    if active_recovery_enabled:
        recovery_motion = ActiveLocalizationRecoveryMotion(
            fixed_recovery_motion,
            ActiveExplorationPlanner(
                distance_m=controller_config.get(
                    "localization_active_step_distance_m", 0.12
                ),
                minimum_gain=controller_config.get(
                    "localization_active_minimum_gain", 0.015
                ),
                beam_count=controller_config.get(
                    "localization_active_prediction_beams", 24
                ),
                lookahead_steps=controller_config.get(
                    "localization_active_lookahead_steps", 3
                ),
                lidar_max_range_m=config["localization"]["lidar_max_range_m"],
            ),
            time_step_s=time_step / 1000.0,
            maximum_actions=controller_config.get(
                "localization_active_max_actions", 24
            ),
        )
    else:
        recovery_motion = fixed_recovery_motion
    print(f"Localization recovery: {'active information-seeking' if active_recovery_enabled else 'fixed bounded pattern'}")
    print(
        "Recovery local scan alignment: "
        + ("ENABLED" if getattr(localizer, "recovery_local_scan_alignment_enabled", True)
           else "DISABLED (A/B diagnostic)"),
        flush=True,
    )

    print("CMPE 185 autonomous indoor delivery starter, release 4.0.0")
    if astar_enabled:
        print(
            "Planner: A* from the MCL pose estimate; "
            "baseline_waypoints retained for comparison"
        )
    else:
        print("Planner: provided baseline waypoints")
    print(
        "Drive parameters: "
        f"wheel radius={robot_config['wheel_radius_m']:.4f} m, "
        f"effective track={robot_config['effective_track_width_m']:.4f} m"
    )
    print("Frames: Webots ENU world (x-y floor, z up); robot/LiDAR FLU (+x forward, +y left)")
    print("Ground truth is recorded only by the evaluation Supervisor.")
    print(
        "MCL tracking scan: "
        + ("dynamic-cell masked (experimental)"
           if bool(config["localization"].get("tracking_dynamic_beam_mask_enabled", False))
           else "full selected LiDAR scan (dc04f5d stability rollback)")
    )
    print(
        "MCL tracking heading stabilization: "
        + ("ENABLED (static-map yaw only, max 0.015 rad/event)"
           if bool(config["localization"].get("tracking_heading_refinement_enabled", False))
           else "DISABLED")
    )
    print(
        "T7 obstacle confirmation: "
        + ("consecutive-scan legacy"
           if bool(controller_config.get("legacy_t7_obstacle_confirmation", True))
           else "translated-view filtered (experimental)")
    )
    if bool(controller_config.get("max_speed_when_traveling", False)):
        print(
            f"Route travel speed: MAX cruise {robot_config['cruise_speed_m_s']:.4f} m/s "
            "(in-place turns and emergency safety may stop/reduce motion)"
        )
    if debug_logger.path is not None:
        print(f"MCL debug log: {debug_logger.path}")

    while robot.step(time_step) != -1:
        step_count += 1
        left_encoder_value = left_encoder.getValue()
        right_encoder_value = right_encoder.getValue()
        odometry_pose, delta_motion = odometry.update(
            left_encoder_value,
            right_encoder_value,
        )
        scan_points = lidar_points_in_robot_frame(lidar)
        now_s = robot.getTime()
        # Only the TRUSTED T7 layer may soften MCL loss detection. Provisional
        # obstacle cells are built from an unconfirmed pose and therefore must
        # never be allowed to explain away a bad static-map scan.
        dynamic_points_for_mcl = temporary_obstacles.active_world_points(now_s)
        if bool(config["localization"].get(
                "tracking_dynamic_beam_mask_enabled", False)):
            localizer.update(
                odometry_pose, delta_motion, scan_points, grid,
                dynamic_obstacle_active=bool(dynamic_points_for_mcl),
                dynamic_obstacle_points_world=dynamic_points_for_mcl,
            )
        else:
            # Stability mode: keep every selected LiDAR beam in the MCL weight
            # update, but tell the loss detector when the independent T7 layer
            # has already confirmed an obstacle missing from the static map.
            # This prevents the red blocker from masquerading as kidnapping
            # without allowing the pose estimate to cherry-pick scan beams.
            localizer.update(
                odometry_pose, delta_motion, scan_points, grid,
                dynamic_obstacle_active=bool(dynamic_points_for_mcl),
            )
        mcl_pose = localizer.get_estimate()
        localization_state = (
            localizer.get_state() if localization_mode == "mcl" else "TRACKING"
        )
        mcl_diagnostics = localizer.get_debug_diagnostics()
        recovery_search_active = bool(mcl_diagnostics.get("recovery_active", False))
        refresh_count = int(mcl_diagnostics.get("recovery_global_refresh_count", 0))
        if refresh_count > last_global_refresh_count:
            print(
                f"[T5] Global LiDAR scan-match refresh #{refresh_count}: "
                f"{int(mcl_diagnostics.get('recovery_global_new_modes', 0))} "
                "total new alternatives considered this recovery; "
                "no pose is trusted until the usual convergence criteria pass.",
                flush=True,
            )
        last_global_refresh_count = refresh_count
        recovery_ambiguous = bool(mcl_diagnostics.get("recovery_ambiguous", False))
        # Reobserve the already-confirmed obstacle BEFORE evaluating whether
        # cautious navigation remains trustworthy. Previously this happened
        # only after the gate, so the first unexpected blocker scan could
        # revoke CAUTIOUS, discard its obstacle cells and strand the robot in
        # recovery turns even when its pose stayed accurate (seeds 1 and 3).
        provisional_observed_early = False
        if (not simple_dynamic_obstacle_mode
                and cautious_gate.active and localization_state == "LOCALIZING"
                and scan_points):
            current_hypotheses = localizer.get_recovery_hypotheses()
            consistent_pose = (last_cautious_route_pose is not None
                               and math.hypot(mcl_pose.x-last_cautious_route_pose[0],
                                              mcl_pose.y-last_cautious_route_pose[1]) <= 0.25)
            if consistent_pose and current_hypotheses:
                provisional_obstacles.observe(
                    scan_points, mcl_pose, fine_grid, robot.getTime(),
                    localization_state="TRACKING", motion_pose=odometry_pose,
                )
                provisional_observed_early = True
                filtered_score = occlusion_adjusted_lidar_score(
                    localizer, mcl_pose, scan_points, grid,
                    provisional_obstacles.active_world_points(robot.getTime()),
                )
                if filtered_score is not None:
                    mcl_diagnostics['cautious_occlusion_adjusted_score'] = filtered_score
        # The goal coordinates are supplied to the robot by the assignment.
        # They are *not* Supervisor truth. Near an intermediate destination,
        # close-wall scan endpoints can briefly disagree with the coarse MCL
        # map even when a previously stable pose follows encoder motion.
        # Allow a bounded continuation gate to identify this condition.
        current_goal_for_gate = route_manager.current_goal()
        if current_goal_for_gate is not None:
            mcl_diagnostics['cautious_current_goal_distance_m'] = math.hypot(
                mcl_pose.x - current_goal_for_gate[0],
                mcl_pose.y - current_goal_for_gate[1],
            )
        proximity_goals = []
        if route_manager.active_goal_index < len(goals) - 1:
            proximity_goals.append(route_manager.current_goal())
        if 0 < route_manager.active_goal_index < len(goals):
            proximity_goals.append(tuple(goals[route_manager.active_goal_index - 1]['position']))
        mcl_diagnostics['cautious_nearest_goal_distance_m'] = min(
            (math.hypot(mcl_pose.x - x, mcl_pose.y - y)
             for x, y in proximity_goals if x is not None),
            default=float('inf'),
        )
        cautious_navigation = cautious_gate.update(
            localization_state, mcl_diagnostics, localizer.get_recovery_hypotheses(),
            odometry_pose=odometry_pose,
            mapped_occlusion=(not simple_dynamic_obstacle_mode
                              and provisional_obstacles.active_count(robot.getTime()) > 0),
        )
        mcl_diagnostics['cautious_navigation_active'] = cautious_navigation
        mcl_diagnostics['cautious_navigation_reason'] = cautious_gate.reason
        mcl_diagnostics['cautious_goal_vicinity_grace'] = bool(
            cautious_navigation and cautious_gate.last_goal_vicinity_grace
        )
        # Use encoder travel, not changes in the MCL estimate, as evidence
        # that cautious routing reached a different physical viewpoint.
        if cautious_gate.active or cautious_gate.transition == "demoted":
            cautious_encoder_travel_m += abs(float(delta_motion[0]))
        if cautious_gate.transition == "entered":
            # Do not reuse provisional obstacles from an earlier, possibly
            # incorrect candidate pose.
            provisional_obstacles = fresh_provisional_obstacles()
            provisional_obstacle_announced = False
            cautious_encoder_travel_m = 0.0
            if active_recovery_enabled:
                recovery_motion.pause()
            else:
                recovery_motion.stop()
            if astar_enabled:
                route_manager.request_replan("PATH_INVALID")
            print("[T5] CAUTIOUS_NAVIGATION: one stable hypothesis dominates translated scans; "
                  "following A* at normal cruise speed with obstacle safety active. "
                  "This is NOT confirmed localization.", flush=True)
            logger.log_event(robot.getTime(), "CAUTIOUS_NAVIGATION_STARTED")
        elif cautious_gate.transition == "demoted":
            demoted_obstacle_count = provisional_obstacles.active_count(robot.getTime())
            # A provisional hypothesis is no longer trusted. Drop *all* map
            # obstacles tied to that coordinate frame immediately.
            provisional_obstacles = fresh_provisional_obstacles()
            provisional_obstacle_announced = False
            if astar_enabled:
                route_manager.request_replan("PATH_INVALID")
            if active_recovery_enabled:
                extra_actions = int(controller_config.get(
                    "localization_cautious_extra_recovery_actions", 8
                ))
                needed_distance = float(controller_config.get(
                    "localization_cautious_rearm_distance_m", 0.50
                ))
                if (recovery_continuations_used == 0
                        and cautious_encoder_travel_m >= needed_distance
                        and recovery_motion.extend_after_cautious_progress(extra_actions)):
                    recovery_continuations_used += 1
                recovery_motion.resume()
            cautious_encoder_travel_m = 0.0
            adjusted = mcl_diagnostics.get('cautious_occlusion_adjusted_score')
            adjusted_note = (f", wall_visible_score={adjusted:.3f}"
                             if adjusted is not None else "")
            print("[T5] Cautious localization became unreliable "
                  f"(scan_score={mcl_diagnostics.get('measurement_score', 0.0):.3f}"
                  f"{adjusted_note}, "
                  f"obstacle_cells={demoted_obstacle_count}, "
                  f"reason={cautious_gate.reason}). "
                  "Stopping route following; bounded exploration resumes if available.",
                  flush=True)
            logger.log_event(robot.getTime(), "CAUTIOUS_NAVIGATION_STOPPED")
        elif cautious_gate.transition == "promoted":
            provisional_obstacle_announced = False
            provisional_obstacles = fresh_provisional_obstacles()
            print("[T5] Cautious navigation promoted to verified TRACKING.", flush=True)
        estimate = select_localization_pose(
            odometry_pose,
            localizer,
            localization_mode,
        )
        if mapper is not None:
            mapping_config = config["mapping"]
            # Never accumulate geometry while kidnapped/localizing or while
            # cautiously pursuing a merely provisional MCL hypothesis.
            trusted_for_mapping = (localization_state == "TRACKING"
                                   and not cautious_navigation
                                   and localizer.get_confidence() >= float(
                                       mapping_config.get("min_mcl_confidence", 0.65)))
            # Map acquisition stays independent of T7 dynamic-memory planning. Reduce its
            # work independently of the full SLAM cadence and frozen MCL path.
            mapping_steps = max(1, int(mapping_config.get(
                "occupancy_update_every_steps", mapping_config.get("update_every_steps", 5))))
            if step_count % mapping_steps == 0:
                mapper.update(estimate, scan_points, trusted=trusted_for_mapping,
                              max_beams=int(mapping_config.get(
                                  "occupancy_max_update_beams",
                                  mapping_config.get("max_update_beams", 120))))
            if step_count % 8 == 0:
                map_popup.publish(
                    mapper, robot.getTime(), estimate, goals,
                    route=(route_manager.route[route_manager.route_index:]
                           if route_manager.state == "FOLLOW" else ()),
                    status=f"MCL occupancy mapping / {localization_state} / "
                           f"trusted={int(trusted_for_mapping)}",
                    interval_s=float(mapping_config.get("popup_refresh_interval_s", 1.5)),
                    dynamic_points=temporary_obstacles.active_world_points(robot.getTime()),
                    candidate_dynamic_points=temporary_obstacles.pending_world_points(robot.getTime()),
                    dynamic_ttl_s=None,
                    dynamic_cell_size_m=fine_grid.resolution,
                )
            if robot.getTime() - mapping_last_export_s >= float(
                    mapping_config.get("export_interval_s", 30.)):
                mapper.save(run_dir / "mapping", pose=estimate, goals=goals,
                            status=f"MCL mapping / {localization_state}")
                mapping_last_export_s = robot.getTime()

        if previous_estimate is not None:
            estimated_path_length_m += math.hypot(
                estimate.x - previous_estimate[0],
                estimate.y - previous_estimate[1],
            )
        previous_estimate = (estimate.x, estimate.y)

        # Start bounded exploratory motion in two cases:
        #   1. a TRACKING belief was lost after kidnapping; or
        #   2. global/uncertain-start localization has several live hypotheses.
        # Odometry supplies motion to MCL, while the recovery motion changes the
        # physical viewpoint so LiDAR can distinguish those hypotheses.
        start_lost_recovery = (
            localization_state == "LOST"
            and previous_localization_state != "LOST"
        )
        start_global_recovery = (
            initialization_mode == "global_free_space"
            and localization_state == "LOCALIZING"
            and recovery_search_active
            and not recovery_ambiguous
            and not recovery_motion.attempted
        )
        if (start_lost_recovery or start_global_recovery) and not recovery_motion.active:
            recovery_motion.start()

        if recovery_motion.active and (
            localization_state == "TRACKING" or not recovery_search_active
        ):
            recovery_motion.stop()

        # Task 3 state transitions use the MCL API rather than guessed public
        # attributes, which keeps logging correct after the T1/T2-3 merge.
        if localization_state != previous_localization_state:
            if localization_state == "LOST":
                logger.log_event(robot.getTime(), "LOCALIZATION_LOST")
                localization_loss_pending_recovery = True
            elif localization_state == "TRACKING" and localization_loss_pending_recovery:
                logger.log_event(robot.getTime(), "LOCALIZATION_RECOVERED")
                if astar_enabled:
                    route_manager.request_replan("LOCALIZATION_RECOVERED")
                localization_loss_pending_recovery = False
            previous_localization_state = localization_state

        # A provisional global-start estimate can be a few centimetres
        # displaced even when its particle cloud is compact. Approaching a
        # delivery goal more closely prevents the controller from skipping A
        # when the Supervisor's physical distance is just outside 0.20 m
        # (seed 3: 0.216 m at the premature A handoff). Normal TRACKING keeps
        # the original 0.10 m acceptance tolerance.
        regular_goal_tolerance_m = float(controller_config.get(
            "student_goal_acceptance_tolerance_m", 0.10))
        route_manager.goal_tolerance = student_goal_tolerance(
            regular_goal_tolerance_m, mcl_state=localization_state,
            cautious_active=cautious_navigation, diagnostics=mcl_diagnostics,
        )
        localization_ready = (
            (localization_state == "TRACKING" or cautious_navigation)
            and not recovery_motion.active
            and (not cautious_navigation or len(scan_points) >= 3)
        )

        # Goal handoff runs independently of waypoint-route bookkeeping and
        # dynamic-obstacle replanning. A Webots uncertain-start trace reached
        # Goal A to within 0.071 m, yet its exhausted A* route stayed on A.
        # Do not conflate "arrived at goal" with "trusted global pose": the
        # cautious bridge advances *intermediate* goals only, using an MCL-
        # evidence guard, and never changes the localizer's tracking state.
        # This runs before planning so a successful A -> B handoff can request
        # a fresh B route in the same control step.
        if astar_enabled and localization_ready and not mission_complete:
            prior_goal = route_manager.active_goal_index
            current_goal_xy = route_manager.current_goal()
            if current_goal_xy is not None:
                goal_distance_m = math.hypot(
                    current_goal_xy[0] - estimate.x,
                    current_goal_xy[1] - estimate.y,
                )
                if advance_intermediate_goal_if_ready(
                    route_manager, estimate,
                    localization_ready=localization_ready,
                    mcl_state=localization_state,
                    cautious_active=cautious_navigation,
                    initialization_mode=initialization_mode,
                    diagnostics=mcl_diagnostics,
                    number_of_goals=len(goals),
                ):
                    # Task 3's event vocabulary is fixed. Even an unconfirmed
                    # handoff is a controller-side GOAL_REACHED event; ground
                    # truth scoring remains solely the Supervisor's job.
                    logger.log_event(
                        robot.getTime(), "GOAL_REACHED",
                        details=str(goals[prior_goal].get("name", prior_goal)),
                    )
                    if localization_state != "TRACKING":
                        print(
                            f"[T5] Provisional goal {goals[prior_goal]['name']} "
                            "reached; following the next leg cautiously "
                            "(MCL still unconfirmed).", flush=True,
                        )
                    safety.reset_for_waypoint()
                    # A new leg must not inherit a stale cautious pose-jump
                    # anchor from the just-completed leg.
                    last_cautious_route_pose = None
                    last_goal_handoff_report = None
                    exhausted_goal_handoff.reset()
                elif goal_distance_m <= route_manager.goal_tolerance:
                    # A single event per goal documents the gate state if the
                    # robot is physically near an estimated goal but cannot
                    # safely hand it off; do not flood Webots console output.
                    report_key = (prior_goal, localization_state,
                                  bool(cautious_navigation))
                    if report_key != last_goal_handoff_report:
                        denial = provisional_goal_blockers(
                            mcl_state=localization_state,
                            cautious_active=cautious_navigation,
                            initialization_mode=initialization_mode,
                            diagnostics=mcl_diagnostics,
                            has_next_goal=prior_goal < len(goals) - 1,
                        ) if localization_state != "TRACKING" else ()
                        print(
                            f"[T5] Goal handoff held: "
                            f"goal={goals[prior_goal]['name']}; "
                            f"distance_m={goal_distance_m:.3f}; "
                            f"route={route_manager.route_index}/{route_manager.route_count}; "
                            f"cautious={int(bool(cautious_navigation))}; "
                            f"MCL={localization_state}; "
                            f"initial_global={int(bool(mcl_diagnostics.get('recovery_initial_global_start', False)))}; "
                            f"blocked_by={','.join(denial) or 'route_goal_tolerance_or_runtime_state'}; "
                            f"scan_score={float(mcl_diagnostics.get('measurement_score', 0.0)):.3f}",
                            flush=True,
                        )
                        last_goal_handoff_report = report_key

        if localization_ready:
            if localization_state == "TRACKING":
                recovery_motion.stop()
            if astar_enabled:
                now_s = robot.getTime()
                if avoidance_mode == "student_avoidance":
                    if localization_state == "TRACKING":
                        temporary_obstacles.observe(
                            scan_points, estimate, fine_grid, now_s,
                            localization_state="TRACKING",
                            motion_pose=odometry_pose,
                        )
                        if now_s - last_trusted_obstacle_debug_s >= 2.0:
                            trusted_points = temporary_obstacles.active_world_points(now_s)
                            if trusted_points:
                                last_trusted_obstacle_debug_s = now_s
                                try:
                                    xs = [point[0] for point in trusted_points]
                                    ys = [point[1] for point in trusted_points]
                                    with (run_dir / 'trusted_obstacle_debug.jsonl').open(
                                            'a', encoding='utf-8') as obstacle_debug:
                                        obstacle_debug.write(json.dumps({
                                            'time_s': round(now_s, 3),
                                            'estimated_pose': [round(estimate.x, 4),
                                                               round(estimate.y, 4),
                                                               round(estimate.theta, 4)],
                                            'confirmed_count': len(trusted_points),
                                            'bbox_m': [round(min(xs), 3), round(min(ys), 3),
                                                       round(max(xs), 3), round(max(ys), 3)],
                                            'confirmed_world_points': [
                                                [round(px, 3), round(py, 3)]
                                                for px, py in trusted_points[:160]
                                            ],
                                        }) + '\n')
                                except OSError:
                                    pass
                    elif cautious_navigation and not simple_dynamic_obstacle_mode:
                        # Provisional route only. This layer is reset if MCL
                        # changes its mind and never updates the trusted map.
                        # Avoid counting this scan twice if the confidence
                        # gate already refreshed the occluder evidence.
                        if not provisional_observed_early:
                            provisional_obstacles.observe(
                                scan_points, estimate, fine_grid, now_s,
                                localization_state="TRACKING", motion_pose=odometry_pose,
                            )
                        if (not provisional_obstacle_announced
                                and provisional_obstacles.active_count(now_s) > 0):
                            provisional_obstacle_announced = True
                            print("[T5/T7] Provisional LiDAR obstacle confirmed; "
                                  "cautious A* may replan around it. "
                                  "This does NOT modify the trusted map.", flush=True)
                active_obstacles = (provisional_obstacles if cautious_navigation
                                    else temporary_obstacles)
                # A low-rate map-only trace lets us distinguish a real red
                # blocker from wall returns projected into free space by an
                # uncertain MCL heading. This trace contains estimator and
                # robot LiDAR data only, never Supervisor ground truth.
                if (cautious_navigation and not simple_dynamic_obstacle_mode
                        and now_s - last_provisional_debug_s >= 2.0):
                    last_provisional_debug_s = now_s
                    confirmed_points = provisional_obstacles.active_world_points(now_s)
                    if confirmed_points:
                        try:
                            with (run_dir / 'provisional_obstacle_debug.jsonl').open(
                                    'a', encoding='utf-8') as obstacle_debug:
                                obstacle_debug.write(json.dumps({
                                    'time_s': round(now_s, 3),
                                    'estimated_pose': [round(estimate.x, 4),
                                                       round(estimate.y, 4),
                                                       round(estimate.theta, 4)],
                                    'confirmed_count': len(confirmed_points),
                                    'confirmed_world_points': [
                                        [round(px, 3), round(py, 3)]
                                        for px, py in confirmed_points[:140]
                                    ],
                                }) + '\n')
                        except OSError:
                            pass

                if cautious_navigation:
                    if last_cautious_route_pose is not None:
                        if math.hypot(
                            estimate.x-last_cautious_route_pose[0],
                            estimate.y-last_cautious_route_pose[1]
                        ) > 0.18:
                            route_manager.request_replan("PATH_INVALID")
                    last_cautious_route_pose = (estimate.x, estimate.y)
                else:
                    last_cautious_route_pose = None
                prior_point = route_manager.route_index
                route_manager.advance_route(estimate)
                if route_manager.route_index != prior_point:
                    safety.reset_for_waypoint()
                if route_manager.state == "COMPLETE":
                    mission_complete = True
                elif route_manager.state == "NO_PATH" and step_count >= next_plan_step:
                    route_manager.request_replan("PATH_INVALID")

                # As soon as newly confirmed LiDAR geometry blocks an existing
                # route, replan proactively instead of following its stale
                # target until emergency-stop distance. Static 0.20-m wall
                # inflation is unchanged; dynamic observations add to the map.
                if (avoidance_mode == "student_avoidance"
                        and (cautious_navigation, active_obstacles.version)
                            != last_checked_obstacle_version):
                    last_checked_obstacle_version = (cautious_navigation, active_obstacles.version)
                    if route_manager.state == "FOLLOW" and route_manager.route:
                        current_grid = active_obstacles.build_planning_grid(
                            fine_grid, inflation_radius_m=active_route_clearance_m,
                            time_s=now_s, start_xy=(estimate.x, estimate.y),
                            dynamic_inflation_radius_m=dynamic_clearance_m,
                        )
                        if not remaining_route_is_clear(
                            current_grid, (estimate.x, estimate.y),
                            route_manager.route, route_manager.route_index,
                        ):
                            route_manager.request_replan("BLOCKED")
                            logger.log_event(
                                now_s, "ROUTE_INVALIDATED",
                                details="confirmed dynamic obstacle intersects remaining route",
                            )
                        elif (localization_state == "TRACKING"
                              and now_s - last_shorter_route_check_s >= 8.0):
                            # The map may have *cleared* after a movable
                            # obstacle disappeared. An old upper detour can
                            # remain safe but needlessly long. Compare a
                            # freshly computed route with the remainder of
                            # the existing one: no fixed via points, corridor
                            # preference, or continuous A* replanning.
                            last_shorter_route_check_s = now_s
                            goal_xy = route_manager.current_goal()
                            if goal_xy is not None:
                                (alternative, alternative_status,
                                 _, _) = plan_adaptive_route(
                                    fine_grid, active_obstacles,
                                    (estimate.x, estimate.y), goal_xy,
                                    nominal_clearance_m=inflation_radius_m,
                                    narrow_clearance_m=narrow_clearance_m,
                                    dynamic_clearance_m=dynamic_clearance_m,
                                    time_s=now_s,
                                    minimum_saving_m=narrow_minimum_saving_m,
                                )
                                current_length = remaining_route_length(
                                    (estimate.x, estimate.y), route_manager.route,
                                    route_manager.route_index,
                                )
                                alternative_length = remaining_route_length(
                                    (estimate.x, estimate.y), alternative
                                )
                                if (alternative_status == SUCCESS
                                        and alternative_length + 0.60 < current_length
                                        and alternative_length < 0.85 * current_length):
                                    route_manager.request_replan("SHORTER_ROUTE")

                # A* is only entered on a route-manager transition, not each tick.
                if (not mission_complete and route_manager.needs_plan()
                        and blocked_route_retry.ready(now_s, route_manager.replan_reason)):
                    current_goal = route_manager.current_goal()
                    if current_goal is not None:
                        # Count actual A* attempts, not each LiDAR map edit.
                        # During a blocked-route retry pause the route remains
                        # invalid and no stale follower command is allowed.
                        blocked_route_retry.note_attempt(now_s)
                        reason = (
                            route_manager.replan_reason
                            if route_manager.replan_reason != "NONE"
                            else "initial_plan"
                        )
                        logger.log_event(now_s, "REPLAN_REQUEST", details=reason)
                        if avoidance_mode == "student_avoidance":
                            (planned_route, last_plan_status,
                             selected_clearance_m, planning_grid) = plan_adaptive_route(
                                fine_grid, active_obstacles,
                                (estimate.x, estimate.y), current_goal,
                                nominal_clearance_m=inflation_radius_m,
                                narrow_clearance_m=narrow_clearance_m,
                                dynamic_clearance_m=dynamic_clearance_m,
                                time_s=now_s,
                                minimum_saving_m=narrow_minimum_saving_m,
                            )
                        else:
                            planning_grid = fine_grid.inflated(inflation_radius_m)
                            planned_route, last_plan_status = plan_route_from_pose(
                                planning_grid, estimate, current_goal, route_spacing_m,
                            )
                            selected_clearance_m = inflation_radius_m
                        replan_count += 1
                        last_replan_reason = reason
                        if last_plan_status == SUCCESS:
                            route_manager.install_route(planned_route)
                            active_route_clearance_m = selected_clearance_m
                            safety.reset_for_waypoint()
                            next_plan_step = step_count
                            # Route events remain in student.csv on *every* replan.
                            # Avoid hundreds of near-identical Webots console lines.
                            goal_name = goals[route_manager.active_goal_index]['name']
                            if console_plan_limiter.should_print(
                                (goal_name, reason), now_s, interval_s=20.0
                            ):
                                print(
                                    f"[T6] A* {goal_name}: "
                                    f"{remaining_route_length((estimate.x, estimate.y), planned_route):.2f} m, "
                                    f"{len(planned_route)} points; "
                                    f"temporary cells={active_obstacles.active_count(now_s)}; "
                                    f"reason={reason}; clearance={selected_clearance_m:.3f}m",
                                    flush=True,
                                )
                        else:
                            route_manager.mark_no_path()
                            # Keep one current A* failure snapshot per map
                            # version/goal. No-path diagnoses become reproducible
                            # rather than guessing from the route display alone.
                            snapshot_key = (route_manager.active_goal_index,
                                            cautious_navigation,
                                            active_obstacles.version,
                                            last_plan_status)
                            if snapshot_key != last_failed_snapshot_key:
                                try:
                                    write_failed_plan_snapshot(
                                        run_dir, fine_grid, planning_grid,
                                        pose=estimate, goal=current_goal,
                                        reason=last_plan_status, time_s=now_s,
                                        dynamic_cells=active_obstacles.active_count(now_s),
                                        static_clearance_m=inflation_radius_m,
                                        dynamic_clearance_m=dynamic_clearance_m,
                                    )
                                except OSError as exc:
                                    print(f"[T7] Could not save blocked-route grid: {exc}", flush=True)
                                last_failed_snapshot_key = snapshot_key
                            next_plan_step = step_count + int(
                                controller_config.get("planner_retry_steps", 30)
                            )
                            logger.log_event(
                                now_s, "NO_PATH",
                                details=(f"{last_plan_status}:"
                                         f"{goals[route_manager.active_goal_index]['name']}"),
                            )

                route = list(route_manager.route)
                active_waypoint = route_manager.route_index
                mission_goal_index = route_manager.active_goal_index
            else:
                # Baseline/MCL-only follow the original fixed waypoints.
                previous_active_waypoint = active_waypoint
                while (
                    active_waypoint < len(route)
                    and follower.distance_to(estimate, route[active_waypoint])
                    <= controller_config["waypoint_tolerance_m"]
                ):
                    active_waypoint += 1
                if active_waypoint != previous_active_waypoint:
                    safety.reset_for_waypoint()
                if mission_goal_index < len(goals):
                    current_goal = tuple(goals[mission_goal_index]["position"])
                    if (follower.distance_to(estimate, current_goal)
                            <= config["evaluation"]["position_goal_tolerance_m"]):
                        reached_goal = goals[mission_goal_index]
                        mission_goal_index += 1
                        logger.log_event(
                            robot.getTime(), "GOAL_REACHED",
                            details=str(reached_goal.get("name", mission_goal_index)),
                        )

        if not localization_ready:
            # Never follow a route on a stale or ambiguous pose.  During global
            # start or kidnapped recovery, the bounded motion gathers new views.
            linear_speed = 0.0
            angular_speed = 0.0
            minimum_front = min(
                (
                    math.hypot(x, y)
                    for x, y in scan_points
                    if x > 0.0 and abs(y) <= 0.20
                ),
                default=float("inf"),
            )
            if recovery_motion.active:
                (
                    linear_speed,
                    angular_speed,
                    minimum_front,
                    controller_state,
                ) = recovery_motion.command(
                    scan_points,
                    localized=localization_state == "TRACKING",
                    **({
                        "hypotheses": localizer.get_recovery_hypotheses(),
                        "occupancy_grid": grid,
                        "safety_grid": active_safety_grid,
                        "delta_motion": delta_motion,
                        # Only choose probing motions when *scan agreement*
                        # has not separated the remaining map hypotheses.
                        # Never use this heuristic to declare TRACKING.
                        "scan_tied_alternatives": (
                            recovery_search_active
                            and int(mcl_diagnostics.get("recovery_hypothesis_count", 0)) >= 2
                            and int(mcl_diagnostics.get("recovery_observation_count", 0)) >= 5
                            and float(mcl_diagnostics.get("recovery_translation_m", 0.0)) >= 0.2
                            and float(mcl_diagnostics.get("measurement_score", 0.0)) >= 0.70
                            and float(mcl_diagnostics.get("recovery_competitor_score_margin")
                                      if mcl_diagnostics.get("recovery_competitor_score_margin") is not None
                                      else 1.0) < 0.05
                        ),
                    } if active_recovery_enabled else {}),
                )
            else:
                controller_state = f"localization_{localization_state.lower()}"
                if active_recovery_enabled and recovery_motion.stop_reason:
                    controller_state = "localization_active_exhausted"
                if not recovery_motion.attempted:
                    turn_speed = float(
                        controller_config.get(
                            "localization_recovery_turn_speed_rad_s", 0.35
                        )
                    )
                    turn_phase = (step_count // 90) % 2
                    angular_speed = turn_speed if turn_phase == 0 else -turn_speed
            if active_recovery_enabled:
                notice = recovery_motion.consume_notice()
                if notice:
                    print(notice, flush=True)
        elif mission_complete or (
            not astar_enabled and active_waypoint >= len(route)
        ):
            linear_speed = 0.0
            angular_speed = 0.0
            minimum_front = min(
                (math.hypot(x, y) for x, y in scan_points),
                default=float("inf"),
            )
            mission_complete = True
            controller_state = "complete"
            safety.state = "inactive"
            safety.turn_direction = 0.0
            follower.last_distance = 0.0
            follower.last_heading_error = 0.0
        elif astar_enabled and not route:
            linear_speed = 0.0
            angular_speed = 0.0
            minimum_front = min(
                (math.hypot(x, y) for x, y in scan_points),
                default=float("inf"),
            )
            controller_state = (
                "waiting_for_blocked_route_retry"
                if route_manager.needs_plan() and route_manager.replan_reason == "BLOCKED"
                else "waiting_for_path" if last_plan_status == "NO_PATH"
                else "waiting_for_start_clearance" if last_plan_status == "INVALID_START"
                else f"planner_{last_plan_status.lower()}"
            )
        elif active_waypoint >= len(route):
            linear_speed = 0.0
            angular_speed = 0.0
            minimum_front = min(
                (math.hypot(x, y) for x, y in scan_points),
                default=float("inf"),
            )
            controller_state = "route_waiting"
            # Secondary, time-confirmed handoff for an exhausted route at an
            # intermediate goal during unknown-start cautious navigation.
            # This is intentionally downstream of the ordinary goal check:
            # the uploaded Webots trace reached A, then remained here despite
            # satisfying the localizer's own provisional gate.  Do not change
            # the MCL state or permit this exception for kidnapped recovery.
            if exhausted_goal_handoff.update(
                    route_manager, estimate, now_s=robot.getTime(),
                    mcl_state=localization_state,
                    cautious_active=cautious_navigation,
                    initialization_mode=initialization_mode,
                    diagnostics=mcl_diagnostics, number_of_goals=len(goals)):
                completed = route_manager.active_goal_index - 1
                logger.log_event(robot.getTime(), "GOAL_REACHED",
                                 details=str(goals[completed].get("name", completed)))
                print(f"[T5] Exhausted-route provisional goal "
                      f"{goals[completed]['name']} confirmed after sustained "
                      "arrival; moving to next goal (MCL still unconfirmed).",
                      flush=True)
                mission_goal_index = route_manager.active_goal_index
                route = []
                active_waypoint = 0
                safety.reset_for_waypoint()
                last_cautious_route_pose = None
                controller_state = "provisional_goal_handoff"
            elif (localization_state == "LOCALIZING"
                  and cautious_navigation
                  and initialization_mode == "global_free_space"
                  and route_manager.current_goal() is not None):
                # Persist an exact refusal reason in the *normal* telemetry
                # stream even if Webots or its console is closed early.
                current = route_manager.current_goal()
                distance = math.hypot(estimate.x-current[0],
                                      estimate.y-current[1])
                if distance <= 0.20 and step_count % 100 == 0:
                    print(f"[T5] Waiting at goal {goals[route_manager.active_goal_index]['name']}: "
                          f"estimated_distance={distance:.3f}m; "
                          f"target_tolerance={route_manager.goal_tolerance:.3f}m; "
                          f"handoff={exhausted_goal_handoff.reason}", flush=True)
                    # Persist a small diagnostic separate from the fixed T3
                    # CSV contract. It survives an interrupted Webots console
                    # and contains only estimator evidence, never truth.
                    try:
                        with (run_dir / "goal_handoff_debug.jsonl").open(
                                "a", encoding="utf-8") as handoff_log:
                            handoff_log.write(json.dumps({
                                "time_s": robot.getTime(),
                                "goal": goals[route_manager.active_goal_index]["name"],
                                "estimated_distance_m": round(distance, 5),
                                "goal_tolerance_m": route_manager.goal_tolerance,
                                "reason": exhausted_goal_handoff.reason,
                                "mcl_state": localization_state,
                                "cautious_active": cautious_navigation,
                                "initialization_mode": initialization_mode,
                                "recovery_active": bool(mcl_diagnostics.get("recovery_active", False)),
                                "scan_score": float(mcl_diagnostics.get("measurement_score", 0.0)),
                                "top_hypothesis_probability": float(mcl_diagnostics.get("top_hypothesis_probability", 0.0)),
                            }) + "\n")
                    except OSError:
                        pass
        else:
            linear_speed, angular_speed = follower.command(
                estimate,
                route[active_waypoint],
            )
            # CAUTIOUS is an *estimate-confidence* state, not a drive-speed
            # restriction. Use the normal follower command in both TRACKING and
            # CAUTIOUS. Real obstacles still pass through SafetyLayer below and
            # close-range steering/turning retains the follower's speed limits.
            # Keep the same physical narrow-passage speed limit for both states.
            if (not bool(controller_config.get("max_speed_when_traveling", False))
                    and astar_enabled and active_route_clearance_m < inflation_radius_m):
                linear_speed = min(linear_speed, float(controller_config.get(
                    "narrow_passage_max_speed_m_s", 0.055
                )))
            if avoidance_mode == "student_avoidance":
                linear_speed, angular_speed, minimum_front = safety.filter_command(
                    linear_speed, angular_speed, scan_points,
                    pose=estimate, target=route[active_waypoint],
                    time_s=robot.getTime(),
                )
            else:
                linear_speed, angular_speed, minimum_front = safety.filter_command(
                    linear_speed, angular_speed, scan_points,
                )
            if cautious_navigation:
                controller_state = "cautious_" + follower.state
            else:
                controller_state = follower.state

        if active_recovery_enabled:
            mcl_diagnostics.update(recovery_motion.get_debug_diagnostics())

        # Only confirmed dynamic obstacles may trigger T7 route replanning.
        if astar_enabled and avoidance_mode == "student_avoidance":
            confirmed_obstacle = (provisional_obstacles if cautious_navigation
                                  else temporary_obstacles).active_count(robot.getTime()) > 0
            if route_manager.state == "FOLLOW" and safety.consider_blocked_replan(
                localization_state, confirmed_obstacle, time_s=robot.getTime()
            ):
                route_manager.request_replan("BLOCKED")
                # Stop immediately: the follower target is stale as soon as
                # Task 6 invalidates the route (rather than waiting a tick).
                route = []
                active_waypoint = 0
                linear_speed = 0.0
                angular_speed = 0.0
                controller_state = "route_replan_blocked"
                safety.clear_replan_request()
        elif safety.state == "blocked" and previous_safety_state != "blocked":
            logger.log_event(robot.getTime(), "REPLAN_REQUEST", details="blocked")
        previous_safety_state = safety.state

        left_speed, right_speed = unicycle_to_wheels(
            linear_speed,
            angular_speed,
            robot_config["wheel_radius_m"],
            robot_config["effective_track_width_m"],
            robot_config["max_wheel_speed_rad_s"],
        )
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)

        if step_count % controller_config["display_update_steps"] == 0:
            visualizer.draw(
                estimate,
                scan_points,
                route,
                goals,
                active_waypoint,
                localization_mode,
                controller_state,
                safety.state,
                route_version=(route_manager.route_version if astar_enabled else route_version),
                planning_mode=planning_mode,
                route_active=localization_ready and not mission_complete,
                particles=localizer.particles if localization_mode == "mcl" else (),
                hypotheses=(localizer.get_recovery_hypotheses()
                            if localization_mode == "mcl" else ()),
                localization_state=localization_state,
                confidence=(localizer.get_confidence()
                            if localization_mode == "mcl" else None),
                cautious_navigation=cautious_navigation,
            )

        if step_count % controller_config["telemetry_period_steps"] == 0:
            diagnostics = {
                "active_goal": (
                    goals[mission_goal_index]["name"]
                    if mission_goal_index < len(goals)
                    else "HOME"
                ),
                "route_index": active_waypoint,
                "route_count": len(route),
                "route_version": route_manager.route_version if astar_enabled else route_version,
                "replan_count": replan_count,
                "replan_reason": last_replan_reason,
                "avoidance_state": safety.state,
                "temporary_obstacle_count": (
                    (provisional_obstacles if cautious_navigation
                     else temporary_obstacles).active_count(robot.getTime())
                    if avoidance_mode == "student_avoidance" else 0
                ),
                "mcl_state": localization_state,
                "navigation_mode": (
                    "CAUTIOUS" if cautious_navigation else
                    "TRACKING" if localization_state == "TRACKING" else "LOCALIZING"
                ),
                "mcl_confidence": localizer.get_confidence(),
                "mcl_ess": mcl_diagnostics.get("ess", ""),
                "particle_position_spread_m": mcl_diagnostics.get(
                    "position_spread_m", ""
                ),
                "particle_heading_spread_rad": mcl_diagnostics.get(
                    "heading_spread_rad", ""
                ),
                "estimated_x_m": estimate.x,
                "estimated_y_m": estimate.y,
                "estimated_heading_rad": estimate.theta,
                "estimated_path_length_m": estimated_path_length_m,
                "mission_complete": int(mission_complete),
                "goals_reached": mission_goal_index,
                "home_error_m": follower.distance_to(
                    estimate,
                    tuple(waypoints_data["home"]["position"]),
                ),
                "collision_episodes": "",
            }
            logger.write(robot.getTime(), diagnostics)
            telemetry = {
                "run_id": run_dir.name,  # Supervisor joins this session; no truth returned.
                "time": robot.getTime(),
                "estimate": list(estimate.as_tuple()),
                "active_waypoint": active_waypoint,
                "mission_goal_index": mission_goal_index,
                "minimum_lidar_range": (
                    minimum_front if math.isfinite(minimum_front) else None
                ),
                "mission_complete": mission_complete,
                "mode": localization_mode,
                "planning_mode": planning_mode,
                "experiment_method": experiment_method,
                "planner_status": last_plan_status,
                "commanded_linear_speed": linear_speed,
                "commanded_angular_speed": angular_speed,
                "left_wheel_speed": left_speed,
                "right_wheel_speed": right_speed,
                "left_encoder_rad": left_encoder_value,
                "right_encoder_rad": right_encoder_value,
                "lidar_point_count": len(scan_points),
                "controller_state": controller_state,
                "safety_state": safety.state,
                "escape_turn_direction": safety.turn_direction,
                "distance_to_waypoint": follower.last_distance,
                "heading_error_to_waypoint": follower.last_heading_error,
            }
            emitter.send(json.dumps(telemetry).encode("utf-8"))

        hypotheses = localizer.get_recovery_hypotheses()
        debug_logger.write(
            robot.getTime(),
            mcl_pose,
            localizer.get_state(),
            localizer.get_confidence(),
            mcl_diagnostics,
            hypotheses,
        )
        if step_count % 20 == 0:
            debug_logger.flush()

        if mission_complete and not mission_complete_logged:
            logger.log_event(robot.getTime(), "MISSION_COMPLETE")
            mission_complete_logged = True

    if mapper is not None:
        mapper.save(run_dir / "mapping", pose=estimate, goals=goals,
                    status="MCL occupancy mapping final")
        if map_popup is not None:
            map_popup.publish(mapper, robot.getTime(), estimate, goals,
                              status="MCL occupancy mapping final", final=True,
                              dynamic_points=temporary_obstacles.active_world_points(robot.getTime()),
                              dynamic_ttl_s=temporary_obstacles.ttl_s,
                              dynamic_cell_size_m=fine_grid.resolution)
            map_popup.close()
    logger.close()
    debug_logger.close()


if __name__ == "__main__":
    try:
        main()
    except BaseException as exc:
        _record_fatal_controller_error(exc)
        raise
