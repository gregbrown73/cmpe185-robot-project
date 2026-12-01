"""Webots full-SLAM extension: A -> B -> C -> HOME on a learned-only map.

An unknown map starts at the configured HOME pose/heading. Localization and navigation do NOT use a provided static map or Supervisor
APIs. The Webots student Display may load a static backdrop solely to match
the original diagnostic display requested for demonstrations. The SLAM pose,
mapper, frontier search and A* route use the learned grid only.
"""
from __future__ import annotations

import json
import math
import os

from experiment_logging import StudentRunLogger
from console_output import ConsoleRateLimiter
from map_popup import MapPopupPublisher
from navigation import SafetyLayer, WaypointFollower, unicycle_to_wheels
from odometry import DifferentialDriveOdometry
from planning import remaining_route_is_clear, plan_world_path, SUCCESS
from run_storage import create_run_directory
from slam import ScanMatchingSLAM
from slam_navigation import LearnedMapNavigator
from visualization import DisplayVisualizer


def run_slam_mission(config, waypoints_data, project_root, robot_class):
    robot = robot_class()
    time_step = int(robot.getBasicTimeStep())
    rc = config['robot']
    cc = config['controller']
    mc = config['mapping']
    first = tuple(float(v) for v in config['coordinate_frame']['initial_pose'])
    # The configured HOME pose is the initial anchor, never Supervisor truth.
    home = tuple(float(v) for v in waypoints_data['home']['position'])
    if math.hypot(first[0] - home[0], first[1] - home[1]) > 1e-6:
        raise ValueError('SLAM requires the configured initial pose at HOME')
    bounds = mc.get('bounds_m', [-4., -3., 4., 3.])
    resolution = float(mc.get('resolution_m', 0.05))
    left_motor = robot.getDevice('left wheel motor')
    right_motor = robot.getDevice('right wheel motor')
    left_encoder = robot.getDevice('left wheel sensor')
    right_encoder = robot.getDevice('right wheel sensor')
    lidar = robot.getDevice('lidar')
    emitter = robot.getDevice('emitter')
    try:
        display = robot.getDevice('student display')
    except (KeyError, AttributeError):
        # Synthetic offline robot adapters may not implement Display.
        display = None
    for motor in (left_motor, right_motor):
        motor.setPosition(float('inf'))
        motor.setVelocity(0.)
        if float(rc.get('motor_acceleration_rad_s2', -1.)) > 0:
            motor.setAcceleration(float(rc['motor_acceleration_rad_s2']))
    left_encoder.enable(time_step)
    right_encoder.enable(time_step)
    lidar.enable(time_step)
    lidar.enablePointCloud()

    odometry = DifferentialDriveOdometry(rc['wheel_radius_m'], rc['effective_track_width_m'], first)
    slam = ScanMatchingSLAM(first, bounds=bounds, resolution=resolution,
                            lidar_max_range=config['localization']['lidar_max_range_m'],
                            update_every=int(mc.get('update_every_steps', 5)),
                            correct_every=int(mc.get('correct_every_steps', 10)))
    navigator = LearnedMapNavigator(float(mc.get('slam_clearance_m', 0.12)))
    # DISPLAY-ONLY reference backdrop, requested for comparison with the
    # existing student display. Localization, SLAM, and the route planner
    # remain on the learned map; no reference-grid object enters those paths.
    display_grid = slam.mapper.occupancy_grid()
    if display is not None:
        reference_file = project_root / 'maps' / 'building_map_fine.yaml'
        if reference_file.exists():
            from occupancy_grid import OccupancyGrid
            display_grid = OccupancyGrid.from_files(reference_file)
    visualizer = DisplayVisualizer(display, display_grid) if display is not None else None
    follower = WaypointFollower(rc['cruise_speed_m_s'], cc['waypoint_slowdown_distance_m'],
                                cc['minimum_drive_speed_m_s'], cc['rotate_enter_heading_error_rad'],
                                cc['rotate_exit_heading_error_rad'], cc['heading_gain'],
                                cc['maximum_angular_speed_rad_s'],
                                bool(cc.get('max_speed_when_traveling', False)))
    safety = SafetyLayer(cc['emergency_stop_distance_m'], cc['emergency_release_distance_m'],
                         cc['avoidance_distance_m'], cc['emergency_turn_speed_rad_s'],
                         cc['emergency_minimum_turn_steps'], cc['emergency_clear_steps'],
                         cc['escape_forward_speed_m_s'], cc['escape_forward_steps'],
                         cc['maximum_recoveries_per_waypoint'],
                         control_period_s=time_step / 1000., student_avoidance=True)
    goals = list(waypoints_data['delivery_goals'])
    goals.append({'name': 'HOME', 'position': waypoints_data['home']['position']})
    run_dir = create_run_directory(project_root)
    popup = MapPopupPublisher(run_dir / 'mapping', enabled=mc.get('popup_enabled', True),
                              title='CMPE185 Learned Map - SLAM')
    popup.launch()
    logger = StudentRunLogger(run_dir / 'student.csv', experiment_method='slam_extension',
                              scenario_name=os.environ.get('CMPE185_AUTO_SCENARIO', 'slam_demo'),
                              trial_number=int(config.get('experiment', {}).get('trial_number', 1)),
                              random_seed=int(config.get('experiment', {}).get('random_seed', 185)),
                              configuration=config)
    print('[SLAM] Learned-map mission (no reference map): HOME -> A -> B -> C -> HOME', flush=True)
    print(f'[SLAM] Run folder: {run_dir}', flush=True)
    goal_idx = 0
    console_plan_limiter = ConsoleRateLimiter()
    route = []
    route_index = 0
    route_version = 0
    replan_count = 0
    latest_status = 'INITIALIZING'
    last_plan_s = -1e5
    last_plan_map_version = -1
    last_route_progress_s = 0.
    last_progress_position = first[:2]
    step_count = 0
    mission_complete = False
    mission_complete_logged = False
    last_pose_xy = None
    estimated_path_length = 0.
    no_path_rotations = 0
    last_no_path_turn_step = 0
    last_export_s = -1e5
    min_goal_tolerance = float(config['evaluation']['position_goal_tolerance_m'])
    try:
        while robot.step(time_step) != -1:
            step_count += 1
            left_value = left_encoder.getValue()
            right_value = right_encoder.getValue()
            _, delta = odometry.update(left_value, right_value)
            from coordinate_frames import lidar_point_to_robot_xy
            scan = []
            for point in lidar.getPointCloud():
                xy = lidar_point_to_robot_xy(point.x, point.y, point.z)
                if xy is not None:
                    scan.append(xy)
            pose = slam.update(delta, scan)
            now = robot.getTime()
            if last_pose_xy is not None:
                estimated_path_length += math.hypot(pose.x-last_pose_xy[0], pose.y-last_pose_xy[1])
            last_pose_xy = (pose.x, pose.y)

            if goal_idx < len(goals):
                current_goal = tuple(goals[goal_idx]['position'])
                if math.hypot(pose.x-current_goal[0], pose.y-current_goal[1]) <= min_goal_tolerance:
                    logger.log_event(now, 'GOAL_REACHED', details=goals[goal_idx]['name'])
                    print(f'[SLAM] Goal {goals[goal_idx]["name"]} reached', flush=True)
                    goal_idx += 1
                    route = []
                    route_index = 0
                    safety.reset_for_waypoint()
            if goal_idx >= len(goals):
                mission_complete = True
            else:
                current_goal = tuple(goals[goal_idx]['position'])

            if route:
                while (route_index < len(route) and
                       math.hypot(pose.x-route[route_index][0], pose.y-route[route_index][1])
                       <= float(cc['waypoint_tolerance_m'])):
                    route_index += 1
                if route_index >= len(route):
                    route = []
                    route_index = 0

            # Plan on newly discovered space, but COMMIT to a safe frontier.
            # Replacing a still-valid route every 8 seconds used to send the
            # robot back and forth at the divider before reaching goal B.
            if not mission_complete and now - last_plan_s >= 2.0:
                raw, safe = navigator.build_grid(slam.mapper, clearance_m=navigator.active_clearance_m)
                invalidated = (bool(route) and not remaining_route_is_clear(
                    safe, (pose.x, pose.y), route, route_index))
                if invalidated:
                    route = []
                    route_index = 0
                    logger.log_event(now, 'ROUTE_INVALIDATED', details='learned map changed')
                want_plan = (not route or invalidated)
                if not want_plan and navigator.target_kind == 'FRONTIER' and now-last_plan_s >= 10.:
                    # Switch to a genuine GOAL path as soon as the learned
                    # free region connects to it, not before.
                    goal_cell = safe.world_to_cell(*current_goal)
                    if not safe.occupied(*goal_cell):
                        direct, direct_status = plan_world_path(safe, (pose.x, pose.y), current_goal)
                        if direct_status == SUCCESS:
                            want_plan = True
                # A physically stuck robot still needs a route reset. Replan
                # based on progress instead of on a blind fixed timer.
                if math.hypot(pose.x-last_progress_position[0], pose.y-last_progress_position[1]) >= 0.15:
                    last_route_progress_s = now
                    last_progress_position = (pose.x, pose.y)
                if route and now - last_route_progress_s >= 35.:
                    want_plan = True
                    navigator.record_stalled_target()
                    last_route_progress_s = now
                    last_progress_position = (pose.x, pose.y)
                if want_plan:
                    proposed, status = navigator.plan(
                        slam.mapper, (pose.x, pose.y), current_goal)
                    last_plan_s = now
                    last_plan_map_version = slam.mapper.version
                    latest_status = status
                    replan_count += 1
                    if proposed:
                        route = proposed
                        route_index = 0
                        route_version += 1
                        last_route_progress_s = now
                        last_progress_position = (pose.x, pose.y)
                        safety.reset_for_waypoint()
                        logger.log_event(now, 'REPLAN_REQUEST', details=status)
                        # Keep every replanning event in student.csv; throttle
                        # repetitive frontier/goal-route console status only.
                        goal_name = goals[goal_idx]['name']
                        if console_plan_limiter.should_print(
                            (goal_name, status), now, interval_s=30.0
                        ):
                            print(f'[SLAM] {goal_name}: {status}, {len(route)} points, '
                                  f'known cells={slam.mapper.known_count()}', flush=True)
                    else:
                        logger.log_event(now, 'NO_PATH', details=status)

            front = min((math.hypot(x, y) for x, y in scan if x > 0 and abs(y) <= .15),
                        default=float('inf'))
            if mission_complete:
                v, w, controller_state = 0., 0., 'complete'
            elif route and route_index < len(route):
                v, w = follower.command(pose, route[route_index])
                # Conservative unknown-space navigation. The safety layer
                # handles immediate LiDAR obstacles independent of grid cells.
                v = min(v, float(mc.get('slam_max_speed_m_s', 0.065)))
                v, w, front = safety.filter_command(
                    v, w, scan, pose=pose, target=route[route_index], time_s=now)
                controller_state = 'slam_' + follower.state
            else:
                # No observed-free route yet: slowly scan 360 degrees to fill
                # gaps instead of driving blindly across unknown cells.
                v, w = 0., 0.25
                controller_state = 'slam_scanning_for_frontier'
                if step_count - last_no_path_turn_step > 180:
                    no_path_rotations += 1
                    last_no_path_turn_step = step_count
            left_speed, right_speed = unicycle_to_wheels(
                v, w, rc['wheel_radius_m'], rc['effective_track_width_m'], rc['max_wheel_speed_rad_s'])
            left_motor.setVelocity(left_speed)
            right_motor.setVelocity(right_speed)

            if step_count % int(cc.get('telemetry_period_steps', 1)) == 0:
                logger.write(now, {
                    'active_goal': goals[min(goal_idx, len(goals)-1)]['name'],
                    'route_index': route_index, 'route_count': len(route),
                    'route_version': route_version, 'replan_count': replan_count,
                    'replan_reason': latest_status, 'avoidance_state': safety.state,
                    'mcl_state': slam.status, 'navigation_mode': 'SLAM',
                    'estimated_x_m': pose.x, 'estimated_y_m': pose.y,
                    'estimated_heading_rad': pose.theta,
                    'estimated_path_length_m': estimated_path_length,
                    'mission_complete': int(mission_complete), 'goals_reached': goal_idx,
                    'home_error_m': math.hypot(pose.x-home[0], pose.y-home[1]),
                })
                telemetry = {
                    'run_id': run_dir.name, 'time': now, 'estimate': list(pose.as_tuple()),
                    'active_waypoint': route_index, 'mission_goal_index': goal_idx,
                    'minimum_lidar_range': front if math.isfinite(front) else None,
                    'mission_complete': mission_complete, 'mode': 'slam',
                    'planning_mode': 'learned_map_frontier_astar',
                    'experiment_method': 'slam_extension', 'planner_status': latest_status,
                    'commanded_linear_speed': v, 'commanded_angular_speed': w,
                    'left_wheel_speed': left_speed, 'right_wheel_speed': right_speed,
                    'left_encoder_rad': left_value, 'right_encoder_rad': right_value,
                    'lidar_point_count': len(scan), 'controller_state': controller_state,
                    'safety_state': safety.state, 'escape_turn_direction': safety.turn_direction,
                    'distance_to_waypoint': follower.last_distance,
                    'heading_error_to_waypoint': follower.last_heading_error,
                }
                emitter.send(json.dumps(telemetry).encode('utf-8'))

            if now - last_export_s >= float(mc.get('export_interval_s', 30.)):
                slam.mapper.save(run_dir / 'mapping', basename='learned_map',
                                 pose=pose, goals=goals, route=route[route_index:],
                                 status=f'SLAM: {latest_status}', include_csv=True)
                last_export_s = now
            if visualizer is not None and step_count % max(1, int(cc.get('display_update_steps', 4)) * 3) == 0:
                visualizer.draw(pose, scan, route, goals, route_index, 'slam',
                                controller_state, safety.state, route_version=route_version,
                                planning_mode='astar', route_active=not mission_complete)
            if step_count % 8 == 0 or mission_complete and not mission_complete_logged:
                popup.publish(slam.mapper, now, pose, goals, route[route_index:],
                              f'SLAM {latest_status} / Goal {min(goal_idx+1, len(goals))}/4 '
                              f'/ scan matches {slam.corrections}',
                              interval_s=float(mc.get('popup_refresh_interval_s', 1.5)),
                              dynamic_points=slam.mapper.dynamic_world_points(),
                              dynamic_cell_size_m=slam.mapper.resolution,
                              final=mission_complete and not mission_complete_logged)
            if mission_complete and not mission_complete_logged:
                mission_complete_logged = True
                logger.log_event(now, 'MISSION_COMPLETE')
                print('[SLAM] Full learned-map mission complete', flush=True)
    finally:
        left_motor.setVelocity(0.)
        right_motor.setVelocity(0.)
        slam.mapper.save(run_dir / 'mapping', pose=slam.pose, goals=goals,
                         route=route[route_index:], status=latest_status)
        logger.close()
        popup.close()
