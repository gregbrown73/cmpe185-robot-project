"""Instructor-side ground-truth logger and controlled test perturbations."""

from __future__ import annotations

import csv
import json
import math
import os
import sys
from datetime import datetime
from pathlib import Path

from controller import Keyboard, Supervisor


PROJECT_ROOT = Path(__file__).resolve().parents[2]
STARTER_DIR = PROJECT_ROOT / "controllers" / "project_starter"
sys.path.insert(0, str(STARTER_DIR))

from run_storage import directory_from_run_id  # noqa: E402
from coordinate_frames import (  # noqa: E402
    is_non_floor_contact,
    project_pose_from_webots,
    webots_pose_from_project,
)


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class EvaluationSupervisor:
    FIELDNAMES = [
        "time_s",
        "gt_x_m",
        "gt_y_m",
        "gt_theta_rad",
        "est_x_m",
        "est_y_m",
        "est_theta_rad",
        "position_error_m",
        "heading_error_rad",
        "mission_goal_index",
        "goals_reached_ground_truth",
        "active_waypoint",
        "minimum_lidar_range_m",
        "lidar_point_count",
        "controller_state",
        "safety_state",
        "escape_turn_direction",
        "distance_to_waypoint_m",
        "heading_error_to_waypoint_rad",
        "commanded_linear_speed_m_s",
        "commanded_angular_speed_rad_s",
        "left_encoder_rad",
        "right_encoder_rad",
        "left_wheel_speed_rad_s",
        "right_wheel_speed_rad_s",
        "contact_now",
        "collision_episodes",
        "ground_truth_path_length_m",
        "mission_complete_reported",
        "mode",
        "auto_scenario",
        "auto_blocker_state",
    ]

    def __init__(self) -> None:
        self.supervisor = Supervisor()
        self.time_step = int(self.supervisor.getBasicTimeStep())
        self.robot_node = self.supervisor.getFromDef("STUDENT_ROBOT")
        self.floor_node = self.supervisor.getFromDef("FLOOR")
        self.block_node = self.supervisor.getFromDef("DYNAMIC_BLOCK")
        if self.robot_node is None or self.floor_node is None or self.block_node is None:
            raise RuntimeError("Required DEF nodes are missing from the world")

        self.robot_node.enablePoseTracking(self.time_step)
        self.robot_node.enableContactPointsTracking(self.time_step, True)
        self.floor_id = self.floor_node.getId()
        self.receiver = self.supervisor.getDevice("evaluation receiver")
        self.receiver.enable(self.time_step)
        self.keyboard = self.supervisor.getKeyboard()
        self.keyboard.enable(self.time_step)

        self.config = json.loads((PROJECT_ROOT / "config" / "project_config.json").read_text(encoding="utf-8"))
        self.waypoints = json.loads((PROJECT_ROOT / "maps" / "waypoints.json").read_text(encoding="utf-8"))
        goal_lookup = {goal["name"]: goal["position"] for goal in self.waypoints["delivery_goals"]}
        goal_lookup["HOME"] = self.waypoints["home"]["position"]
        self.required_goals = [goal_lookup[name] for name in self.waypoints["required_goal_order"]]

        self.latest_telemetry: dict = {}
        self.last_telemetry_receive_time: float | None = None
        self.controller_telemetry_timeout_s = float(
            os.environ.get("CMPE185_CONTROLLER_TELEMETRY_TIMEOUT_S", "2.0")
        )
        self.collision_episodes = 0
        self.contact_previous = False
        self.last_collision_time = -float("inf")
        self.previous_position: tuple[float, float] | None = None
        self.path_length = 0.0
        self.goals_reached = 0
        self.step_count = 0
        self.completed_message_printed = False
        self.log_handle = None
        self.log_writer = None
        self.run_directory = None
        self.log_sequence = 0
        self.auto_scenario = os.environ.get("CMPE185_AUTO_SCENARIO", "").strip().lower()
        self.auto_duration_s = float(os.environ.get("CMPE185_AUTO_DURATION_S", "0") or 0.0)
        self.auto_kidnap_time_s = float(
            os.environ.get("CMPE185_AUTO_KIDNAP_TIME_S", "20.0") or 20.0
        )
        self.auto_action_done = False
        self.auto_actual_kidnap_time_s = None
        self.auto_blocker_state = "original"
        self.auto_blocker_place_s = float(os.environ.get(
            "CMPE185_AUTO_BLOCKER_PLACE_S", "10.0"
        ))
        self.auto_blocker_release_s = float(os.environ.get(
            "CMPE185_AUTO_BLOCKER_RELEASE_S", "140.0"
        ))
        self.auto_blocker_placement_done = False
        self.auto_blocker_release_done = False
        self.auto_kidnap_pose = self._pose_env("CMPE185_AUTO_KIDNAP_POSE", (0.9, -2.1, math.pi))
        self.auto_blocker_pose = self._xy_env("CMPE185_AUTO_BLOCKER_POSE", (-2.35, 0.0))
        self.auto_stall_s = float(os.environ.get("CMPE185_AUTO_STALL_S", "180"))
        self.auto_goal_target = int(os.environ.get("CMPE185_AUTO_GOAL_TARGET", "4"))
        if self.auto_goal_target not in (2, 4):
            raise ValueError('CMPE185_AUTO_GOAL_TARGET must be 2 (smoke) or 4 (official)')
        self.auto_stall_distance_m = 0.15
        self.auto_last_progress_time = self.supervisor.getTime()
        self.auto_last_progress_position = self.ground_truth_pose()[:2]
        self.auto_last_progress_goal = 0
        self.auto_previous_controller_state = ""
        self.auto_gt_complete_since = None
        self.auto_max_gt_grace_s = 30.0
        self.auto_exhausted_since = None
        self.auto_exhausted_grace_s = 5.0
        self.print_controls()
        self.configure_automated_scenario()

    @staticmethod
    def _pose_env(name, default):
        try:
            pose = tuple(float(part.strip()) for part in os.environ.get(name, ','.join(map(str, default))).split(','))
        except ValueError as exc:
            raise ValueError(f"{name}: expected finite x,y,heading") from exc
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            raise ValueError(f"{name}: expected finite x,y,heading")
        return pose

    @staticmethod
    def _xy_env(name, default):
        try:
            xy = tuple(float(part.strip()) for part in os.environ.get(name, ','.join(map(str, default))).split(','))
        except ValueError as exc:
            raise ValueError(f"{name}: expected finite x,y") from exc
        if len(xy) != 2 or not all(math.isfinite(v) for v in xy):
            raise ValueError(f"{name}: expected finite x,y")
        return xy

    def print_controls(self) -> None:
        print("Evaluation controls: 1/2/3 move blocker, K kidnaps robot, N starts new log, H prints help")

    def set_robot_pose(self, project_pose: tuple[float, float, float]) -> None:
        translation, rotation = webots_pose_from_project(*project_pose)
        self.robot_node.getField("translation").setSFVec3f(translation)
        self.robot_node.getField("rotation").setSFRotation(rotation)
        self.robot_node.resetPhysics()

    def configure_automated_scenario(self) -> None:
        """Optional development harness; never sends truth to the student controller."""
        if not self.auto_scenario:
            return
        if self.auto_scenario not in {"nominal", "uncertain_start", "kidnap", "mission", "obstacle", "home_leg"}:
            raise ValueError(
                "CMPE185_AUTO_SCENARIO must be nominal, uncertain_start, kidnap, mission, or obstacle"
            )
        if self.auto_duration_s <= 0.0:
            self.auto_duration_s = {
                "nominal": 20.0,
                "uncertain_start": 15.0,
                "kidnap": 70.0,
                "mission": 720.0,
                "obstacle": 720.0,
                "home_leg": 240.0,
            }[self.auto_scenario]
        if self.auto_scenario in {"mission", "obstacle"}:
            # Test-only setup: remove the movable blocker from the delivery
            # workspace for the unobstructed control. Restore on process exit
            # by restarting the original world, never by editing the world file.
            self.park_blocker()
        if self.auto_scenario == "home_leg":
            # TEST ONLY: jump to the already-supplied Goal C and mark the
            # earlier goals complete. Controller startup reads the same env
            # flag, so its wheel odometry and MCL prior start at the same pose.
            pose = self.required_goals[-2]
            self.set_robot_pose((float(pose[0]), float(pose[1]), math.pi))
            self.goals_reached = len(self.required_goals) - 1
            self.block_node.getField("translation").setSFVec3f([0., 0., 0.18])
            self.auto_blocker_state = "placed"
            print("[TASK67-AUTO] HOME LEG: robot at Goal C; red blocker at map center", flush=True)
        if self.auto_scenario == "uncertain_start":
            # Development-only hidden start. The student controller receives
            # only a global prior and never this pose. Keep the default well
            # inside open free space so the automated test does not become a
            # collision/physics-reset test. Override with
            # CMPE185_AUTO_UNCERTAIN_POSE="x,y,theta" when desired.
            pose = self._pose_env("CMPE185_AUTO_UNCERTAIN_POSE", (2.0, 1.65, -0.9))
            self.set_robot_pose(pose)
            self.auto_last_progress_position = pose[:2]
            self.auto_action_done = True
            print(f"[T10-EVENT] uncertain_start pose={pose}", flush=True)
        print(
            f"[TASK1-AUTO] scenario={self.auto_scenario} "
            f"duration={self.auto_duration_s:.1f}s"
        )

    def end_automated_run(self, reason: str) -> bool:
        """Test harness only; preserve the final sample and stop Webots itself."""
        if self.log_writer is not None:
            self.write_log_row(self.ground_truth_pose(), self.detect_non_floor_contact())
            self.log_handle.flush()
        # Store the reason before simulationQuit: on Windows a clean Webots
        # exit can lose the final stdout line, making all trials appear as
        # 'missing_stop_marker' despite CSV evidence that they ended.
        if self.run_directory is not None:
            stop_path = self.run_directory / 'task10_stop.json'
            try:
                stop_path.write_text(json.dumps(dict(reason=reason,
                    time_s=round(self.supervisor.getTime(), 3),
                    goals_reached=self.goals_reached,
                    goal_target=self.auto_goal_target,
                    scenario=self.auto_scenario,
                    action_applied=bool(self.auto_action_done),
                    blocker_placed=bool(self.auto_blocker_placement_done),
                    actual_kidnap_time_s=self.auto_actual_kidnap_time_s,
                    mission_complete_reported=bool(self.latest_telemetry.get('mission_complete', False))),
                    indent=2)+'\n', encoding='utf-8')
            except OSError as exc:
                print(f'[T10-WARN] Could not save stop marker: {exc}', flush=True)
        print(f"[T10-STOP] reason={reason} time_s={self.supervisor.getTime():.3f} "
              f"goals={self.goals_reached} "
              f"reported={int(bool(self.latest_telemetry.get('mission_complete', False)))}",
              flush=True)
        self.supervisor.simulationQuit(0)
        return True

    def process_automated_scenario(self) -> bool:
        """Scheduled perturbations and autonomous mission/stall/timeout exit."""
        if not self.auto_scenario:
            return False
        now = self.supervisor.getTime()
        # If controller telemetry disappears after startup, stop the unattended
        # trial quickly instead of allowing stale wheel commands to drive the
        # robot until the much longer navigation-stall timeout.  The 2 s window
        # is intentionally far larger than the normal telemetry period.
        last_telemetry_time = getattr(self, 'last_telemetry_receive_time', None)
        telemetry_timeout_s = getattr(self, 'controller_telemetry_timeout_s', 2.0)
        if (last_telemetry_time is not None
                and now - last_telemetry_time >= telemetry_timeout_s):
            left = float(self.latest_telemetry.get('left_wheel_speed', 0.0) or 0.0)
            right = float(self.latest_telemetry.get('right_wheel_speed', 0.0) or 0.0)
            moving_command = max(abs(left), abs(right)) > 0.05
            if moving_command:
                print(
                    f"[T10-WATCHDOG] controller telemetry stale for "
                    f"{now-last_telemetry_time:.2f}s while last wheel command was moving",
                    flush=True,
                )
                return self.end_automated_run('controller_dead')
        if self.auto_scenario == "obstacle":
            if not self.auto_blocker_placement_done and now >= self.auto_blocker_place_s:
                x, y = self.auto_blocker_pose
                self.block_node.getField("translation").setSFVec3f([x, y, 0.18])
                self.auto_blocker_state = "placed"
                self.auto_blocker_placement_done = True
                print(f"[T10-EVENT] blocker_placed time_s={now:.3f} x={x:.3f} y={y:.3f}", flush=True)
            if (self.auto_blocker_placement_done and not self.auto_blocker_release_done
                    and now >= self.auto_blocker_release_s):
                self.park_blocker()
                self.auto_blocker_release_done = True
                print(f"[T10-EVENT] blocker_released time_s={now:.3f}", flush=True)
        if (self.auto_scenario == "kidnap" and not self.auto_action_done
                and now >= self.auto_kidnap_time_s):
            self.set_robot_pose(self.auto_kidnap_pose)
            self.auto_action_done = True
            self.auto_actual_kidnap_time_s = now
            self.auto_last_progress_time = now
            self.auto_last_progress_position = self.auto_kidnap_pose[:2]
            print(f"[T10-EVENT] kidnap time_s={now:.3f} pose={self.auto_kidnap_pose}", flush=True)
            print(f"[TASK1-AUTO] official K perturbation at t={now:.3f}s", flush=True)

        # Quick tests stop after the first two ordered goals, with no need
        # for the controller to announce the entire four-goal mission.
        # A blocked-route or kidnapped smoke test must first apply its event.
        events_done = ((self.auto_scenario != 'obstacle' or self.auto_blocker_placement_done)
                       and (self.auto_scenario != 'kidnap' or self.auto_action_done))
        if self.auto_goal_target == 2 and self.goals_reached >= 2 and events_done:
            return self.end_automated_run('smoke_goals_reached')
        goals_done = self.goals_reached == len(self.required_goals)
        controller_done = bool(self.latest_telemetry.get('mission_complete', False))
        if goals_done and controller_done:
            return self.end_automated_run('mission_complete')
        if goals_done:
            if self.auto_gt_complete_since is None:
                self.auto_gt_complete_since = now
            if now - self.auto_gt_complete_since >= self.auto_max_gt_grace_s:
                return self.end_automated_run('ground_truth_only')
        if now >= self.auto_duration_s:
            return self.end_automated_run('simulation_timeout')

        # Recovery's exhausted state is terminal until an external reset.
        # Don't spend the rest of an unattended trial waiting with stopped
        # motors. A short grace period avoids reacting to one stale packet.
        state = str(self.latest_telemetry.get('controller_state', ''))
        previous_state = str(getattr(self, 'auto_previous_controller_state', ''))
        localization_active = state.startswith('localization_')
        localization_exhausted = state == 'localization_active_exhausted'
        if localization_exhausted:
            if self.auto_exhausted_since is None:
                self.auto_exhausted_since = now
            if now - self.auto_exhausted_since >= self.auto_exhausted_grace_s:
                return self.end_automated_run('localization_exhausted')
        else:
            self.auto_exhausted_since = None

        # Ground-truth evaluation is permitted only within the Supervisor.
        # Moving at least 15cm or reaching a goal resets the stall timer. Active
        # localization/recovery is intentionally exempt from the navigation stall
        # timer: it may spend a long time turning in place while gathering LiDAR
        # evidence. When recovery exits, start a fresh stall window so a robot that
        # has just reacquired TRACKING gets a fair chance to resume its route.
        x, y, _ = self.ground_truth_pose()
        recovered_from_localization = (
            previous_state.startswith('localization_') and not localization_active
        )
        if recovered_from_localization:
            self.auto_last_progress_position = (x, y)
            self.auto_last_progress_goal = self.goals_reached
            self.auto_last_progress_time = now
            print(
                f"[T10-WATCHDOG] localization recovery completed at t={now:.3f}s; "
                "navigation stall timer reset",
                flush=True,
            )
        elif (math.hypot(x - self.auto_last_progress_position[0],
                         y - self.auto_last_progress_position[1]) >= self.auto_stall_distance_m
                or self.goals_reached > self.auto_last_progress_goal):
            self.auto_last_progress_position = (x, y)
            self.auto_last_progress_goal = self.goals_reached
            self.auto_last_progress_time = now

        self.auto_previous_controller_state = state
        if localization_active and not localization_exhausted:
            # Simulation timeout and the explicit localization-exhausted stop still
            # bound unattended tests; do not call a deliberate recovery turn a
            # navigation stall.
            self.auto_last_progress_time = now
            return False
        if self.auto_stall_s > 0.0 and now - self.auto_last_progress_time >= self.auto_stall_s:
            return self.end_automated_run('stalled')
        return False

    def start_new_log(self) -> None:
        """Rotate evaluation CSV within the controller's run directory (N key)."""
        if self.run_directory is None:
            # Before the first telemetry packet we do not yet know the run ID.
            print("Evaluation log pending controller telemetry")
            return
        if self.log_handle is not None:
            self.log_handle.close()
        self.log_sequence += 1
        suffix = "" if self.log_sequence == 1 else f"_{self.log_sequence:02d}"
        path = self.run_directory / f"evaluation{suffix}.csv"
        self.log_handle = path.open("w", newline="", encoding="utf-8")
        self.log_writer = csv.DictWriter(self.log_handle, fieldnames=self.FIELDNAMES)
        self.log_writer.writeheader()
        self.log_handle.flush()
        self.collision_episodes = 0
        self.contact_previous = False
        self.last_collision_time = -float("inf")
        self.previous_position = None
        self.path_length = 0.0
        self.goals_reached = (len(self.required_goals) - 1
                              if getattr(self, "auto_scenario", "") == "home_leg" else 0)
        self.completed_message_printed = False
        print(f"Evaluation log: {path}")

    def bind_run_from_telemetry(self) -> None:
        """Join the student's output directory via a validated telemetry ID."""
        run_id = self.latest_telemetry.get("run_id")
        directory = directory_from_run_id(PROJECT_ROOT, run_id)
        if directory is not None and directory != self.run_directory:
            directory.mkdir(parents=True, exist_ok=True)
            if self.log_handle is not None:
                self.log_handle.close()
            self.log_handle = None
            self.log_writer = None
            self.run_directory = directory
            self.log_sequence = 0
            self.start_new_log()

    def read_telemetry(self) -> None:
        while self.receiver.getQueueLength() > 0:
            try:
                # R2025a returns text from getString().  The fallback keeps the
                # project usable with older Webots Python controller bindings.
                if hasattr(self.receiver, "getString"):
                    message = self.receiver.getString()
                else:
                    packet = self.receiver.getData()
                    message = packet.decode("utf-8") if isinstance(packet, (bytes, bytearray)) else str(packet)
                self.latest_telemetry = json.loads(message)
                self.last_telemetry_receive_time = self.supervisor.getTime()
            except (UnicodeDecodeError, json.JSONDecodeError, TypeError) as error:
                print(f"Ignored malformed telemetry: {error}")
            self.receiver.nextPacket()
        self.bind_run_from_telemetry()

    def ground_truth_pose(self) -> tuple[float, float, float]:
        return project_pose_from_webots(
            self.robot_node.getPosition(),
            self.robot_node.getOrientation(),
        )

    def detect_non_floor_contact(self) -> bool:
        floor_tolerance = self.config["evaluation"]["floor_contact_height_tolerance_m"]
        for contact in self.robot_node.getContactPoints(True):
            node_id = contact.node_id if hasattr(contact, "node_id") else contact.getNodeId()
            coordinates = contact.point if hasattr(contact, "point") else contact.getPoint()
            # Some Webots/PROTO combinations associate a descendant node with
            # a wheel-floor contact. The contact height provides a second,
            # geometry-based way to reject the horizontal floor plane.
            if is_non_floor_contact(node_id, self.floor_id, coordinates[2], floor_tolerance):
                return True
        return False

    def update_metrics(self, gt_pose: tuple[float, float, float], contact_now: bool) -> None:
        x, y, _ = gt_pose
        if self.previous_position is not None:
            self.path_length += math.hypot(x - self.previous_position[0], y - self.previous_position[1])
        self.previous_position = (x, y)

        now = self.supervisor.getTime()
        debounce = self.config["evaluation"]["collision_debounce_s"]
        if contact_now and not self.contact_previous and now - self.last_collision_time >= debounce:
            self.collision_episodes += 1
            self.last_collision_time = now
        self.contact_previous = contact_now

        if self.goals_reached < len(self.required_goals):
            goal = self.required_goals[self.goals_reached]
            if math.hypot(x - goal[0], y - goal[1]) <= self.config["evaluation"]["position_goal_tolerance_m"]:
                self.goals_reached += 1
                print(f"Ground-truth goal progress: {self.goals_reached}/{len(self.required_goals)}")

    def write_log_row(self, gt_pose: tuple[float, float, float], contact_now: bool) -> None:
        estimate = self.latest_telemetry.get("estimate")
        if isinstance(estimate, list) and len(estimate) == 3:
            est_x, est_y, est_theta = map(float, estimate)
            position_error = math.hypot(est_x - gt_pose[0], est_y - gt_pose[1])
            heading_error = abs(wrap_angle(est_theta - gt_pose[2]))
        else:
            est_x = est_y = est_theta = position_error = heading_error = ""

        row = {
            "time_s": f"{self.supervisor.getTime():.3f}",
            "gt_x_m": f"{gt_pose[0]:.6f}",
            "gt_y_m": f"{gt_pose[1]:.6f}",
            "gt_theta_rad": f"{gt_pose[2]:.6f}",
            "est_x_m": "" if est_x == "" else f"{est_x:.6f}",
            "est_y_m": "" if est_y == "" else f"{est_y:.6f}",
            "est_theta_rad": "" if est_theta == "" else f"{est_theta:.6f}",
            "position_error_m": "" if position_error == "" else f"{position_error:.6f}",
            "heading_error_rad": "" if heading_error == "" else f"{heading_error:.6f}",
            "mission_goal_index": self.latest_telemetry.get("mission_goal_index", ""),
            "goals_reached_ground_truth": self.goals_reached,
            "active_waypoint": self.latest_telemetry.get("active_waypoint", ""),
            "minimum_lidar_range_m": self.latest_telemetry.get("minimum_lidar_range", ""),
            "lidar_point_count": self.latest_telemetry.get("lidar_point_count", ""),
            "controller_state": self.latest_telemetry.get("controller_state", ""),
            "safety_state": self.latest_telemetry.get("safety_state", ""),
            "escape_turn_direction": self.latest_telemetry.get("escape_turn_direction", ""),
            "distance_to_waypoint_m": self.latest_telemetry.get("distance_to_waypoint", ""),
            "heading_error_to_waypoint_rad": self.latest_telemetry.get("heading_error_to_waypoint", ""),
            "commanded_linear_speed_m_s": self.latest_telemetry.get("commanded_linear_speed", ""),
            "commanded_angular_speed_rad_s": self.latest_telemetry.get("commanded_angular_speed", ""),
            "left_encoder_rad": self.latest_telemetry.get("left_encoder_rad", ""),
            "right_encoder_rad": self.latest_telemetry.get("right_encoder_rad", ""),
            "left_wheel_speed_rad_s": self.latest_telemetry.get("left_wheel_speed", ""),
            "right_wheel_speed_rad_s": self.latest_telemetry.get("right_wheel_speed", ""),
            "contact_now": int(contact_now),
            "collision_episodes": self.collision_episodes,
            "ground_truth_path_length_m": f"{self.path_length:.6f}",
            "mission_complete_reported": int(bool(self.latest_telemetry.get("mission_complete", False))),
            "mode": self.latest_telemetry.get("mode", ""),
            "auto_scenario": self.auto_scenario,
            "auto_blocker_state": self.auto_blocker_state,
        }
        self.log_writer.writerow(row)
        if self.step_count % 20 == 0:
            self.log_handle.flush()

    def park_blocker(self) -> None:
        # A test-fixture-only parking position outside the enclosed map.
        self.block_node.getField("translation").setSFVec3f([6.0, 6.0, 0.18])
        self.auto_blocker_state = "parked"

    def move_blocker(self, index: int) -> None:
        positions = [
            [0.0, 0.0, 0.18],
            [-2.0, 1.3, 0.18],
            [2.0, -1.3, 0.18],
        ]
        self.block_node.getField("translation").setSFVec3f(positions[index])
        print(f"Moved unexpected obstacle to test position {index + 1}")

    def kidnap_robot(self) -> None:
        project_pose = (0.9, -2.1, math.pi)
        self.set_robot_pose(project_pose)
        print("Kidnapped-robot perturbation applied")

    def process_keys(self) -> None:
        key = self.keyboard.getKey()
        while key != -1:
            character = chr(key & 0xFF).upper() if (key & 0xFF) < 128 else ""
            if character in {"1", "2", "3"}:
                self.move_blocker(int(character) - 1)
            elif character == "K":
                self.kidnap_robot()
            elif character == "N":
                self.start_new_log()
            elif character == "H":
                self.print_controls()
            key = self.keyboard.getKey()

    def run(self) -> None:
        try:
            while self.supervisor.step(self.time_step) != -1:
                self.step_count += 1
                self.process_keys()
                self.read_telemetry()
                gt_pose = self.ground_truth_pose()
                contact_now = self.detect_non_floor_contact()
                self.update_metrics(gt_pose, contact_now)
                if self.log_writer is not None and self.step_count % self.config["evaluation"]["log_every_steps"] == 0:
                    self.write_log_row(gt_pose, contact_now)
                if self.process_automated_scenario():
                    break
                if self.goals_reached == len(self.required_goals) and not self.completed_message_printed:
                    print(
                        "Mission completed by ground truth: "
                        f"path={self.path_length:.2f} m, collisions={self.collision_episodes}"
                    )
                    self.completed_message_printed = True
        finally:
            if self.log_handle is not None:
                self.log_handle.flush()
                self.log_handle.close()


if __name__ == "__main__":
    EvaluationSupervisor().run()
