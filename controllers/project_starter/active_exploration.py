"""Conservative, map-based active localization while MCL is multi-modal.

For each short relative turn-and-translate action, predict 360-degree LiDAR
ranges at *every* plausible pose. Prefer actions whose predictions separate
competing hypotheses more than the current view. This is an information-
separation heuristic, not a proof of entropy reduction or a route planner.
Short-horizon lookahead can favor a direction whose distinctive view is more
than one 0.12-m action away. Only the FIRST short action is executed, then
LiDAR and MCL are updated and the plan is recomputed.

No Supervisor pose is used. All candidate translations must be collision-free
for every retained hypothesis on the inflated *static* map. Live LiDAR still
has final authority to stop an unsafe translation.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import cos, hypot, pi, sin, sqrt

from odometry import Pose2D, wrap_angle


@dataclass(frozen=True)
class ExplorationAction:
    turn_rad: float
    distance_m: float
    predicted_gain: float
    score: float
    lookahead_distance_m: float = 0.0


class ActiveExplorationPlanner:
    """Choose a bounded local sensing action, not a waypoint or global goal."""

    TURNS_RAD = (0.0, pi / 2, -pi / 2, pi / 4, -pi / 4, 3*pi/4, -3*pi/4, pi)

    def __init__(
        self,
        distance_m: float = 0.12,
        minimum_gain: float = 0.015,
        beam_count: int = 24,
        lidar_max_range_m: float = 4.0,
        minimum_hypothesis_probability: float = 0.02,
        minimum_clearance_m: float = 0.072,
        lookahead_steps: int = 3,
    ) -> None:
        if distance_m <= 0 or minimum_gain < 0 or beam_count < 4:
            raise ValueError("Invalid active exploration parameters")
        if lidar_max_range_m <= 0:
            raise ValueError("lidar_max_range_m must be positive")
        self.distance_m = float(distance_m)
        self.minimum_gain = float(minimum_gain)
        self.beam_count = int(beam_count)
        self.lidar_max_range_m = float(lidar_max_range_m)
        self.minimum_hypothesis_probability = max(
            0.0, float(minimum_hypothesis_probability)
        )
        self.minimum_clearance_m = max(0.0, float(minimum_clearance_m))
        self.lookahead_steps = max(1, min(6, int(lookahead_steps)))

    def _predict_scan(self, pose: Pose2D, grid) -> tuple[float, ...]:
        # The grid is small (80x60). Fixed stepping keeps this dependency-free;
        # choosing an action happens only once per short motion segment.
        step = max(0.025, min(0.05, grid.resolution / 2.0))
        ranges = []
        for i in range(self.beam_count):
            # Offset away from grid-aligned tangent rays: sampling through a
            # wall's exact corner can manufacture false differences between
            # otherwise rotationally equivalent (symmetric) locations.
            angle = pose.theta - pi + 2.0 * pi * (i + 0.37) / self.beam_count
            dx, dy = cos(angle), sin(angle)
            r = step
            while r < self.lidar_max_range_m:
                if grid.world_occupied(pose.x + dx * r, pose.y + dy * r):
                    break
                r += step
            ranges.append(min(r, self.lidar_max_range_m))
        return tuple(ranges)

    def _has_clearance(self, x: float, y: float, grid) -> bool:
        """Check real distance to nearby occupied cell *edges*, not centers.

        `grid.inflated(radius)` is cell-center based; for a 10-cm grid an
        inflation radius of 7.2 cm may not mark any additional cells. The
        rectangular-cell distance check makes that safety margin meaningful.
        """
        row, col = grid.world_to_cell(x, y)
        if grid.occupied(row, col):
            return False
        r = grid.resolution
        for rr in range(row - 1, row + 2):
            for cc in range(col - 1, col + 2):
                if not grid.occupied(rr, cc):
                    continue
                left = grid.origin_x + cc * r
                bottom = grid.origin_y + (grid.height - 1 - rr) * r
                dx = max(left - x, 0.0, x - (left + r))
                dy = max(bottom - y, 0.0, y - (bottom + r))
                if hypot(dx, dy) < self.minimum_clearance_m:
                    return False
        return True

    def _segment_safe(
        self, pose: Pose2D, turn: float, grid, *, distance_m: float | None = None
    ) -> bool:
        """Reject any motion without enough wall clearance at every pose."""
        heading = wrap_angle(pose.theta + turn)
        length = self.distance_m if distance_m is None else float(distance_m)
        # Include intermediate positions, not only the lookahead endpoint.
        steps = max(1, int(length / min(0.04, grid.resolution / 2.0)) + 1)
        for i in range(steps + 1):
            d = length * i / steps
            if not self._has_clearance(
                pose.x + d * cos(heading), pose.y + d * sin(heading), grid
            ):
                return False
        return True

    @staticmethod
    def _disagreement(scans: list[tuple[float, ...]], probs: list[float]) -> float:
        """Posterior-weighted expected separation of alternative range scans.

        0 means every prediction is identical. Differences of about 0.25 m
        are significant but capped to prevent distant wall rays dominating.
        """
        if len(scans) < 2:
            return 0.0
        weighted_total = 0.0
        weight_sum = 0.0
        for i in range(len(scans)):
            for j in range(i + 1, len(scans)):
                weight = sqrt(probs[i] * probs[j])
                if weight <= 0:
                    continue
                separation = sum(
                    min(3.0, abs(a - b) / 0.25) ** 2
                    for a, b in zip(scans[i], scans[j])
                ) / len(scans[i])
                weighted_total += weight * sqrt(separation)
                weight_sum += weight
        return weighted_total / weight_sum if weight_sum else 0.0

    def choose(self, hypotheses, grid, *, safety_grid=None, excluded_turns=(),
               scan_tied_alternatives=False) -> ExplorationAction | None:
        """Return the best safe informative action or None for fixed fallback.

        Hypotheses are (probability, Pose2D) from StudentLocalizer. A low
        posterior weight does not make a plausible location disappear from
        the obstacle safety check: all probabilities >= 2% are retained.
        """
        valid = [
            (float(probability), pose)
            for probability, pose in hypotheses
            if probability >= self.minimum_hypothesis_probability
        ]
        if len(valid) < 2 and scan_tied_alternatives and hypotheses:
            # Recovery-only sensing heuristic. A competitor can have almost
            # zero *posterior* weight after many correlated scans while its
            # mean LiDAR agreement remains indistinguishable from the winner.
            # For deciding WHERE TO LOOK (not WHERE WE ARE), retain distinct
            # alternatives. This never changes particle weights, reported pose,
            # TRACKING gates, or the requirement that ALL candidate paths are
            # physically safe under the map and live LiDAR.
            winner = hypotheses[0][1]
            distinct = [(1.0, winner)]
            for _, candidate in hypotheses[1:]:
                if all(hypot(candidate.x-pose.x, candidate.y-pose.y) >= 0.40
                       or abs(wrap_angle(candidate.theta-pose.theta)) >= 0.40
                       for _, pose in distinct):
                    distinct.append((1.0, candidate))
                    if len(distinct) == 4:
                        break
            if len(distinct) >= 2:
                # These probabilities are for candidate-view selection ONLY.
                # Giving the top mode modest priority avoids chasing a tiny
                # alias while still considering how to DISPROVE that alias.
                remainder = 0.35 / (len(distinct) - 1)
                valid = [(0.65, distinct[0][1])] + [
                    (remainder, pose) for _, pose in distinct[1:]
                ]
        if len(valid) < 2:
            return None
        # Safety must cover every PLAUSIBLE retained mode, but not every
        # numerically non-zero alias. Requiring a path to be wall-clear for a
        # 1e-6 posterior ghost can make every translation illegal and strand
        # recovery in repeated in-place turns. The live LiDAR check below still
        # has final authority to stop the physical robot.
        safety_poses = [pose for _, pose in valid]
        total = sum(probability for probability, _ in valid)
        probabilities = [probability / total for probability, _ in valid]
        poses = [pose for _, pose in valid]
        current = self._disagreement(
            [self._predict_scan(pose, grid) for pose in poses], probabilities
        )
        excluded = set(excluded_turns)
        if safety_grid is None:
            safety_grid = grid
        best = None
        for turn in self.TURNS_RAD:
            if turn in excluded:
                continue
            # Evaluate farther-away views without committing to a long drive.
            # Each proposed segment must be safe at EVERY plausible map pose,
            # including low-weight alternatives. The executable action remains
            # only self.distance_m and is checked against live LiDAR.
            for horizon in range(1, self.lookahead_steps + 1):
                length = self.distance_m * horizon
                if not all(
                    self._segment_safe(pose, turn, safety_grid, distance_m=length)
                    for pose in safety_poses
                ):
                    break  # Longer travel in this direction also crosses the wall.
                predicted_poses = [
                    Pose2D(
                        pose.x + length * cos(pose.theta + turn),
                        pose.y + length * sin(pose.theta + turn),
                        wrap_angle(pose.theta + turn),
                    )
                    for pose in poses
                ]
                future = self._disagreement(
                    [self._predict_scan(pose, grid) for pose in predicted_poses],
                    probabilities,
                )
                gain = max(0.0, future - current)
                # Favor near-term information when two paths offer comparable
                # gain. Do not manufacture a gain in a symmetric environment.
                score = gain + 0.02 * future - 0.006 * abs(turn) - 0.004 * (horizon - 1)
                action = ExplorationAction(
                    turn, self.distance_m, gain, score, lookahead_distance_m=length
                )
                if best is None or action.score > best.score:
                    best = action
        return best if best is not None and best.predicted_gain >= self.minimum_gain else None



class ActiveLocalizationRecoveryMotion:
    """Execute short informative actions using encoder motion and live clearance.

    The regular LocalizationRecoveryMotion is retained as a fallback whenever
    the static map cannot predict a meaningfully distinguishing move. Commands
    are not allowed to resume waypoint navigation until MCL says TRACKING.
    """

    def __init__(
        self,
        fixed_motion,
        planner: ActiveExplorationPlanner,
        *,
        time_step_s: float,
        maximum_actions: int = 24,
    ) -> None:
        if time_step_s <= 0:
            raise ValueError("time_step_s must be positive")
        self.fixed = fixed_motion
        self.planner = planner
        self.step_s = float(time_step_s)
        self.max_actions = max(1, int(maximum_actions))
        self.active = False
        self.attempted = False
        self.action_count = 0
        self.fallback_count = 0
        self.decision_count = 0
        self.phase = "idle"
        self.action: ExplorationAction | None = None
        self.angle_traveled = 0.0
        self.distance_traveled = 0.0
        self.phase_steps = 0
        self.rejected_turns: set[float] = set()
        self.failed_actions = 0
        self.last_gain = 0.0
        self.last_lookahead_m = 0.0
        self.last_turn = 0.0
        self.used_fallback = False
        self.stop_reason = ""
        self._pending_notice = ""

    def start(self) -> None:
        self.fixed.stop()
        self.active = True
        self.attempted = True
        self.action_count = 0
        self.fallback_count = 0
        self.decision_count = 0
        self.phase = "choose"
        self.action = None
        self.angle_traveled = 0.0
        self.distance_traveled = 0.0
        self.phase_steps = 0
        self.rejected_turns.clear()
        self.failed_actions = 0
        self.last_gain = 0.0
        self.last_lookahead_m = 0.0
        self.last_turn = 0.0
        self.used_fallback = False
        self.stop_reason = ""
        self._pending_notice = ""

    def stop(self, reason: str = "") -> None:
        self.fixed.stop()
        self.active = False
        self.phase = "exhausted" if reason else "idle"
        self.action = None
        self.stop_reason = reason
        if reason:
            self._pending_notice = (
                f"[T5] Recovery exploration EXHAUSTED: {reason}. "
                "Motors stopped; Webots continues running. "
                "Localization is still untrusted: waypoint navigation remains paused."
            )

    def pause(self) -> None:
        """Suspend exploration without resetting its bounded movement budget."""
        if self.active:
            self.fixed.stop()
            self.active = False
            self.phase = "paused"
            self.action = None

    def resume(self) -> bool:
        """Resume a paused search after the cautious pose becomes unreliable."""
        if self.phase != "paused" or self.stop_reason:
            return False
        if self.decision_count >= self.max_actions:
            self.stop(f"movement budget {self.decision_count}/{self.max_actions} reached")
            return False
        self.active = True
        self.phase = "choose"
        self.action = None
        self.failed_actions = 0
        self.rejected_turns.clear()
        return True

    def extend_after_cautious_progress(self, extra_actions: int) -> bool:
        """Allow one caller-capped recovery continuation after real travel.

        The controller decides whether translated encoder motion warrants an
        extension and enforces the one-extension lifetime cap. This method
        never declares TRACKING and only reenables sensor-checked actions.
        """
        extra = int(extra_actions)
        if extra <= 0 or self.phase not in {"paused", "exhausted"}:
            return False
        if self.decision_count < self.max_actions:
            return False
        self.max_actions += extra
        self.stop_reason = ""
        self.phase = "paused"
        self.failed_actions = 0
        self.rejected_turns.clear()
        self._pending_notice = (
            f"[T5] Cautious travel supplied new views; granting {extra} "
            "additional bounded exploration actions. Pose remains unconfirmed."
        )
        return True

    def consume_notice(self) -> str:
        """Return a transition notice once, for the Webots console."""
        notice = self._pending_notice
        self._pending_notice = ""
        return notice

    def _fallback(self) -> None:
        self.used_fallback = True
        self.fallback_count += 1
        if self.fallback_count == 1:
            self._pending_notice = (
                "[T5] No safe, sufficiently informative active direction found "
                "for the current hypotheses. Using one bounded fixed-pattern "
                "fallback cycle, then reevaluating. Webots is NOT ending."
            )
        # A single fixed-pattern cycle provides a new view before we try to
        # select an informative movement again. Never abandon active planning
        # for the entire kidnapped recovery just because the *initial* belief
        # contains many unsafe/uninformative candidate locations.
        self.fixed.maximum_cycles = 1
        self.fixed.start()
        self.decision_count += 2  # one fallback cycle has two drive bursts
        self.phase = "fallback"

    def get_debug_diagnostics(self) -> dict:
        return {
            "active_exploration_strategy": self.phase if self.active or self.stop_reason else "inactive",
            "active_exploration_stop_reason": self.stop_reason,
            "active_exploration_action_count": self.action_count,
            "active_exploration_fallback_count": self.fallback_count,
            "active_exploration_selected_turn_rad": self.last_turn,
            "active_exploration_predicted_gain": self.last_gain,
            "active_exploration_lookahead_m": self.last_lookahead_m,
            "active_exploration_used_fallback": self.used_fallback,
        }

    def command(
        self,
        scan_points_robot: list[tuple[float, float]],
        localized: bool,
        *,
        hypotheses=(),
        occupancy_grid=None,
        safety_grid=None,
        delta_motion: tuple[float, float] = (0.0, 0.0),
        scan_tied_alternatives: bool = False,
    ) -> tuple[float, float, float, str]:
        min_front = min(
            (hypot(x, y) for x, y in scan_points_robot
             if x > 0.0 and abs(y) <= 0.20),
            default=float("inf"),
        ) if scan_points_robot else 0.0  # fail closed without LiDAR data
        if not self.active:
            return 0.0, 0.0, min_front, (
                "localization_active_exhausted" if self.stop_reason else "localization_lost"
            )
        if localized:
            self.stop()
            return 0.0, 0.0, min_front, "localization_tracking"

        if self.phase == "fallback":
            if not scan_points_robot:
                return 0.0, 0.0, 0.0, "localization_fallback_wait_sensor"
            linear, angular, clearance, state = self.fixed.command(
                scan_points_robot, localized=False
            )
            if not self.fixed.active:
                # Reconsider the now-updated MCL hypotheses next step.
                self.phase = "choose"
            return linear, angular, clearance, state.replace(
                "localization_active_", "localization_fallback_"
            )

        # The current odometry update corresponds to the PREVIOUS command.
        # Only integrate it when the previous step executed this action.
        if self.phase == "turn":
            self.angle_traveled += delta_motion[1]
        elif self.phase == "translate":
            self.distance_traveled += max(0.0, delta_motion[0])
        self.phase_steps += 1

        if self.phase == "turn":
            assert self.action is not None
            remaining = self.action.turn_rad - self.angle_traveled
            # Bound the turn by the *commanded angular speed per time step*.
            # The previous 0.05-rad/step lower bound was 4.5x faster than
            # 0.35 rad/s at 32 ms; 90/135/180 degree turns timed out early
            # despite healthy encoder feedback. Allow acceleration and slip.
            expected_steps = abs(self.action.turn_rad) / max(
                1e-6, abs(self.fixed.turn_speed) * self.step_s
            )
            timeout = int(1.5 * expected_steps) + 60
            if abs(remaining) > 0.055 and self.phase_steps <= timeout:
                # Turning is allowed in place; the live scan checks the actual
                # front path again after the heading has changed.
                return (0.0, self.fixed.turn_speed * (1 if remaining > 0 else -1),
                        min_front, "localization_active_turn")
            if self.phase_steps > timeout:
                self.failed_actions += 1
                self.rejected_turns.add(self.action.turn_rad)
                self.phase = "choose"
            else:
                self.phase = "translate"
            self.phase_steps = 0
            return 0.0, 0.0, min_front, "localization_active_observe"

        if self.phase == "translate":
            assert self.action is not None
            if self.distance_traveled >= self.action.distance_m - 0.008:
                # One stationary update to observe the completed translation
                # before using the new MCL posterior to choose another step.
                self.phase = "observe"
                self.phase_steps = 0
                self.rejected_turns.clear()
                self.failed_actions = 0
                return 0.0, 0.0, min_front, "localization_active_observe"
            if min_front < self.fixed.avoidance_distance:
                self.failed_actions += 1
                self.rejected_turns.add(self.action.turn_rad)
                self.phase = "choose"
                self.phase_steps = 0
                return 0.0, 0.0, min_front, "localization_active_blocked"
            if self.phase_steps > self.fixed.translation_steps:
                self.failed_actions += 1
                self.rejected_turns.add(self.action.turn_rad)
                self.phase = "choose"
                self.phase_steps = 0
                return 0.0, 0.0, min_front, "localization_active_timeout"
            return (self.fixed.forward_speed, 0.0, min_front,
                    "localization_active_translate")

        if self.phase == "observe":
            # Hold for two controller steps so MCL processes the final pose.
            if self.phase_steps < 2:
                return 0.0, 0.0, min_front, "localization_active_observe"
            self.phase = "choose"

        if self.phase == "choose":
            if self.decision_count >= self.max_actions:
                self.stop(f"movement budget {self.decision_count}/{self.max_actions} reached")
                return 0.0, 0.0, min_front, "localization_active_exhausted"
            if self.failed_actions >= 3:
                self.stop("three consecutive candidate actions failed or were blocked")
                return 0.0, 0.0, min_front, "localization_active_exhausted"
            if occupancy_grid is None:
                self._fallback()
            else:
                self.action = self.planner.choose(
                    hypotheses, occupancy_grid, safety_grid=safety_grid,
                    excluded_turns=self.rejected_turns,
                    scan_tied_alternatives=scan_tied_alternatives,
                )
                if self.action is None:
                    self._fallback()
            if self.phase == "fallback":
                return self.command(
                    scan_points_robot, localized=False,
                    hypotheses=hypotheses,
                    occupancy_grid=occupancy_grid,
                    safety_grid=safety_grid,
                    delta_motion=(0.0, 0.0),
                    scan_tied_alternatives=scan_tied_alternatives,
                )
            self.action_count += 1
            self.decision_count += 1
            self.last_turn = self.action.turn_rad
            self.last_gain = self.action.predicted_gain
            self.last_lookahead_m = self.action.lookahead_distance_m
            self.angle_traveled = 0.0
            self.distance_traveled = 0.0
            self.phase_steps = 0
            if abs(self.action.turn_rad) <= 0.055:
                self.phase = "translate"
                if min_front >= self.fixed.avoidance_distance:
                    return (self.fixed.forward_speed, 0.0, min_front,
                            "localization_active_translate")
                # Do not drive when the live path is blocked.
                self.phase = "choose"
                self.rejected_turns.add(self.action.turn_rad)
                self.failed_actions += 1
                return 0.0, 0.0, min_front, "localization_active_blocked"
            self.phase = "turn"
            return (0.0, self.fixed.turn_speed *
                    (1 if self.action.turn_rad > 0 else -1), min_front,
                    "localization_active_turn")
        raise RuntimeError(f"Unexpected active recovery phase: {self.phase}")
