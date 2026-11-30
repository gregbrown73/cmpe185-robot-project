"""T5 active-localization safety and integration regressions (no Webots required)."""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from active_exploration import (  # noqa: E402
    ActiveExplorationPlanner,
    ActiveLocalizationRecoveryMotion,
    ExplorationAction,
)
from navigation import LocalizationRecoveryMotion  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402


class ActiveExplorationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")
        cls.safe_grid = cls.grid.inflated(0.075)

    @staticmethod
    def symmetric_grid():
        size = 61
        cells = [[0] * size for _ in range(size)]
        for i in range(size):
            for row, col in ((0, i), (size-1, i), (i, 0), (i, size-1)):
                cells[row][col] = 100
        for i in range(10, 26):
            cells[i][17] = 100
            cells[size-1-i][size-1-17] = 100
        return OccupancyGrid(cells, .10, -3.05, -3.05)

    def test_asymmetric_views_produce_an_informative_action(self):
        modes = [
            (.50, Pose2D(-2.2, -2.0, 0.0)),
            (.50, Pose2D(2.2, -2.0, 0.0)),
        ]
        action = ActiveExplorationPlanner().choose(
            modes, self.grid, safety_grid=self.safe_grid
        )
        self.assertIsNotNone(action)
        self.assertGreaterEqual(action.predicted_gain, 0.015)
        for _, pose in modes:
            self.assertTrue(ActiveExplorationPlanner()._segment_safe(
                pose, action.turn_rad, self.safe_grid
            ))

    def test_rotationally_symmetric_aliases_cannot_create_fake_information(self):
        grid = self.symmetric_grid()
        modes = [
            (.50, Pose2D(-.95, -.35, 0.0)),
            (.50, Pose2D(.95, .35, math.pi)),
        ]
        self.assertIsNone(ActiveExplorationPlanner().choose(modes, grid))

    def test_one_mode_never_triggers_information_seeking(self):
        self.assertIsNone(ActiveExplorationPlanner().choose(
            [(1.0, Pose2D(-2.2, -2.0, 0.0))], self.grid
        ))

    def test_do_not_plan_a_path_through_a_wall_for_any_plausible_mode(self):
        grid = OccupancyGrid(
            [[100] * 16] + [[100] + [0]*14 + [100] for _ in range(14)] + [[100]*16],
            .1, -0.8, -0.8
        )
        planner = ActiveExplorationPlanner(distance_m=0.12)
        # A single retained mode in the wall is enough to forbid every action.
        candidates = [
            (.5, Pose2D(0.0, 0.0, 0.0)),
            (.5, Pose2D(-.75, 0.0, math.pi)),
        ]
        self.assertIsNone(planner.choose(candidates, grid))

    def make_motion(self, planner=None, max_actions=4):
        fixed = LocalizationRecoveryMotion(
            turn_speed=.35, forward_speed=.045,
            translation_steps=120, translation_bursts=2,
            sensing_steps=90, avoidance_distance=.15,
            maximum_cycles=2,
        )
        return ActiveLocalizationRecoveryMotion(
            fixed, planner or ActiveExplorationPlanner(),
            time_step_s=.032, maximum_actions=max_actions,
        )

    def test_encoder_driven_turn_then_translate_then_observe(self):
        class StubPlanner:
            def choose(self, *args, **kwargs):
                return ExplorationAction(math.pi / 2, .12, .4, .4)
        motion = self.make_motion(StubPlanner())
        motion.start()
        args = dict(hypotheses=[], occupancy_grid=self.grid)
        v, w, _, state = motion.command([], False, **args)
        self.assertEqual(state, "localization_active_turn")
        self.assertEqual(v, 0.0)
        self.assertGreater(w, 0.0)
        # Odometry (not a guessed fixed step count) tells us the turn finished.
        v, w, _, state = motion.command(
            [], False, delta_motion=(0.0, math.pi / 2), **args
        )
        self.assertEqual(state, "localization_active_observe")
        self.assertEqual((v, w), (0.0, 0.0))
        v, w, _, state = motion.command(
            [(.8, 0.0)], False, delta_motion=(0.0, 0.0), **args
        )
        self.assertEqual(state, "localization_active_translate")
        self.assertEqual((v, w), (.045, 0.0))
        v, w, _, state = motion.command(
            [], False, delta_motion=(.12, 0.0), **args
        )
        self.assertEqual(state, "localization_active_observe")
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertEqual(motion.action_count, 1)

    def test_large_turns_do_not_timeout_before_encoder_reaches_target(self):
        # Regression from a kidnapped Webots run: with turn_speed=.35 rad/s
        # and time_step=.032 s, a 90-degree turn needs ~140 controller steps,
        # but the old timeout aborted it after only ~91 steps. Larger turns
        # similarly failed and falsely counted toward the 3-failure budget.
        for angle in (math.pi / 2, 3 * math.pi / 4, math.pi):
            with self.subTest(turn_rad=angle):
                class OneDirection:
                    def choose(self, *args, **kwargs):
                        return ExplorationAction(angle, .12, .4, .4)
                motion = self.make_motion(OneDirection())
                motion.start()
                args = dict(occupancy_grid=self.grid)
                _, _, _, state = motion.command([(1.0, 0.0)], False, **args)
                self.assertEqual(state, "localization_active_turn")
                steps_before_observe = 0
                for _ in range(500):
                    _, _, _, state = motion.command(
                        [(1.0, 0.0)], False,
                        delta_motion=(0.0, .35 * .032), **args
                    )
                    steps_before_observe += 1
                    if state == "localization_active_observe":
                        break
                    self.assertEqual(state, "localization_active_turn")
                else:
                    self.fail("Turn never completed")
                self.assertGreater(steps_before_observe, 90)
                self.assertEqual(motion.failed_actions, 0)
                self.assertEqual(motion.action_count, 1)
                self.assertTrue(motion.active)
                self.assertEqual(motion.phase, "translate")

    def test_no_lidar_does_not_drive_blind(self):
        class StubPlanner:
            def choose(self, *args, **kwargs):
                return ExplorationAction(0.0, .12, .25, .25)
        motion = self.make_motion(StubPlanner())
        motion.start()
        v, _, _, state = motion.command([], False, occupancy_grid=self.grid)
        self.assertEqual(v, 0.0)
        self.assertEqual(state, "localization_active_blocked")

    def test_live_obstacle_stops_forward_motion_even_with_clear_static_map(self):
        class StubPlanner:
            def choose(self, *args, **kwargs):
                return ExplorationAction(0.0, .12, .25, .25)
        motion = self.make_motion(StubPlanner())
        motion.start()
        v, w, _, state = motion.command(
            [(.08, 0.0)], False, occupancy_grid=self.grid
        )
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertEqual(state, "localization_active_blocked")
        self.assertTrue(motion.active)

    def test_fallback_when_active_cannot_disambiguate(self):
        motion = self.make_motion()
        motion.start()
        # One hypothesis is insufficient for active planning.
        v, w, _, state = motion.command(
            [(1.0, 0.0)], False, hypotheses=[(1.0, Pose2D(0, 0, 0))],
            occupancy_grid=self.grid
        )
        self.assertTrue(motion.used_fallback)
        self.assertEqual(state, "localization_fallback_translate")
        self.assertGreater(v, 0.0)
        self.assertEqual(w, 0.0)
        motion.stop()
        self.assertFalse(motion.active)
        self.assertTrue(motion.attempted)

    def test_replans_after_one_fallback_cycle_as_belief_improves(self):
        class LaterInformativePlanner:
            def __init__(self):
                self.calls = 0

            def choose(self, *args, **kwargs):
                self.calls += 1
                if self.calls == 1:
                    return None
                return ExplorationAction(0.0, .12, .3, .3)

        planner = LaterInformativePlanner()
        motion = self.make_motion(planner)
        motion.fixed.translation_steps = 2
        motion.fixed.translation_bursts = 1
        motion.start()
        for _ in range(6):
            motion.command([(.8, 0.0)], False, occupancy_grid=self.grid)
            if motion.phase == "choose":
                break
        self.assertTrue(motion.active)
        self.assertEqual(motion.fallback_count, 1)
        self.assertEqual(motion.phase, "choose")
        v, _, _, state = motion.command(
            [(.8, 0.0)], False, occupancy_grid=self.grid
        )
        self.assertEqual(state, "localization_active_translate")
        self.assertGreater(v, 0.0)
        self.assertEqual(motion.action_count, 1)

    def test_tracking_immediately_stops_active_motion(self):
        class StubPlanner:
            def choose(self, *args, **kwargs):
                return ExplorationAction(0.0, .12, .25, .25)
        motion = self.make_motion(StubPlanner())
        motion.start()
        motion.command([], False, occupancy_grid=self.grid)
        v, w, _, _ = motion.command([], True, occupancy_grid=self.grid)
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertFalse(motion.active)


if __name__ == "__main__":
    unittest.main()


class RecoveryConsoleNoticeTests(unittest.TestCase):
    def make_motion(self, planner, budget=3):
        fixed = LocalizationRecoveryMotion(
            turn_speed=.35, forward_speed=.045,
            translation_steps=2, translation_bursts=1,
            sensing_steps=2, avoidance_distance=.15,
        )
        return ActiveLocalizationRecoveryMotion(
            fixed, planner, time_step_s=.032, maximum_actions=budget,
        )

    def test_no_informative_direction_emits_one_fallback_notice(self):
        class NoDirection:
            def choose(self, *args, **kwargs):
                return None
        motion = self.make_motion(NoDirection())
        motion.start()
        motion.command([(.8, 0.0)], False, occupancy_grid=object())
        message = motion.consume_notice()
        self.assertIn("No safe, sufficiently informative", message)
        self.assertIn("Webots is NOT ending", message)
        self.assertEqual(motion.consume_notice(), "")
        self.assertEqual(motion.fallback_count, 1)

    def test_exhausted_movement_reports_once_and_stops_but_not_mcl(self):
        class UsefulDirection:
            def choose(self, *args, **kwargs):
                return ExplorationAction(0.0, .12, .25, .25)
        motion = self.make_motion(UsefulDirection(), budget=1)
        motion.start()
        kwargs = {"occupancy_grid": object()}
        motion.command([(.8, 0.0)], False, **kwargs)
        motion.command([(.8, 0.0)], False, delta_motion=(.12, 0.0), **kwargs)
        # Observe state transitions back to choose, which enforces the budget.
        for _ in range(3):
            v, w, _, state = motion.command([(.8, 0.0)], False, **kwargs)
            if state == "localization_active_exhausted":
                break
        self.assertEqual(state, "localization_active_exhausted")
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertEqual(motion.phase, "exhausted")
        self.assertFalse(motion.active)
        self.assertTrue(motion.attempted)
        self.assertEqual(motion.get_debug_diagnostics()["active_exploration_strategy"], "exhausted")
        self.assertIn("movement budget", motion.get_debug_diagnostics()["active_exploration_stop_reason"])
        self.assertIn("Webots continues running", motion.consume_notice())
        self.assertEqual(motion.consume_notice(), "")
        self.assertEqual(motion.command([(.8, 0.0)], False, **kwargs)[-1], "localization_active_exhausted")
