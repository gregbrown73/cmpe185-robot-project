"""T5/T7 regressions for cautious routing near an unmapped blocker.

No Supervisor ground truth is used by the production controller: the limited
obstacle layer exists only while the selected hypothesis is provisional.
"""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from cautious_navigation import CautiousNavigationGate
from odometry import Pose2D
from occupancy_grid import OccupancyGrid
from planning import plan_world_path, SUCCESS
from temporary_obstacles import TemporaryObstacleLayer


def diagnostics(**kwargs):
    data = {
        'recovery_count': 1,
        'recovery_active': True,
        'recovery_translation_m': 1.2,
        'recovery_observation_count': 20,
        'measurement_score': .95,
        'dominant_position_spread_m': .08,
        'dominant_heading_spread_rad': .10,
        'dominant_particle_fraction': .998,
    }
    data.update(kwargs)
    return data


def hypotheses(theta=0.0, x=1.0, second=.001):
    return [(.999, Pose2D(x, 1.0, theta)), (second, Pose2D(5., 5., 0.))]


class CautiousGateMotionTests(unittest.TestCase):
    def make_gate(self):
        return CautiousNavigationGate(min_views=1, min_translation_m=0,
                                      stable_views=1)

    def test_encoder_supported_turn_does_not_cancel_cautious_navigation(self):
        gate = self.make_gate()
        self.assertTrue(gate.update('LOCALIZING', diagnostics(), hypotheses(0.0),
                                    odometry_pose=Pose2D(0,0,0)))
        self.assertEqual(gate.transition, 'entered')
        # The robot has intentionally turned 1.4 radians between translated
        # views. Old code interpreted that as a 0.6+ rad hypothesis jump.
        self.assertTrue(gate.update('LOCALIZING', diagnostics(recovery_observation_count=21),
                                    hypotheses(1.4),
                                    odometry_pose=Pose2D(0,0,1.4)))
        self.assertEqual(gate.transition, '')

    def test_unexplained_pose_jump_still_stops_navigation(self):
        gate = self.make_gate()
        gate.update('LOCALIZING', diagnostics(), hypotheses(0), odometry_pose=Pose2D(0,0,0))
        self.assertFalse(gate.update('LOCALIZING', diagnostics(recovery_observation_count=21),
                                     hypotheses(1.4), odometry_pose=Pose2D(0,0,0)))
        self.assertEqual(gate.transition, 'demoted')

    def test_confirmed_occlusion_tolerates_moderate_scan_score_drop(self):
        gate = self.make_gate()
        gate.update('LOCALIZING', diagnostics(), hypotheses(), odometry_pose=Pose2D(0,0,0))
        self.assertTrue(gate.update('LOCALIZING', diagnostics(measurement_score=.69),
                                    hypotheses(), odometry_pose=Pose2D(0,0,0),
                                    mapped_occlusion=True))
        # In the failed live uncertain-start run, score fell to ~0.648
        # beside the red blocker. That must not instantly cancel a stable,
        # already-running cautious route while the blocker is confirmed.
        self.assertTrue(gate.update('LOCALIZING', diagnostics(measurement_score=.648),
                                    hypotheses(), odometry_pose=Pose2D(0,0,0),
                                    mapped_occlusion=True))
        # Seed 3 had score 0.588 with one dominant, compact hypothesis,
        # while LiDAR was seeing the middle blocker. Do not demote yet.
        self.assertTrue(gate.update('LOCALIZING', diagnostics(measurement_score=.588),
                                    hypotheses(), odometry_pose=Pose2D(0,0,0),
                                    mapped_occlusion=True))
        # A genuinely poor scan still revokes the provisional permission.
        self.assertFalse(gate.update('LOCALIZING', diagnostics(measurement_score=.54),
                                     hypotheses(), odometry_pose=Pose2D(0,0,0),
                                     mapped_occlusion=True))

    def test_drop_without_confirmed_occlusion_demotes_and_does_not_promote(self):
        gate = self.make_gate()
        self.assertTrue(gate.update('LOCALIZING', diagnostics(), hypotheses(),
                                    odometry_pose=Pose2D(0,0,0)))
        self.assertFalse(gate.update('LOCALIZING', diagnostics(measurement_score=.648),
                                     hypotheses(), odometry_pose=Pose2D(0,0,0),
                                     mapped_occlusion=False))
        self.assertEqual(gate.transition, 'demoted')
        self.assertFalse(gate.update('LOCALIZING', diagnostics(measurement_score=.648),
                                     hypotheses(), odometry_pose=Pose2D(0,0,0),
                                     mapped_occlusion=True))

    def test_weak_scan_cannot_enter_cautious_even_with_occlusion(self):
        gate = self.make_gate()
        self.assertFalse(gate.update('LOCALIZING', diagnostics(measurement_score=.69),
                                     hypotheses(), odometry_pose=Pose2D(0,0,0),
                                     mapped_occlusion=True))

    def test_competing_mode_still_revokes_cautious_under_occlusion(self):
        gate = self.make_gate()
        gate.update('LOCALIZING', diagnostics(), hypotheses(), odometry_pose=Pose2D(0,0,0))
        self.assertFalse(gate.update('LOCALIZING', diagnostics(measurement_score=.69),
                                     hypotheses(second=.08),
                                     odometry_pose=Pose2D(0,0,0), mapped_occlusion=True))


class ProvisionalDynamicPlanningTests(unittest.TestCase):
    @staticmethod
    def corridor_grid():
        return OccupancyGrid([[0]*48 for _ in range(20)], 0.10, 0.0, 0.0)

    def test_provisional_blocker_is_used_for_routing_and_not_trusted_map(self):
        grid = self.corridor_grid()
        trusted = TemporaryObstacleLayer(confirmation_count=3, ttl_s=5.)
        provisional = TemporaryObstacleLayer(confirmation_count=3, ttl_s=1.5)
        pose = Pose2D(.6, 1., 0.)
        start, goal = (.6, 1.), (3.6, 1.)
        empty_route, result = plan_world_path(grid.inflated(.08), start, goal)
        self.assertEqual(result, SUCCESS)
        for step in range(3):
            provisional.observe([(1., -.1), (1., 0.), (1., .1)],
                                pose, grid, step*.1, localization_state='TRACKING')
        self.assertGreater(provisional.active_count(.2), 0)
        self.assertEqual(trusted.active_count(.2), 0,
                         'provisional observations must never poison trusted obstacle memory')
        masked = provisional.build_planning_grid(
            grid, inflation_radius_m=.08, time_s=.2, start_xy=start,
            dynamic_inflation_radius_m=.08)
        detour, status = plan_world_path(masked, start, goal)
        self.assertEqual(status, SUCCESS)
        self.assertGreater(len(detour), len(empty_route))
        # Demotion destroys the entire provisional memory, not just the
        # current path. A new instance models that explicit controller reset.
        provisional = TemporaryObstacleLayer(confirmation_count=3, ttl_s=1.5)
        self.assertEqual(provisional.active_count(.2), 0)
        self.assertEqual(trusted.active_count(.2), 0)


if __name__ == '__main__':
    unittest.main()
