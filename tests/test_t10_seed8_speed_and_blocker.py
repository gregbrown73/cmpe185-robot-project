"""Evidence-based seed-3 blocker continuation and normal-speed cautious routing.

Synthetic checks only: successful Webots navigation is not inferred from them.
"""
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))
from cautious_navigation import CautiousNavigationGate
from odometry import Pose2D
from navigation import WaypointFollower, unicycle_to_wheels


class Seed8SafetySpeedRegression(unittest.TestCase):
    def test_recovery_uses_configured_max_straight_line_speed(self):
        cfg=json.loads((ROOT/"config/project_config.json").read_text())
        wheel=cfg['robot']['max_wheel_speed_rad_s']
        radius=cfg['robot']['wheel_radius_m']
        self.assertAlmostEqual(cfg['robot']['cruise_speed_m_s'],wheel*radius)
        self.assertAlmostEqual(cfg['controller']['localization_recovery_forward_speed_m_s'],wheel*radius)
        left,right=unicycle_to_wheels(wheel*radius,0.0,radius,
                                      cfg['robot']['effective_track_width_m'],wheel)
        self.assertLessEqual(abs(left),wheel+1e-9)
        self.assertLessEqual(abs(right),wheel+1e-9)

    def test_cautious_routing_does_not_override_follower_speed(self):
        src=(ROOT/"controllers/project_starter/project_starter.py").read_text()
        self.assertNotIn('linear_speed = min(linear_speed, 0.035)',src)
        self.assertNotIn('linear_speed = max(-0.035, min(linear_speed, 0.035))',src)
        self.assertIn('safety.filter_command(',src)
        self.assertIn('narrow_passage_max_speed_m_s',src)
        follower=WaypointFollower(cruise_speed=.1256,slowdown_distance=.2,
                                 minimum_drive_speed=.025,
                                 rotate_enter_heading_error=.24,
                                 rotate_exit_heading_error=.12,
                                 gain_heading=1.45,maximum_angular_speed=.55)
        linear,angular=follower.command(Pose2D(0,0,0),(2,0))
        self.assertAlmostEqual(linear,.1256)
        self.assertAlmostEqual(angular,0)

    def test_seed_three_compact_pose_survives_confirmed_blocker(self):
        gate=CautiousNavigationGate(stable_views=1,min_views=1,min_translation_m=0)
        diag=dict(recovery_count=1,recovery_active=True,
                  recovery_translation_m=2.2,recovery_observation_count=100,
                  measurement_score=.95, dominant_position_spread_m=.105,
                  dominant_heading_spread_rad=.124,dominant_particle_fraction=1.0)
        modes=[(1.0,Pose2D(0,0,0))]
        self.assertTrue(gate.update('LOCALIZING',diag,modes,odometry_pose=Pose2D(0,0,0)))
        diag['measurement_score']=.588
        self.assertTrue(gate.update('LOCALIZING',diag,modes,odometry_pose=Pose2D(0,0,0),mapped_occlusion=True))
        self.assertFalse(gate.update('LOCALIZING',diag,modes,odometry_pose=Pose2D(0,0,0),mapped_occlusion=False))

if __name__ == '__main__':
    unittest.main()
