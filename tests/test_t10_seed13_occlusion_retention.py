"""Regression of seed-1/3 MCL cautious demotion near an unexpected blocker.

This does not use Supervisor truth or claim Webots performance.
"""
import sys
import unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'controllers'/'project_starter'))
from cautious_navigation import CautiousNavigationGate, occlusion_adjusted_lidar_score
from odometry import Pose2D

class FakeLocalizer:
    def __init__(self):
        self.kept = []
    def _select_scan_points(self, scan):
        return scan
    def _particle_measurement(self, particle, scan, grid):
        self.kept = scan
        return .91, 0.0

class Seed13OcclusionRegression(unittest.TestCase):
    def diagnostic(self, score=.94):
        return dict(recovery_count=1,recovery_active=True,
                    recovery_translation_m=2.,recovery_observation_count=50,
                    measurement_score=score,
                    dominant_position_spread_m=.08,
                    dominant_heading_spread_rad=.10,
                    dominant_particle_fraction=.98)

    def entered(self):
        gate=CautiousNavigationGate(stable_views=1, min_views=1,
                                   min_translation_m=0)
        pose=Pose2D(0,0,0)
        self.assertTrue(gate.update('LOCALIZING', self.diagnostic(),
                                    [(1.,pose)], odometry_pose=pose))
        return gate,pose

    def test_continuation_small_unoccluded_score_dip(self):
        gate,pose=self.entered()
        self.assertTrue(gate.update('LOCALIZING', self.diagnostic(.77),
                                    [(1.,pose)], odometry_pose=pose))
        self.assertFalse(gate.update('LOCALIZING', self.diagnostic(.70),
                                     [(1.,pose)], odometry_pose=pose))

    def test_confirmed_blocker_beams_excluded_only_from_cautious_score(self):
        scan=[(.5, .01*(i-3)) for i in range(7)] + [(1.0, .09*i) for i in range(20)]
        fake=FakeLocalizer()
        score=occlusion_adjusted_lidar_score(fake, Pose2D(0,0,0), scan,
                                             object(), [(.5,0.)])
        self.assertAlmostEqual(score,.91)
        self.assertEqual(len(fake.kept),20)
        gate,pose=self.entered()
        low=self.diagnostic(.50)
        low['cautious_occlusion_adjusted_score']=score
        self.assertTrue(gate.update('LOCALIZING',low,[(1.,pose)],
                                    odometry_pose=pose,mapped_occlusion=True))
        # Never give the alternate score to the strict initial entry gate.
        fresh=CautiousNavigationGate(stable_views=1,min_views=1,min_translation_m=0)
        self.assertFalse(fresh.update('LOCALIZING',low,[(1.,pose)],
                                      odometry_pose=pose,mapped_occlusion=True))

    def test_never_mask_when_too_few_unoccluded_rays_or_no_confirmed_cells(self):
        fake=FakeLocalizer()
        scan=[(.5,.01*i) for i in range(26)] + [(1.,1.) for _ in range(2)]
        self.assertIsNone(occlusion_adjusted_lidar_score(fake,Pose2D(0,0,0),
                                                         scan,object(),[(.5,0.)]))
        self.assertIsNone(occlusion_adjusted_lidar_score(fake,Pose2D(0,0,0),
                                                         scan,object(),[]))

    def test_no_occluder_must_still_reject_bad_scan(self):
        gate,pose=self.entered()
        low=self.diagnostic(.52)
        low['cautious_occlusion_adjusted_score']=.99
        self.assertFalse(gate.update('LOCALIZING',low,[(1.,pose)],
                                     odometry_pose=pose,mapped_occlusion=False))

    def test_controller_refreshes_obstacles_before_cautious_gate(self):
        src=(ROOT/'controllers/project_starter/project_starter.py').read_text()
        self.assertLess(src.index('provisional_observed_early = False'),
                        src.index('cautious_navigation = cautious_gate.update('))
        self.assertIn('if not provisional_observed_early:',src)

if __name__ == '__main__': unittest.main()
