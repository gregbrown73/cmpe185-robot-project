"""Replays the safety-gate evidence from uncertain-start seeds 3 and 4.

The saved Webots ground truth is used only to choose regression values in
this test. No ground truth is passed to the production controller.
"""
from __future__ import annotations
import sys
import unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers'/'project_starter'))
from cautious_navigation import CautiousNavigationGate
from odometry import Pose2D


def diagnostic(score, *, margin, translation=4.5, views=110, global_start=True):
    return dict(
        recovery_count=1, recovery_active=True,
        recovery_initial_global_start=global_start,
        recovery_translation_m=translation, recovery_observation_count=views,
        recovery_competitor_score_margin=margin,
        measurement_score=score, dominant_position_spread_m=.11,
        dominant_heading_spread_rad=.15, dominant_particle_fraction=.995,
    )


class Seed34EvidenceTests(unittest.TestCase):
    def gate(self):
        gate=CautiousNavigationGate(stable_views=1)
        pose=Pose2D(-2,1,0)
        mode=[(1.0,pose)]
        self.assertTrue(gate.update('LOCALIZING',diagnostic(.94,margin=.06),mode,
                                    odometry_pose=pose))
        return gate,pose,mode

    def test_seed3_remains_provisional_after_obstacle_cell_expires(self):
        gate,pose,mode=self.gate()
        observed=diagnostic(.5687,margin=.028,translation=6.6,views=167)
        self.assertTrue(gate.update('LOCALIZING',observed,mode,
                                    odometry_pose=pose,mapped_occlusion=True))
        self.assertTrue(gate.update('LOCALIZING',observed,mode,
                                    odometry_pose=pose,mapped_occlusion=False))
        self.assertTrue(gate.active)
        self.assertEqual(gate.transition,'')
        self.assertAlmostEqual(gate.last_scan_floor,.55)

    def test_seed4_remains_provisional_after_obstacle_cell_expires(self):
        gate,pose,mode=self.gate()
        observed=diagnostic(.7061,margin=.033,translation=3.3,views=90)
        self.assertTrue(gate.update('LOCALIZING',observed,mode,
                                    odometry_pose=pose,mapped_occlusion=True))
        self.assertTrue(gate.update('LOCALIZING',observed,mode,
                                    odometry_pose=pose,mapped_occlusion=False))

    def test_young_track_without_distinct_scan_evidence_still_demotes(self):
        gate,pose,mode=self.gate()
        cases=[
            diagnostic(.5687,margin=.005),
            diagnostic(.5687,margin=.028,translation=.7),
            diagnostic(.5687,margin=.028,views=19),
            diagnostic(.5687,margin=.028,global_start=False),
        ]
        for case in cases:
            with self.subTest(case=case):
                g,p,m=self.gate()
                self.assertFalse(g.update('LOCALIZING',case,m,
                                          odometry_pose=p,mapped_occlusion=False))
                self.assertEqual(g.transition,'demoted')

    def test_unexplained_pose_jump_and_bad_scan_still_stop(self):
        g,p,m=self.gate()
        d=diagnostic(.5687,margin=.028,translation=6.6,views=167)
        self.assertFalse(g.update('LOCALIZING',d,[(1.0,Pose2D(-1.,1.,0))],
                                  odometry_pose=p,mapped_occlusion=False))
        self.assertEqual(g.reason,'unexplained_pose_jump')
        g,p,m=self.gate()
        d=diagnostic(.50,margin=.028,translation=6.6,views=167)
        self.assertFalse(g.update('LOCALIZING',d,m,odometry_pose=p,mapped_occlusion=False))

    def test_fresh_global_start_weak_scan_cannot_enter(self):
        g=CautiousNavigationGate(stable_views=1)
        p=Pose2D(-2,1,0)
        self.assertFalse(g.update('LOCALIZING',diagnostic(.65,margin=.028),[(1.,p)],
                                  odometry_pose=p,mapped_occlusion=False))


if __name__=='__main__': unittest.main()
