"""Regression: distant low-mass kidnapped hypotheses must not block provisional routing.

All values below are synthetic, without access to Supervisor ground truth.
Permanent MCL TRACKING still requires the original independent acceptance test.
"""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from cautious_navigation import CautiousNavigationGate
from localization import Particle, RecoveryHypothesis, StudentLocalizer
from odometry import Pose2D


class DominantClusterTests(unittest.TestCase):
    def test_global_spread_stays_large_while_dominant_cloud_is_small(self):
        localizer = StudentLocalizer((0.0, 0.0, 0.0), particle_count=300)
        localizer._recovery_active = True
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(0.0, 0.0, 0.0), math.log(.998), .99),
            RecoveryHypothesis(Pose2D(4.0, 0.0, math.pi), math.log(.002), .989),
        ]
        localizer.particles = [
            Particle(.070 * math.sin(i*.19), .068*math.cos(i*.13),
                     .11*math.sin(i*.21), 1/300)
            for i in range(299)
        ] + [Particle(4.0, 0.0, math.pi, 1/300)]
        localizer._measurement_score = .99
        localizer._refresh_diagnostics(advance_state=False)
        d = localizer.get_debug_diagnostics()
        self.assertGreater(d['position_spread_m'], .20)
        self.assertLess(d['dominant_position_spread_m'], .16)
        self.assertLess(d['dominant_heading_spread_rad'], .25)
        self.assertGreater(d['dominant_particle_fraction'], .99)
        self.assertTrue(localizer._recovery_active)

        d.update(recovery_count=1, recovery_translation_m=3.5,
                 recovery_observation_count=40)
        gate = CautiousNavigationGate(stable_views=4)
        hypotheses = localizer.get_recovery_hypotheses()
        for i in range(40,43):
            self.assertFalse(gate.update('LOCALIZING',
                                         dict(d, recovery_observation_count=i), hypotheses))
        self.assertTrue(gate.update('LOCALIZING',
                                    dict(d, recovery_observation_count=43), hypotheses))
        # Still unconfirmed, however: the gate did not modify the MCL filter.
        self.assertTrue(localizer._recovery_active)

    def test_broad_top_mode_rejected_even_with_high_posterior(self):
        localizer = StudentLocalizer((0.0, 0.0, 0.0), particle_count=300)
        localizer._recovery_active = True
        localizer._recovery_hypotheses = [
            RecoveryHypothesis(Pose2D(0, 0, 0), math.log(.999), .99),
            RecoveryHypothesis(Pose2D(4, 0, math.pi), math.log(.001), .99),
        ]
        # Only half the particles are within the dominant local mode despite
        # misleadingly extreme hypothesis probability.
        localizer.particles = [Particle(0, 0, 0, 1/300)]*150 + [
            Particle(1.0, 0, 0, 1/300)
        ]*150
        d = localizer.get_debug_diagnostics()
        self.assertAlmostEqual(d['dominant_particle_fraction'], .5, places=2)
        d.update(recovery_count=1, recovery_active=True,
                 recovery_translation_m=4.0, recovery_observation_count=30,
                 measurement_score=.99)
        gate = CautiousNavigationGate(stable_views=2)
        for obs in (30,31,32):
            self.assertFalse(gate.update('LOCALIZING',
                                         dict(d, recovery_observation_count=obs),
                                         localizer.get_recovery_hypotheses()))


if __name__ == '__main__':
    unittest.main()
