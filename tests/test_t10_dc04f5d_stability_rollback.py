import json
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class Dc04f5dSelectiveStabilityRollback(unittest.TestCase):
    def test_stability_defaults_keep_current_performance_budget(self):
        cfg = json.loads((ROOT / "config/project_config.json").read_text(encoding="utf-8"))
        self.assertFalse(cfg["localization"]["tracking_dynamic_beam_mask_enabled"])
        self.assertTrue(cfg["controller"]["legacy_t7_obstacle_confirmation"])
        # This is deliberately not a wholesale old-version rollback.
        self.assertEqual(cfg["localization"]["particle_count_recommendation"], 200)
        self.assertEqual(cfg["localization"]["maximum_lidar_beams"], 40)
        self.assertAlmostEqual(cfg["robot"]["cruise_speed_m_s"], 0.1256)

    def test_newer_paths_are_retained_for_ab_testing(self):
        source = (ROOT / "controllers/project_starter/project_starter.py").read_text(
            encoding="utf-8"
        )
        self.assertIn('tracking_dynamic_beam_mask_enabled', source)
        self.assertIn('legacy_t7_obstacle_confirmation', source)
        self.assertIn('dynamic_obstacle_points_world=dynamic_points_for_mcl', source)
        self.assertIn('independent_vote_translation_m=float(controller_config.get(', source)
        # The default branch still uses the ordinary full scan; it now also
        # passes only the independent obstacle-presence boolean so the loss
        # detector does not mistake the red blocker for kidnapping.
        self.assertIn('Stability mode: keep every selected LiDAR beam', source)
        self.assertIn('dynamic_obstacle_active=bool(dynamic_points_for_mcl)', source)


if __name__ == "__main__":
    unittest.main()
