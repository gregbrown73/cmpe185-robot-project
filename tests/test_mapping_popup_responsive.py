"""Mode normalization, fitted-window geometry, and safe interactive launcher."""
from __future__ import annotations

import importlib.util
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
CONTROLLERS = ROOT / 'controllers' / 'project_starter'
sys.path.insert(0, str(CONTROLLERS))
sys.path.insert(0, str(ROOT / 'tools'))
from map_popup_viewer import fit_image_to_canvas  # noqa
from launch_mapping_demo import build_command  # noqa


class PopupFitTests(unittest.TestCase):
    def test_map_fits_resized_windows_without_clipping(self):
        for canvas_w, canvas_h in ((850, 610), (640, 480), (510, 310),
                                   (420, 270), (980, 560), (320, 240)):
            with self.subTest(size=(canvas_w, canvas_h)):
                num, den, left, top, w, h = fit_image_to_canvas(
                    160, 120, canvas_w, canvas_h)
                self.assertGreaterEqual(num, 1)
                self.assertGreaterEqual(den, 1)
                self.assertGreaterEqual(left, 0)
                self.assertGreaterEqual(top, 0)
                self.assertLessEqual(left + w, canvas_w - 5)
                self.assertLessEqual(top + h, canvas_h - 5)
                self.assertLessEqual(abs(w / h - (160 / 120)), .04)

    def test_elongated_maps_do_not_overflow(self):
        for width, height in ((80, 240), (320, 60), (160, 120)):
            for canvas_w, canvas_h in ((580, 280), (280, 580)):
                with self.subTest(map=(width, height), canvas=(canvas_w, canvas_h)):
                    _, _, left, top, shown_w, shown_h = fit_image_to_canvas(
                        width, height, canvas_w, canvas_h)
                    self.assertLessEqual(left + shown_w, canvas_w)
                    self.assertLessEqual(top + shown_h, canvas_h)

    def test_scale_factors_are_valid(self):
        with self.assertRaises(ValueError):
            fit_image_to_canvas(0, 120, 600, 400)
        with self.assertRaises(ValueError):
            fit_image_to_canvas(160, 120, -4, 400)


class MappingModeAndLaunchTests(unittest.TestCase):
    def load_controller(self):
        spec = importlib.util.spec_from_file_location(
            'mapping_mode_normalization_smoke', CONTROLLERS / 'project_starter.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'controller': types.SimpleNamespace(Robot=object)}):
            spec.loader.exec_module(module)
        return module

    def test_cmd_trailing_space_does_not_break_slam(self):
        module = self.load_controller()
        cfg = {'mapping': {'mode': ' slam  '},
               'experiment': {'method': 'full_student_method'}}
        mode = module.normalized_mapping_mode(cfg)
        self.assertEqual(mode, 'slam')
        self.assertEqual(cfg['mapping']['mode'], 'slam')
        self.assertEqual(module.select_experiment_modes(cfg),
                         ('full_student_method', 'mcl', 'astar', 'student_avoidance'))

    def test_invalid_mode_is_still_rejected(self):
        module = self.load_controller()
        with self.assertRaisesRegex(ValueError, 'mapping.mode must be'):
            module.normalized_mapping_mode({'mapping': {'mode': 'incorrect'}})

    def test_launcher_uses_fast_mode_without_changing_robot_speeds(self):
        command = build_command(Path('C:/Webots/webots.exe'))
        self.assertIn('--mode=fast', command)
        self.assertTrue(command[-1].endswith('cmpe185_indoor_delivery.wbt'))
        self.assertNotIn('--mode=fast', build_command(Path('webots.exe'), fast=False))
        self.assertIn('--no-rendering', build_command(Path('webots.exe'), no_rendering=True))


if __name__ == '__main__':
    unittest.main()
