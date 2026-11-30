"""Popup mode separation and T7 dynamic overlay, without a Webots installation."""
from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))

from map_popup import MapPopupPublisher  # noqa: E402
from map_popup_viewer import resolve_view, fit_image_to_canvas  # noqa: E402
from mapping import StudentMapper  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from temporary_obstacles import TemporaryObstacleLayer  # noqa: E402


class DynamicMappingViews(unittest.TestCase):
    def test_reference_ppm_contains_only_static_occupancy(self):
        static = OccupancyGrid([[100, 0, -1], [0, 100, 0]], .1, -1., -2.)
        with tempfile.TemporaryDirectory() as td:
            publisher = MapPopupPublisher(td, enabled=False)
            publisher.set_static_map(static)
            ppm = (Path(td) / 'reference_map.ppm').read_bytes()
            header = b'P6\n3 2\n255\n'
            self.assertTrue(ppm.startswith(header))
            colors = [tuple(ppm[len(header)+k:len(header)+k+3])
                      for k in range(0, 18, 3)]
            self.assertEqual(colors[0], (37, 44, 57))
            self.assertEqual(colors[1], (250, 250, 248))
            self.assertEqual(colors[2], (174, 182, 191))
            m = json.loads((Path(td) / 'reference_map.json').read_text())
            self.assertEqual(m['origin'][:2], [-1, -2])
            self.assertEqual(m['resolution'], .1)
            self.assertEqual(m['width'], 3)
            self.assertEqual(m['height'], 2)

    def test_dynamic_hits_are_confirmed_world_positions_and_expire(self):
        g = OccupancyGrid([[0] * 8 for _ in range(8)], .5, 0, 0)
        layer = TemporaryObstacleLayer(confirmation_count=2, ttl_s=5)
        self.assertEqual(layer.active_world_points(0), [])
        layer.observe([(0.75, 0.)], (1., 1., 0.), g, .1)
        self.assertEqual(layer.active_world_points(.1), [])  # not confirmed
        layer.observe([(0.75, 0.)], (1., 1., 0.), g, .2)
        expected = g.cell_to_world(*g.world_to_cell(1.75, 1.))
        self.assertEqual(layer.active_world_points(.2), [expected])
        self.assertEqual(layer.active_world_points(5.2), [])

    def test_dynamic_annotation_does_not_modify_learned_map(self):
        static = OccupancyGrid([[100, 0], [0, 100]], .1, 0, 0)
        mapper = StudentMapper(bounds=(0, 0, .2, .2), resolution=.1)
        with tempfile.TemporaryDirectory() as td:
            pub = MapPopupPublisher(td, enabled=False)
            pub.set_static_map(static)
            pub.publish(mapper, .1, (.05, .05, 0.), [],
                        dynamic_points=[(.12, .13)], dynamic_ttl_s=5.,
                        dynamic_cell_size_m=.05)
            meta = json.loads((Path(td) / 'live.json').read_text())
            self.assertEqual(meta['confirmed_dynamic_obstacles'], [[.12, .13]])
            self.assertEqual(meta['dynamic_ttl_s'], 5.)
            self.assertTrue(meta['reference_map_available'])
            self.assertEqual(mapper.occupied_count(), 0)
            self.assertEqual(mapper.known_count(), 0)
            self.assertEqual((Path(td) / 'reference_map.ppm').exists(), True)

    def test_slam_publisher_receives_no_static_map_or_dynamic_overlay(self):
        mapper = StudentMapper(bounds=(0, 0, .2, .2), resolution=.1)
        with tempfile.TemporaryDirectory() as td:
            pub = MapPopupPublisher(td, enabled=False)
            pub.publish(mapper, .5, (.05, .05, 0.), [])
            meta = json.loads((Path(td) / 'live.json').read_text())
            self.assertNotIn('reference_map_available', meta)
            self.assertNotIn('confirmed_dynamic_obstacles', meta)
            self.assertFalse((Path(td) / 'reference_map.ppm').exists())

    def test_view_selection_disables_static_when_unavailable(self):
        self.assertEqual(resolve_view('static_dynamic', False), 'learned')
        self.assertEqual(resolve_view('static_dynamic', True), 'static_dynamic')
        self.assertEqual(resolve_view('learned', True), 'learned')
        for w, h in ((160, 120), (80, 80)):
            _, _, l, t, sw, sh = fit_image_to_canvas(w, h, 420, 220)
            self.assertLessEqual(l + sw, 420)
            self.assertLessEqual(t + sh, 220)


if __name__ == '__main__':
    unittest.main()
