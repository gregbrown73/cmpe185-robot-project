"""Deterministic mapping/SLAM regression tests, no Webots or GUI required."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
sys.path.insert(0, str(ROOT / 'tools'))

from mapping import StudentMapper  # noqa
from slam import ScanMatchingSLAM  # noqa
from slam_navigation import LearnedMapNavigator  # noqa


class MappingTests(unittest.TestCase):
    def mapper(self):
        return StudentMapper(bounds=(-1, -1, 1, 1), resolution=.1, max_range=1.)

    def test_unknown_initialization(self):
        m = self.mapper()
        self.assertEqual((m.height, m.width), (20, 20))
        self.assertEqual(m.known_count(), 0)
        self.assertEqual(m.occupancy_grid().cells[10][10], -1)

    def test_hit_free_and_occupied(self):
        m = self.mapper()
        self.assertTrue(m.update((0, 0, 0), [(0.5, 0)]))
        self.assertEqual(m.cell_value(*m.world_to_cell(.2, 0)), 0)
        self.assertEqual(m.cell_value(*m.world_to_cell(.5, 0)), 100)
        self.assertEqual(m.cell_value(*m.world_to_cell(-.5, 0)), -1)

    def test_max_range_does_not_make_a_wall(self):
        m = self.mapper()
        m.update((0, 0, 0), [(.99, 0)])
        self.assertEqual(m.occupied_count(), 0)
        self.assertGreater(m.known_count(), 0)

    def test_invalid_does_not_corrupt(self):
        m = self.mapper()
        self.assertFalse(m.update((0, 0, 0), [(float('nan'), 0), (float('inf'), 0)]))
        self.assertFalse(m.update((0, 0, 0), [(.5, 0)], trusted=False))
        self.assertEqual(m.known_count(), 0)

    def test_flu_world_rotation(self):
        m = self.mapper()
        m.update((0, 0, math.pi / 2), [(.5, 0)])
        self.assertEqual(m.cell_value(*m.world_to_cell(0, .5)), 100)
        self.assertEqual(m.cell_value(*m.world_to_cell(.5, 0)), -1)

    def test_bounds_are_clipped_and_end_is_free(self):
        m = self.mapper()
        self.assertTrue(m.update((.85, 0, 0), [(.5, 0)]))
        self.assertEqual(m.occupied_count(), 0)

    def test_clamping_and_reset(self):
        m = self.mapper()
        for _ in range(25):
            m.update((0, 0, 0), [(.5, 0)])
        self.assertLessEqual(max(max(row) for row in m.log_odds), m.limit)
        self.assertGreaterEqual(min(min(row) for row in m.log_odds), -m.limit)
        m.reset()
        self.assertEqual(m.known_count(), 0)
        self.assertEqual(m.scan_count, 0)

    def test_save_outputs(self):
        m = self.mapper()
        m.update((0, 0, 0), [(.5, 0)])
        with tempfile.TemporaryDirectory() as td:
            img = m.save(Path(td), pose=(0, 0, 0))
            self.assertTrue(img.read_bytes().startswith(b'P6\n20 20\n255\n'))
            self.assertEqual(json.loads((Path(td) / 'learned_map.json').read_text())['scans'], 1)
            self.assertTrue((Path(td) / 'learned_map.csv').exists())

    def test_transient_windows_snapshot_lock_retries_and_succeeds(self):
        import mapping
        original_replace = mapping.os.replace
        attempts = []

        def sometimes_locked(source, target):
            attempts.append((source, target))
            if len(attempts) == 1:
                raise PermissionError(5, 'Access is denied')
            return original_replace(source, target)

        with tempfile.TemporaryDirectory() as td:
            with patch.object(mapping.os, 'replace', side_effect=sometimes_locked):
                with patch.object(mapping.time, 'sleep') as sleep:
                    img = self.mapper().save(Path(td), include_csv=False)
            self.assertTrue(img.is_file())
            self.assertTrue((Path(td) / 'learned_map.json').is_file())
            self.assertEqual(len(attempts), 3)  # JSON: retried once; PPM: once.
            sleep.assert_called_once_with(0.01)

    def test_permanent_windows_snapshot_lock_still_fails_safely(self):
        import mapping
        with tempfile.TemporaryDirectory() as td:
            with patch.object(mapping.os, 'replace', side_effect=PermissionError(5, 'Access is denied')):
                with patch.object(mapping.time, 'sleep') as sleep:
                    with self.assertRaises(PermissionError):
                        self.mapper().save(Path(td), include_csv=False)
            self.assertEqual(sleep.call_count, 3)

    def test_legacy_geometry_does_not_copy_occupancy(self):
        from occupancy_grid import OccupancyGrid
        ref = OccupancyGrid([[100, 100], [100, 0]], .1, 0, 0)
        mapper = StudentMapper(ref)
        self.assertEqual(mapper.known_count(), 0)
        self.assertEqual(mapper.occupied_count(), 0)


class SLAMTests(unittest.TestCase):
    def test_encoder_prediction_uses_corrected_pose(self):
        s = ScanMatchingSLAM((0, 0, 0), bounds=(-1, -1, 1, 1))
        s.pose.x = 0.5
        s.predict((.2, 0))
        self.assertAlmostEqual(s.pose.x, .7)

    def test_empty_map_cannot_scan_correct(self):
        s = ScanMatchingSLAM((0, 0, 0), bounds=(-1, -1, 1, 1))
        self.assertFalse(s.correct([(.5, 0)] * 40))

    def test_frontier_planner_never_enters_unknown(self):
        m = StudentMapper(bounds=(-1, -1, 1, 1), resolution=.1)
        for r in range(3, 17):
            for c in range(2, 10):
                m.observations[r][c] = 1
                m.log_odds[r][c] = -2.
        nav = LearnedMapNavigator(.1)
        route, status = nav.plan(m, (-.65, 0), (.7, 0))
        self.assertEqual(status, 'FRONTIER_PATH')
        self.assertTrue(route)
        raw, safe = nav.build_grid(m)
        self.assertTrue(all(not safe.world_occupied(*point) for point in route))
        self.assertLess(route[-1][0], 0.)

    def test_no_crash_if_pose_drifts_outside_bounds(self):
        mapper = StudentMapper(bounds=(-1, -1, 1, 1), resolution=.1)
        navigator = LearnedMapNavigator(.1)
        route, status = navigator.plan(mapper, (1.25, 0), (0, 0))
        self.assertEqual(route, [])
        self.assertEqual(status, 'OUTSIDE_LEARNED_MAP')

    def test_goal_path_uses_only_observed_free(self):
        m = StudentMapper(bounds=(-1, -1, 1, 1), resolution=.1)
        for r in range(1, 19):
            for c in range(1, 19):
                m.observations[r][c] = 1
                m.log_odds[r][c] = -2.
        nav = LearnedMapNavigator(.1)
        route, status = nav.plan(m, (-.5, 0), (.5, 0))
        self.assertEqual(status, 'GOAL_PATH')
        self.assertAlmostEqual(route[-1][0], .5)


if __name__ == '__main__':
    unittest.main()
