"""T11 dynamic occupancy persistence, ray-clearing, and popup isolation."""
from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from occupancy_grid import OccupancyGrid
from temporary_obstacles import PersistentObstacleLayer, TemporaryObstacleLayer
from mapping import StudentMapper
from map_popup import MapPopupPublisher
from slam_navigation import LearnedMapNavigator


class PersistentObstacleTests(unittest.TestCase):
    def setUp(self):
        self.grid = OccupancyGrid([[0]*24 for _ in range(24)], .1, -1.2, -1.2)
        self.robot = (-.5, 0, 0)
        self.blocked = (.6, 0.)
        self.cell = self.grid.world_to_cell(self.robot[0] + .6, 0.)

    def test_extension_retains_when_hidden_but_baseline_expires(self):
        permanent = PersistentObstacleLayer(confirmation_count=2, ttl_s=5.)
        normal = TemporaryObstacleLayer(confirmation_count=2, ttl_s=5.)
        for layer in (permanent, normal):
            layer.observe([self.blocked], self.robot, self.grid, 0.1)
            layer.observe([self.blocked], self.robot, self.grid, 0.2)
            self.assertEqual(layer.active_count(.2), 1)
        self.assertEqual(normal.active_count(40.), 0)
        self.assertEqual(permanent.active_count(40.), 1)
        static = self.grid.inflated(.08)
        extended = permanent.build_planning_grid(self.grid, inflation_radius_m=.08,
                                                  time_s=40., dynamic_inflation_radius_m=.08)
        point = self.grid.cell_to_world(*self.cell)
        self.assertFalse(static.world_occupied(*point))
        self.assertTrue(extended.world_occupied(*point))

    def test_observed_clearing_updates_planning_version(self):
        layer = PersistentObstacleLayer(confirmation_count=2, ttl_s=5.)
        for t in (.1,.2):
            layer.observe([self.blocked], self.robot, self.grid, t)
        self.assertEqual(layer.active_count(20.), 1)
        old_version = layer.version
        # A hit 1.1m away passes beyond the old .6m hit surface, with
        # alignment to the old cell; needs 3 independent sensor scans.
        for t in (21.,22.,23.):
            layer.observe([(3.0,0.)], self.robot, self.grid, t)
        self.assertEqual(layer.active_count(23.), 0)
        self.assertGreater(layer.version, old_version)

    def test_planning_does_not_consult_learned_map_when_baseline(self):
        normal = TemporaryObstacleLayer(confirmation_count=1, ttl_s=5.)
        mapper = StudentMapper(bounds=(-1.2,-1.2,1.2,1.2), resolution=.1)
        mapper.evidence(*self.cell, mapper.hit * 4)
        grid = normal.build_planning_grid(self.grid, inflation_radius_m=0., time_s=0.)
        point = self.grid.cell_to_world(*self.cell)
        self.assertFalse(grid.world_occupied(*point))
        self.assertEqual(mapper.cell_value(*self.cell),100)


class MappingPopupTests(unittest.TestCase):
    def test_single_known_view_includes_reference_and_keeps_route_metadata(self):
        mapper=StudentMapper(bounds=(0,0,.4,.4),resolution=.1)
        with tempfile.TemporaryDirectory() as td:
            pub=MapPopupPublisher(td, enabled=False, view_mode='static_dynamic')
            pub.set_static_map(OccupancyGrid([[0,100,-1,0] for _ in range(4)],.1,0,0))
            pub.publish(mapper,1.,(.1,.1,0.), [{'name':'A','position':(.2,.2)}],
                        route=[(.1,.1),(.2,.2)],dynamic_points=[(.25,.35)],
                        dynamic_cell_size_m=.1)
            meta=json.loads((Path(td)/'live.json').read_text())
            self.assertEqual(meta['view_mode'],'static_dynamic')
            self.assertEqual(meta['confirmed_dynamic_obstacles'],[[.25,.35]])
            self.assertTrue((Path(td)/'reference_map.ppm').exists())
            self.assertEqual(meta['route'], [[.1,.1],[.2,.2]])
            self.assertEqual(mapper.occupied_count(), 0)

    def test_slam_popup_never_acquires_static_map(self):
        mapper=StudentMapper(bounds=(0,0,.4,.4),resolution=.1)
        with tempfile.TemporaryDirectory() as td:
            pub=MapPopupPublisher(td,enabled=False)
            pub.publish(mapper,1.,(.1,.1,0.),[],dynamic_points=[(.25,.25)])
            meta=json.loads((Path(td)/'live.json').read_text())
            self.assertEqual(meta['view_mode'],'learned')
            self.assertFalse((Path(td)/'reference_map.ppm').exists())
            self.assertEqual(meta['confirmed_dynamic_obstacles'],[[.25,.25]])


class SlamLearnedEvidenceTests(unittest.TestCase):
    def test_dynamic_candidate_must_be_previously_free(self):
        mapper=StudentMapper(bounds=(-.5,-.5,2.5,.5),resolution=.1,max_range=2.)
        pose=(0.,0.,0.)
        for _ in range(5):
            mapper.update(pose,[(1.9,0.)])
        for _ in range(8):
            mapper.update(pose,[(1.5,0.)])
        self.assertTrue(mapper.dynamic_world_points())
        for _ in range(25):
            mapper.update(pose,[(1.9,0.)])
        self.assertFalse(mapper.dynamic_world_points())

    def test_unknown_first_obstacle_not_falsely_identified_as_moving(self):
        mapper=StudentMapper(bounds=(-.5,-.5,2.5,.5),resolution=.1,max_range=2.)
        for _ in range(7):
            mapper.update((0.,0.,0.),[(1.5,0.)])
        self.assertFalse(mapper.dynamic_world_points())

    def test_frontier_does_not_count_unknown_behind_wall(self):
        # Candidate with unknown immediately behind a complete vertical
        # observed wall is NOT an accessible frontier on that side.
        cells=[[0]*12 for _ in range(12)]
        for row in range(12):
            cells[row][6]=100
            for col in range(7,12):
                cells[row][col]=-1
        raw=OccupancyGrid(cells,.1,0,0)
        self.assertEqual(LearnedMapNavigator._frontier_gain(raw,5,4),0)
        # A gap in the wall exposes useful unexplored space.
        cells[5][6]=0
        cells[6][6]=0
        self.assertGreater(LearnedMapNavigator._frontier_gain(raw,5,4),0)


if __name__ == '__main__':
    unittest.main()
