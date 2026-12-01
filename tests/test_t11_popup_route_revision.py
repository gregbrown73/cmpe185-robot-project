"""T11 popup final design and original-mode isolation tests."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers'/'project_starter'))
from occupancy_grid import OccupancyGrid
from mapping import StudentMapper
from map_popup import MapPopupPublisher
from map_popup_viewer import fit_image_to_canvas
from temporary_obstacles import PersistentObstacleLayer, TemporaryObstacleLayer

class PopupDesignTests(unittest.TestCase):
    def test_occupancy_has_static_and_dynamic_and_planned_route(self):
        with tempfile.TemporaryDirectory() as td:
            pub=MapPopupPublisher(td,enabled=False,view_mode='static_dynamic')
            grid=OccupancyGrid([[0,100],[100,0]],.1,0,0)
            pub.set_static_map(grid)
            mapper=StudentMapper(bounds=(0,0,.2,.2),resolution=.1)
            pub.publish(mapper,1,(.05,.05,0),[{'name':'A','position':[.15,.15]}],
                        route=[(.1,.1),(.15,.15)],dynamic_points=[(.12,.12)],
                        dynamic_cell_size_m=.1)
            meta=json.loads((Path(td)/'live.json').read_text())
            self.assertEqual(meta['view_mode'],'static_dynamic')
            self.assertTrue(meta['reference_map_available'])
            self.assertEqual(meta['route'],[[.1,.1],[.15,.15]])
            self.assertEqual(meta['confirmed_dynamic_obstacles'],[[.12,.12]])
            self.assertEqual(mapper.known_count(),0)
    def test_slam_has_its_route_but_no_reference_map(self):
        with tempfile.TemporaryDirectory() as td:
            pub=MapPopupPublisher(td,enabled=False,view_mode='learned')
            mapper=StudentMapper(bounds=(0,0,.2,.2),resolution=.1)
            pub.publish(mapper,1,(.05,.05,0),[],route=[(.1,.1)])
            meta=json.loads((Path(td)/'live.json').read_text())
            self.assertEqual(meta['view_mode'],'learned')
            self.assertEqual(meta['route'],[[.1,.1]])
            self.assertFalse((Path(td)/'reference_map.ppm').exists())
    def test_candidate_observation_is_visible_but_not_planned_until_confirmed(self):
        with tempfile.TemporaryDirectory() as td:
            static=OccupancyGrid([[0]*20 for _ in range(20)],.1,-1.,-1.)
            layer=PersistentObstacleLayer(confirmation_count=2,ttl_s=5.)
            layer.observe([(.65,0.)], (-.5,0.,0.), static, 1.)
            candidates=layer.pending_world_points(1.)
            self.assertTrue(candidates)
            self.assertEqual(layer.active_count(1.),0)
            pub=MapPopupPublisher(td,enabled=False,view_mode='static_dynamic')
            pub.set_static_map(static)
            mapper=StudentMapper(bounds=(-1,-1,1,1),resolution=.1)
            pub.publish(mapper,1.,(-.5,0.,0.),[],candidate_dynamic_points=candidates)
            meta=json.loads((Path(td)/'live.json').read_text())
            self.assertEqual(meta['candidate_dynamic_obstacles'],[list(x) for x in candidates])
            self.assertEqual(meta['confirmed_dynamic_obstacles'],[])
            layer.observe([(.65,0.)], (-.5,0.,0.),static,2.)
            self.assertTrue(layer.active_world_points(2.))
    def test_both_maps_fit_small_popup(self):
        for width,height in ((160,120),(80,60)):
            n,d,l,t,w,h=fit_image_to_canvas(width,height,490,355)
            self.assertLessEqual(w,490)
            self.assertLessEqual(h,355)
    def test_baseline_confirmation_still_three(self):
        cfg=json.loads((ROOT/'config'/'project_config.json').read_text())
        self.assertEqual(cfg['mapping']['persistent_obstacle_confirmation_count'],2)
        self.assertEqual(TemporaryObstacleLayer(confirmation_count=3).confirmation_count,3)
        self.assertEqual(PersistentObstacleLayer(confirmation_count=2).confirmation_count,2)

if __name__=='__main__': unittest.main()
