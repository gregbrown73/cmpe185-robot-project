"""Regressions for uploaded Nov 29 obstacle stall and single-display MCL UI."""
from __future__ import annotations
import importlib.util
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
CONTROLLER = ROOT / "controllers" / "project_starter"
sys.path.insert(0, str(CONTROLLER))
from occupancy_grid import OccupancyGrid
from planning import SUCCESS, plan_world_path, remaining_route_is_clear
from temporary_obstacles import TemporaryObstacleLayer
from visualization import DisplayVisualizer
from tests.test_run_outputs_and_arrows import FakeDisplay, FakeGrid, arrow_shafts


class ClearanceEscapeTests(unittest.TestCase):
    def setUp(self):
        self.grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")
        self.layer = TemporaryObstacleLayer(3, 5)

    def test_exact_webots_stall_pose_can_derive_short_safe_escape(self):
        # Nov 29 T7 blocker run stopped at this measured MCL pose with
        # INVALID_START even after the blocker was removed.
        start = (1.588144, 0.590517)
        destination = (1.3, 2.2)
        full_clear = self.grid.inflated(0.20)
        self.assertTrue(full_clear.world_occupied(*start))
        self.assertTrue(self.grid.footprint_clear(*start, 0.075))
        planning = self.layer.build_planning_grid(
            self.grid, 0.20, time_s=200, start_xy=start,
            dynamic_inflation_radius_m=0.12,
        )
        self.assertFalse(planning.world_occupied(*start))
        route, status = plan_world_path(planning, start, destination)
        self.assertEqual(status, SUCCESS)
        self.assertTrue(remaining_route_is_clear(planning, start, route))
        changed = []
        for row in range(self.grid.height):
            for col in range(self.grid.width):
                if full_clear.occupied(row,col) and not planning.occupied(row,col):
                    changed.append(self.grid.cell_to_world(row,col))
        self.assertGreaterEqual(len(changed), 1)
        self.assertLessEqual(len(changed), 5)
        self.assertTrue(all(math.dist(start, xy) < 0.55 for xy in changed))
        self.assertTrue(all(self.grid.footprint_clear(*xy, .075) for xy in changed))
        # Building the next grid does not leave permanent holes in the walls.
        untouched = self.layer.build_planning_grid(self.grid, .20, 201,
                                                  dynamic_inflation_radius_m=.12)
        self.assertTrue(untouched.world_occupied(*start))

    def test_actual_wall_intersection_is_never_escaped(self):
        wall = self.grid.cell_to_world(24,53)
        self.assertTrue(self.grid.world_occupied(*wall))
        plan = self.layer.build_planning_grid(self.grid,.20,0,start_xy=wall,
                                              dynamic_inflation_radius_m=.12)
        self.assertTrue(plan.world_occupied(*wall))
        self.assertNotEqual(plan_world_path(plan,wall,(1.3,2.2))[1],SUCCESS)


class SingleDisplayTests(unittest.TestCase):
    def test_single_webots_device_and_no_obsolete_window_position(self):
        world = (ROOT / 'worlds/cmpe185_indoor_delivery.wbt').read_text()
        config = (ROOT / 'worlds/.cmpe185_indoor_delivery.wbproj').read_text()
        self.assertEqual(world.count('name "student display"'), 1)
        self.assertNotIn('name "mcl display"', world)
        self.assertNotIn('e-puck:mcl display', config)
        program = (CONTROLLER / 'project_starter.py').read_text()
        self.assertNotIn('getDevice("mcl display")', program)
        self.assertNotIn('mcl_visualizer.draw(', program)

    def test_all_particles_and_red_navigation_pose_on_student_display(self):
        d=FakeDisplay()
        visualizer=DisplayVisualizer(d, FakeGrid())
        pose=SimpleNamespace(x=1,y=1,theta=math.pi/2)
        particles=[SimpleNamespace(x=-6,y=3,theta=0),
                   SimpleNamespace(x=-6.1,y=3.1,theta=0)]
        modes=[(0.9,SimpleNamespace(x=-6,y=3,theta=math.pi))]
        visualizer.draw(pose, [], [], [], 0, 'mcl', 'cautious_drive', 'clear',
                        localization_state='LOCALIZING', confidence=.92,
                        cautious_navigation=True, particles=particles,
                        hypotheses=modes)
        self.assertEqual(sum(color==0xF59E0B and w==1 and h==1
                             for color,x,y,w,h in d.ovals), 2)
        self.assertTrue(any(color==0xDC2626 for color,*_ in d.ovals))
        self.assertFalse(any(color==0x7C3AED for color,*_ in d.ovals))
        self.assertIn('MCL: CAUTIOUS (unconfirmed) conf=0.92 particles=2',d.texts)
        px,py=visualizer.world_to_pixel(1,1)
        self.assertIn((px,py-12),arrow_shafts(d,px,py))
        mode_px, mode_py = visualizer.world_to_pixel(-6,3)
        self.assertEqual(arrow_shafts(d,mode_px,mode_py), [])
        self.assertEqual(sum(color==0xF59E0B and (w>1 or h>1)
                             for color,x,y,w,h in d.ovals), 0)


if __name__=='__main__':
    unittest.main()
