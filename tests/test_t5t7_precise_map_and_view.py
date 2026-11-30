"""Regressions for narrow but safe red-blocker detours and refined map display."""
import math
import sys
import json
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
sys.path.insert(0, str(ROOT / 'tools'))
from occupancy_grid import OccupancyGrid
from planning import plan_world_path, SUCCESS, NO_PATH
from temporary_obstacles import TemporaryObstacleLayer
from visualization import DisplayVisualizer
from tests.test_run_outputs_and_arrows import FakeDisplay, FakeGrid
from generate_map import build_grid, cargo_rectangles


class PrecisePlanningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.coarse = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map.yaml')
        cls.fine = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map_fine.yaml')

    def test_dual_grids_share_exact_map_geometry(self):
        self.assertEqual((self.coarse.width, self.coarse.height, self.coarse.resolution),
                         (80, 60, .1))
        self.assertEqual((self.fine.width, self.fine.height, self.fine.resolution),
                         (160, 120, .05))
        self.assertEqual(self.coarse.cells, build_grid(.1))
        self.assertEqual(self.fine.cells, build_grid(.05))

    def test_small_crates_have_roughly_their_real_dimensions_in_fine_map(self):
        # At 5-cm resolution, each 30x22-cm crate maps to six by five cells.
        for xmin, xmax, ymin, ymax in cargo_rectangles():
            cells = []
            for row in range(self.fine.height):
                for col in range(self.fine.width):
                    x, y = self.fine.cell_to_world(row, col)
                    if (xmin-.025 < x < xmax+.025 and ymin-.025 < y < ymax+.025
                            and self.fine.occupied(row, col)):
                        cells.append((row, col))
            rows = {a for a, _ in cells}
            cols = {b for _, b in cells}
            self.assertEqual(sorted((len(rows), len(cols))), [5, 6])
            self.assertEqual(len(cells), 30)

    def test_actual_central_red_box_detour_has_physical_clearance(self):
        """Reproduce the failing red box placement at x=y=0 in a real-size corridor.

        Dynamic detections are stored in *coarse* MCL cells, then projected to
        the fine planning grid. Confirm that every smoothed segment stays at
        least a physical robot radius away from the actual 0.45 m square.
        """
        layer = TemporaryObstacleLayer(confirmation_count=1, ttl_s=100)
        layer._observation_grid = self.coarse
        scans = []
        for i in range(19):
            v = -.225 + i * .025
            scans.extend(((v, -.225), (v, .225), (-.225, v), (.225, v)))
        coarse_cells = {self.coarse.world_to_cell(x, y) for x, y in scans}
        layer._active = {cell: 100 for cell in coarse_cells}
        start, goal = (-2., 0.), (2., 0.)
        old = layer.build_planning_grid(self.fine, .20, 0, dynamic_inflation_radius_m=.12)
        self.assertEqual(plan_world_path(old, start, goal)[1], NO_PATH)
        new = layer.build_planning_grid(self.fine, .20, 0, dynamic_inflation_radius_m=.08)
        route, status = plan_world_path(new, start, goal)
        self.assertEqual(status, SUCCESS)
        self.assertGreater(len(route), 2)
        for a, b in zip(route, route[1:]):
            steps = max(1, math.ceil(math.dist(a, b) / .01))
            for i in range(steps+1):
                t = i/steps
                x = a[0]+t*(b[0]-a[0]); y = a[1]+t*(b[1]-a[1])
                distance = math.hypot(max(abs(x)-.225, 0),max(abs(y)-.225, 0))
                self.assertGreaterEqual(distance, .075-1e-9,
                                         f'Obstacle collision at {(x,y)}')

    def test_controller_preserves_coarse_mcl_but_plans_and_draws_on_fine_map(self):
        program = (ROOT/'controllers/project_starter/project_starter.py').read_text()
        self.assertIn('fine_grid = OccupancyGrid.from_files', program)
        self.assertIn('visualizer = DisplayVisualizer(display, fine_grid)', program)
        self.assertIn('fine_grid.inflated(inflation_radius_m)', program)


class ParticlePresentationTests(unittest.TestCase):
    def test_confident_tracking_decorates_fewer_particles_without_changing_belief(self):
        disp = FakeDisplay()
        visualizer = DisplayVisualizer(disp, FakeGrid())
        pose = SimpleNamespace(x=0.0, y=0.0, theta=0.0)
        particles = [SimpleNamespace(x=(i%6)*.1,y=(i//6%6)*.1,theta=0)
                     for i in range(300)]
        kwargs = dict(particles=particles, confidence=.98)
        visualizer.draw(pose, [], [], [], 0, 'mcl','drive','clear',
                        localization_state='TRACKING',**kwargs)
        rendered = sum(color==0xF59E0B and w==1 and h==1
                       for color,x,y,w,h in disp.ovals)
        self.assertLessEqual(rendered, 65)
        self.assertEqual(len(particles), 300)
        disp.ovals.clear()
        visualizer.draw(pose, [], [], [], 0, 'mcl','localization_active_turn','clear',
                        localization_state='LOCALIZING',**kwargs)
        rendered = sum(color==0xF59E0B and w==1 and h==1
                       for color,x,y,w,h in disp.ovals)
        self.assertEqual(rendered, 300)

if __name__=='__main__':
    unittest.main()

class PlanningSnapshotTests(unittest.TestCase):
    def test_blocked_route_snapshot_marks_static_and_temporary_separately(self):
        import tempfile
        import csv
        from planning_debug import write_failed_plan_snapshot
        coarse = OccupancyGrid([[100,0,0],[0,0,0],[0,0,0]], .1,0,0)
        combined = OccupancyGrid([[100,0,0],[0,100,0],[0,0,0]], .1,0,0)
        with tempfile.TemporaryDirectory() as directory:
            write_failed_plan_snapshot(directory, coarse, combined,
                pose=SimpleNamespace(x=.25,y=.05),goal=(.25,.25),
                reason='NO_PATH',time_s=22.5,dynamic_cells=1,
                static_clearance_m=0.0,dynamic_clearance_m=.08)
            with (Path(directory)/'last_no_path_grid.csv').open(newline='') as f:
                a=[[int(v) for v in row] for row in csv.reader(f)]
            self.assertEqual(a,[[1,0,0],[0,2,0],[0,0,0]])
            meta=json.loads((Path(directory)/'last_no_path.json').read_text())
            self.assertEqual(meta['confirmed_temporary_cells'],1)
            self.assertEqual(meta['plan_status'],'NO_PATH')
