"""Cross-branch regressions: Task 5 + Task 6/7 + Task 8 + Task 3.

Run without Webots: py -m unittest tests.test_task67_merge_integration -v
"""
from __future__ import annotations

import csv
import importlib.util
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
CONTROLLERS = ROOT / 'controllers' / 'project_starter'
sys.path.insert(0, str(CONTROLLERS))

from occupancy_grid import OccupancyGrid
from odometry import Pose2D
from planning import SUCCESS, NO_PATH, plan_world_path
from route_manager import RouteManager
from temporary_obstacles import TemporaryObstacleLayer


class StaticAndDynamicIntegration(unittest.TestCase):
    def test_all_four_mission_legs_are_reachable_at_020(self):
        grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map.yaml')
        self.assertAlmostEqual(grid.inflation_radius_m, 0.20)
        waypoint_data = json.loads((ROOT / 'maps' / 'waypoints.json').read_text())
        route_manager = RouteManager(
            [*waypoint_data['delivery_goals'],
             {'name': 'HOME', 'position': waypoint_data['home']['position']}],
            route_point_tolerance=0.075, goal_tolerance=0.20)
        current = (-3.2, -2.2)
        dynamic_layer = TemporaryObstacleLayer()
        for goal in [*waypoint_data['delivery_goals'], {'position': waypoint_data['home']['position']}]:
            target = tuple(goal['position'])
            planning = dynamic_layer.build_planning_grid(
                grid, inflation_radius_m=0.20, time_s=0.0,
                start_xy=current)
            path, status = plan_world_path(planning, current, target)
            self.assertEqual(status, SUCCESS, (current, target, status))
            self.assertTrue(path)
            route_manager.advance_route(current)
            route_manager.install_route(path)
            self.assertEqual(route_manager.state, 'FOLLOW')
            self.assertTrue(route_manager.advance_goal(target))
            current = target
        self.assertEqual(route_manager.state, 'COMPLETE')

    @staticmethod
    def bottleneck_grid():
        # A 5-cell passage, only one center row remains after 0.20m inflation.
        cells = [[0] * 20 for _ in range(15)]
        for row in range(15):
            if row < 5 or row > 9:
                cells[row][9] = 100
        return OccupancyGrid(cells, 0.1, 0.0, 0.0)

    def test_dynamic_blocker_at_020_causes_safe_no_path_then_expires(self):
        grid = self.bottleneck_grid()
        start, goal = (0.35, 0.75), (1.65, 0.75)
        layer = TemporaryObstacleLayer(confirmation_count=3, ttl_s=5.0)
        self.assertEqual(plan_world_path(grid.inflated(.20), start, goal)[1], SUCCESS)
        for i in range(3):
            layer.observe([(0.6, 0.0)], Pose2D(*start, 0.0), grid, i * .1)
        self.assertEqual(layer.active_count(.2), 1)
        blocked = layer.build_planning_grid(grid, .20, .2, start_xy=start)
        self.assertEqual(plan_world_path(blocked, start, goal)[1], NO_PATH)
        cleared = layer.build_planning_grid(grid, .20, 5.3, start_xy=start)
        self.assertEqual(plan_world_path(cleared, start, goal)[1], SUCCESS)
        self.assertEqual(layer.active_count(5.3), 0)

    def test_dynamic_start_override_cannot_punch_through_static_clearance(self):
        cells = [[0] * 11 for _ in range(11)]
        cells[5][5] = 100
        grid = OccupancyGrid(cells, .1, 0, 0)
        pose = Pose2D(.35, .35, 0)
        layer = TemporaryObstacleLayer(1, 5)
        # Force a dynamic cell elsewhere, while start is within an inflated static wall.
        start = grid.cell_to_world(5, 6)
        self.assertFalse(grid.world_occupied(*start))
        self.assertTrue(grid.inflated(.2).world_occupied(*start))
        planning = layer.build_planning_grid(grid, .2, 0, start_xy=start)
        self.assertTrue(planning.world_occupied(*start))


class FakeDevice:
    def __init__(self):
        self.sent = []
        self.velocity = 0.0
    def setPosition(self, _): pass
    def setVelocity(self, speed): self.velocity = speed
    def setAcceleration(self, _): pass
    def enable(self, _): pass
    def enablePointCloud(self): pass
    def getValue(self): return 0.0
    def getPointCloud(self): return []
    def send(self, data): self.sent.append(json.loads(data.decode()))
    def getWidth(self): return 450
    def getHeight(self): return 450


class FakeRobot:
    created = None
    def __init__(self):
        self.devices = {}
        self.steps = 0
        FakeRobot.created = self
    def getBasicTimeStep(self): return 32
    def getDevice(self, name):
        if name not in self.devices:
            self.devices[name] = FakeDevice()
        return self.devices[name]
    def step(self, _):
        self.steps += 1
        return 0 if self.steps <= 3 else -1
    def getTime(self): return self.steps * .032


class FakeLocalizer:
    """Stable TRACKING localization drives mode wiring without a simulator."""
    def __init__(self, *args, **kwargs):
        self.particles = []
        self.position = Pose2D(-3.2, -2.2, 0)
    def initialize(self, *args, **kwargs): pass
    def update(self, *args, **kwargs): return self.position
    def get_estimate(self): return self.position
    def get_state(self): return 'TRACKING'
    def get_confidence(self): return 1.0
    def get_debug_diagnostics(self): return {'recovery_active': False}
    def get_recovery_hypotheses(self): return []


class FakeLossLocalizer(FakeLocalizer):
    """TRACKING -> LOST -> TRACKING simulates a successful kidnapped recovery."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.updates = 0
    def update(self, *args, **kwargs):
        self.updates += 1
        return self.position
    def get_state(self):
        return 'LOST' if self.updates == 2 else 'TRACKING'
    def get_debug_diagnostics(self):
        return {'recovery_active': self.updates == 2}


class ModeWiringSmokeTests(unittest.TestCase):
    @staticmethod
    def load_controller():
        path = CONTROLLERS / 'project_starter.py'
        spec = importlib.util.spec_from_file_location('merged_webots_runtime_smoke', path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'controller': types.SimpleNamespace(Robot=FakeRobot)}):
            spec.loader.exec_module(module)
        return module

    @patch.dict('os.environ', {'CMPE185_MAPPING_MODE': 'off'})
    def test_loss_suspends_navigation_and_recovery_replans(self):
        module = self.load_controller()
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / 'run_loss'
            out_dir.mkdir()
            with patch.object(module, 'create_run_directory', return_value=out_dir), \
                 patch.object(module, 'StudentLocalizer', FakeLossLocalizer), \
                 patch.object(module, 'Robot', FakeRobot):
                module.main()
            telemetry = FakeRobot.created.devices['emitter'].sent
            self.assertEqual(len(telemetry), 3)
            self.assertEqual(telemetry[1]['controller_state'].startswith('localization'), True)
            with (out_dir / 'student.csv').open(newline='') as f:
                rows = list(csv.DictReader(f))
            events = [row['event'] for row in rows if row['event']]
            self.assertEqual(events.count('LOCALIZATION_LOST'), 1)
            self.assertEqual(events.count('LOCALIZATION_RECOVERED'), 1)
            self.assertIn('LOCALIZATION_RECOVERED', [row['event_details'] for row in rows])
            self.assertEqual(int(rows[-1]['route_version']), 2)

    @patch.dict('os.environ', {'CMPE185_MAPPING_MODE': 'off'})
    def test_full_mcl_only_and_odometry_baseline_run_one_session(self):
        module = self.load_controller()
        original_load = module.load_json
        for method, expected_route_version, expected_count in (
            ('full_student_method', 1, None),
            ('mcl_only', 0, 23),
            ('odometry_baseline', 0, 23),
        ):
            with self.subTest(method=method), tempfile.TemporaryDirectory() as tmp:
                out_dir = Path(tmp) / 'run_smoke'
                out_dir.mkdir()
                def fake_load(path):
                    data = original_load(path)
                    if path.name == 'project_config.json':
                        data['experiment']['method'] = method
                    return data
                with patch.object(module, 'load_json', side_effect=fake_load), \
                     patch.object(module, 'create_run_directory', return_value=out_dir), \
                     patch.object(module, 'StudentLocalizer', FakeLocalizer), \
                     patch.object(module, 'Robot', FakeRobot):
                    module.main()
                with (out_dir / 'student.csv').open(newline='') as f:
                    rows = list(csv.DictReader(f))
                self.assertTrue(rows)
                telemetry = FakeRobot.created.devices['emitter'].sent
                self.assertEqual(len(telemetry), 3)
                self.assertEqual(telemetry[0]['run_id'], out_dir.name)
                self.assertEqual(rows[0]['experiment_method'], method)
                self.assertEqual(int(rows[-1]['route_version']), expected_route_version)
                if expected_count is not None:
                    self.assertEqual(int(rows[-1]['route_count']), expected_count)
                self.assertTrue((out_dir / 'mcl.csv').exists())
                self.assertTrue((out_dir / 'student.manifest.json').exists())


if __name__ == '__main__':
    unittest.main()
