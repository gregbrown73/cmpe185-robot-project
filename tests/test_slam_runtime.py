"""End-to-end fake-sensor SLAM smoke, not a substitute for live Webots."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from slam_runtime import run_slam_mission


class Motor:
    def __init__(self): self.vel = 0.
    def setPosition(self, _): pass
    def setVelocity(self, value): self.vel = float(value)
    def setAcceleration(self, _): pass


class Encoder:
    def __init__(self, robot, idx): self.robot, self.idx = robot, idx
    def enable(self, _): pass
    def getValue(self): return self.robot.enc[self.idx]


class Lidar:
    def __init__(self, robot): self.robot = robot
    def enable(self, _): pass
    def enablePointCloud(self): pass
    def getPointCloud(self):
        r = self.robot
        x, y, theta = r.pose
        points = []
        # The fake sensor knows room walls. The controller receives only rays.
        for i in range(72):
            beam = 2 * math.pi * i / 72
            direction = beam + theta
            ct, st = math.cos(direction), math.sin(direction)
            distances = []
            if abs(ct) > 1e-9:
                distances += [(bound-x)/ct for bound in (-.9, .9) if (bound-x)/ct > 0]
            if abs(st) > 1e-9:
                distances += [(bound-y)/st for bound in (-.9, .9) if (bound-y)/st > 0]
            length = min(4., min(distances))
            points.append(SimpleNamespace(x=length * math.cos(beam),
                                          y=length * math.sin(beam), z=0.))
        return points


class Emitter:
    def __init__(self, robot): self.robot = robot
    def send(self, msg):
        self.robot.last = json.loads(msg)
        if self.robot.last.get('mission_complete'):
            self.robot.done = True


class FakeDisplay:
    """Small Webots Display adapter to verify SLAM is no longer black."""
    def __init__(self): self.texts = []
    def getWidth(self): return 240
    def getHeight(self): return 240
    def setColor(self, color): pass
    def setFont(self, *args): pass
    def fillRectangle(self, *args): pass
    def fillOval(self, *args): pass
    def drawLine(self, *args): pass
    def drawText(self, text, x, y):
        if text.startswith('mode:') or text.startswith('route:'):
            self.texts.append(text)


class FakeRobot:
    instance = None
    def __init__(self):
        self.left, self.right = Motor(), Motor()
        self.enc = [0., 0.]
        self.pose = [-.65, -.65, 0.]
        self.t = 0.
        self.n = 0
        self.done = False
        self.collisions = 0
        self.last = {}
        self.devices = {'left wheel motor': self.left, 'right wheel motor': self.right,
                        'left wheel sensor': Encoder(self, 0), 'right wheel sensor': Encoder(self, 1),
                        'lidar': Lidar(self), 'emitter': Emitter(self),
                        'student display': FakeDisplay()}
        FakeRobot.instance = self
    def getBasicTimeStep(self): return 64
    def getDevice(self, name): return self.devices[name]
    def getTime(self): return self.t
    def step(self, ms):
        if self.done or self.n > 3500: return -1
        dt = ms/1000
        dl, dr = self.left.vel*dt*.02, self.right.vel*dt*.02
        dist, dtheta = (dl+dr)/2, (dr-dl)/.05691
        heading = self.pose[2]+dtheta/2
        px = self.pose[0] + dist*math.cos(heading)
        py = self.pose[1] + dist*math.sin(heading)
        if max(abs(px), abs(py)) < .855:
            self.pose[0], self.pose[1] = px, py
        else:
            self.collisions += 1
        self.pose[2] = (self.pose[2]+dtheta+math.pi)%(2*math.pi)-math.pi
        self.enc[0] += dl/.02
        self.enc[1] += dr/.02
        self.t += dt
        self.n += 1
        return 0


class RuntimeTests(unittest.TestCase):
    def test_four_goals_without_static_map(self):
        config = json.loads((ROOT / 'config' / 'project_config.json').read_text(encoding='utf-8'))
        config['coordinate_frame']['initial_pose'] = [-.65, -.65, 0.]
        config['mapping']['bounds_m'] = [-1., -1., 1., 1.]
        config['mapping']['export_interval_s'] = 100.
        goals = dict(home=dict(position=[-.65, -.65]), delivery_goals=[
            dict(name='A', position=[-.65, .65]),
            dict(name='B', position=[.65, .65]),
            dict(name='C', position=[.65, -.65]),
        ])
        from occupancy_grid import OccupancyGrid
        # Any attempted reference-map load would fail this end-to-end test.
        with (tempfile.TemporaryDirectory() as folder,
              patch.dict(os.environ, {'CMPE185_MAPPING_WINDOW': '0'}),
              patch.object(OccupancyGrid, 'from_files', side_effect=AssertionError('reference map leakage'))):
            run_slam_mission(config, goals, Path(folder), FakeRobot)
            self.assertTrue(FakeRobot.instance.done)
            self.assertEqual(FakeRobot.instance.last['mission_goal_index'], 4)
            self.assertEqual(FakeRobot.instance.collisions, 0)
            self.assertTrue(any('mode: slam' in line for line in
                                FakeRobot.instance.devices['student display'].texts))
            mapping = next(Path(folder).rglob('learned_map.csv'))
            self.assertGreater(mapping.stat().st_size, 100)
            self.assertEqual(len(list(Path(folder).rglob('student.csv'))), 1)


if __name__ == '__main__':
    unittest.main()
