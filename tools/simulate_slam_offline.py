#!/usr/bin/env python3
"""Offline approximate LiDAR/encoder smoke test, NOT a Webots acceptance test.

Only the simulated sensors/collision checker load the reference occupancy
map. The real SLAM controller receives LiDAR/encoders and goal coordinates,
never reference occupancy or ground truth. Uses simplified physics; a passing
run cannot replace the required live Webots mission check.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from occupancy_grid import OccupancyGrid  # noqa
from slam_runtime import run_slam_mission  # noqa


class FakeMotor:
    def __init__(self):
        self.velocity = 0.
    def setPosition(self, position):
        pass
    def setVelocity(self, velocity):
        self.velocity = float(velocity)
    def setAcceleration(self, acceleration):
        pass


class FakeEncoder:
    def __init__(self, robot, index):
        self.robot, self.index = robot, index
    def enable(self, time_step):
        pass
    def getValue(self):
        return self.robot.encoder[self.index]


class FakeLidar:
    def __init__(self, robot):
        self.robot = robot
    def enable(self, time_step):
        pass
    def enablePointCloud(self):
        pass
    def getPointCloud(self):
        robot = self.robot
        x, y, theta = robot.pose
        points = []
        for beam in range(robot.beam_count):
            local_angle = 2 * math.pi * beam / robot.beam_count
            global_angle = theta + local_angle
            dx, dy = math.cos(global_angle), math.sin(global_angle)
            distance = robot.max_range
            step_m = 0.04
            for i in range(1, int(robot.max_range / step_m) + 1):
                ray_d = i * step_m
                if robot.static_grid.world_occupied(x + dx * ray_d, y + dy * ray_d):
                    distance = ray_d
                    break
            points.append(SimpleNamespace(x=distance * math.cos(local_angle),
                                          y=distance * math.sin(local_angle), z=0.))
        return points


class FakeEmitter:
    def __init__(self, robot):
        self.robot = robot
    def send(self, packet):
        self.robot.last_telemetry = json.loads(packet)
        if self.robot.last_telemetry.get('mission_complete'):
            self.robot.complete = True


class FakeRobot:
    instance = None
    static_grid = None
    initial_pose = None
    beam_count = 72
    max_time_s = 600.
    max_range = 4.

    def __init__(self):
        self.left, self.right = FakeMotor(), FakeMotor()
        self.encoder = [0., 0.]
        self.pose = list(self.initial_pose)
        self.time = 0.
        self.step_count = 0
        self.collisions = 0
        self.complete = False
        self.last_telemetry = {}
        self.devices = {
            'left wheel motor': self.left, 'right wheel motor': self.right,
            'left wheel sensor': FakeEncoder(self, 0),
            'right wheel sensor': FakeEncoder(self, 1),
            'lidar': FakeLidar(self), 'emitter': FakeEmitter(self),
        }
        FakeRobot.instance = self

    def getBasicTimeStep(self):
        return 64
    def getDevice(self, name):
        return self.devices[name]
    def getTime(self):
        return self.time

    def step(self, time_step):
        if self.complete or self.time >= self.max_time_s:
            return -1
        dt = time_step / 1000.
        dl, dr = self.left.velocity * dt * .02, self.right.velocity * dt * .02
        distance, angle = (dl + dr) / 2, (dr - dl) / .05691
        heading = self.pose[2] + angle / 2
        nx = self.pose[0] + distance * math.cos(heading)
        ny = self.pose[1] + distance * math.sin(heading)
        if self.static_grid.footprint_clear(nx, ny, .04):
            self.pose[0], self.pose[1] = nx, ny
        else:
            self.collisions += 1
        self.pose[2] = (self.pose[2] + angle + math.pi) % (2 * math.pi) - math.pi
        self.encoder[0] += dl / .02
        self.encoder[1] += dr / .02
        self.time += dt
        self.step_count += 1
        if self.step_count % 600 == 0:
            print(f'[OFFLINE] t={self.time:.1f}s pos=({nx:.2f},{ny:.2f}) '
                  f'goal={self.last_telemetry.get("mission_goal_index")} '
                  f'state={self.last_telemetry.get("controller_state")}', flush=True)
        return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=550.)
    parser.add_argument('--beams', type=int, default=72)
    parser.add_argument('--output', type=Path, help='folder for synthetic diagnostic run')
    args = parser.parse_args()
    config = json.loads((ROOT / 'config' / 'project_config.json').read_text(encoding='utf-8'))
    waypoints = json.loads((ROOT / 'maps' / 'waypoints.json').read_text(encoding='utf-8'))
    FakeRobot.static_grid = OccupancyGrid.from_files(ROOT / 'maps' / 'building_map_fine.yaml')
    FakeRobot.initial_pose = tuple(config['coordinate_frame']['initial_pose'])
    FakeRobot.max_time_s = args.seconds
    FakeRobot.beam_count = args.beams
    os.environ['CMPE185_MAPPING_WINDOW'] = '0'
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
        run_slam_mission(config, waypoints, args.output, FakeRobot)
    else:
        with tempfile.TemporaryDirectory() as td:
            run_slam_mission(config, waypoints, Path(td), FakeRobot)
    robot = FakeRobot.instance
    print(f'[OFFLINE] complete={robot.complete} time={robot.time:.1f}s '
          f'goals={robot.last_telemetry.get("mission_goal_index")} '
          f'collisions={robot.collisions} truth_pose={robot.pose} '
          f'est_pose={robot.last_telemetry.get("estimate")}', flush=True)
    return 0 if robot.complete else 2


if __name__ == '__main__':
    raise SystemExit(main())
