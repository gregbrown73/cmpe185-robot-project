"""Cross-check the two asymmetrical Webots cargo props and static map.

Run: py -m unittest tests.test_static_cargo_obstacles -v
"""
from __future__ import annotations

import json
import math
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from generate_map import build_grid, cargo_rectangles  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from planning import SUCCESS, plan_world_path  # noqa: E402
from odometry import Pose2D  # noqa: E402
from simulate_baseline import STATIC_RECTANGLES, ray_rectangle_distance  # noqa: E402
from temporary_obstacles import TemporaryObstacleLayer  # noqa: E402


class StaticCargoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((ROOT / "maps/static_cargo_obstacles.json").read_text())
        cls.obstacles = cls.config["obstacles"]
        cls.grid = OccupancyGrid.from_files(ROOT / "maps/building_map.yaml")
        cls.world = (ROOT / "worlds/cmpe185_indoor_delivery.wbt").read_text()
        cls.waypoints = json.loads((ROOT / "maps/waypoints.json").read_text())

    def test_two_small_wooden_crates_with_user_marked_poses(self):
        self.assertEqual(len(self.obstacles), 2)
        self.assertEqual({box["model"] for box in self.obstacles}, {"WoodenBox"})
        self.assertEqual({box["def_name"] for box in self.obstacles}, {"STATIC_WOODEN_CRATE", "STATIC_EAST_WOODEN_CRATE"})
        self.assertEqual([(box["center_x"], box["center_y"]) for box in self.obstacles], [(-1.65, 2.375), (3.225, 0.25)])
        self.assertEqual({round(box["yaw_rad"], 6) for box in self.obstacles}, {0.0, round(math.pi / 2, 6)})
        self.assertTrue(all(box["height"] > 0.055 for box in self.obstacles))
        self.assertTrue(all(.2 <= box["size_x"] <= .3 and .2 <= box["size_y"] <= .3 for box in self.obstacles))
        self.assertTrue(all(box["height"] == .30 for box in self.obstacles))
        # The upper crate must remain separate from the north wall.
        self.assertLess(self.obstacles[0]["center_y"] + self.obstacles[0]["size_y"] / 2, 2.9)
        # Require a true rasterized free-space gap, not merely non-overlapping
        # physical boxes that end up touching after occupancy discretization.
        self.assertGreaterEqual(2.9 - (self.obstacles[0]["center_y"] +
                          self.obstacles[0]["size_y"] / 2), 0.30)
        for y in (2.55, 2.65, 2.75):
            for x in (-1.8, -1.7, -1.6):
                self.assertFalse(self.grid.world_occupied(x, y),
                                 ("north-wall free-space gap", x, y))
        # The eastern crate sits between the corridor walls, not inside them.
        self.assertGreater(self.obstacles[1]["center_y"] - self.obstacles[1]["size_x"] / 2, -.55)
        self.assertLess(self.obstacles[1]["center_y"] + self.obstacles[1]["size_x"] / 2, .55)

    def test_webots_prop_poses_and_map_spec_remain_consistent(self):
        for box in self.obstacles:
            # Require the actual model, translation, rotation, footprint and locked physics.
            pattern = r"DEF\s+" + re.escape(box["def_name"]) + r"\s+" + re.escape(box["model"]) + r"\s*\{(.*?)\n\}"
            match = re.search(pattern, self.world, flags=re.S)
            self.assertIsNotNone(match, box["def_name"])
            body = match.group(1)
            expected_translation = f'translation {box["center_x"]:g} {box["center_y"]:g} {box["height"]/2:g}'
            self.assertIn(expected_translation, body)
            self.assertIn(f'rotation 0 0 1 {box["yaw_rad"]:.12f}', body)
            self.assertIn(f'size {box["size_x"]:.2f} {box["size_y"]:.2f} {box["height"]:.2f}', body)
            self.assertIn('locked TRUE', body)
            self.assertIn('mass 0', body)
            self.assertIn(f'name "{box["name"]}"', body)
            url = f'/projects/objects/factory/containers/protos/{box["model"]}.proto'
            self.assertIn(url, self.world)
        self.assertEqual(self.grid.cells, build_grid())

    def test_both_footprints_are_occupied_and_dynamic_blocker_is_not(self):
        self.assertEqual(len(cargo_rectangles()), 2)
        for box, rect in zip(self.obstacles, cargo_rectangles()):
            self.assertTrue(self.grid.world_occupied(box["center_x"], box["center_y"]))
            xmin, xmax, ymin, ymax = rect
            # Check interior points on either side of each long axis.
            for u, v in [(0, 0), (-.20, 0), (.20, 0), (0, -.20), (0, .20)]:
                x = (xmin+xmax)/2 + u * (xmax-xmin)
                y = (ymin+ymax)/2 + v * (ymax-ymin)
                self.assertTrue(self.grid.world_occupied(x, y), (box["name"], x, y))
        self.assertFalse(self.grid.world_occupied(0, 0), "Dynamic red blocker must NOT be statically mapped")

    def test_no_goal_blocked_and_all_four_legs_work_at_020(self):
        points = [tuple(self.waypoints["home"]["position"])]
        points += [tuple(g["position"]) for g in self.waypoints["delivery_goals"]]
        points += [points[0]]
        inflated = self.grid.inflated(0.20)
        for point in points:
            self.assertFalse(inflated.world_occupied(*point), point)
        for start, goal in zip(points, points[1:]):
            route, status = plan_world_path(inflated, start, goal)
            self.assertEqual(status, SUCCESS, (start, goal))
            self.assertGreater(len(route), 1)

    def test_boxes_visible_from_center_corridor(self):
        # LiDAR maximum range is 4m. These viewpoints are generic corridor
        # sampling points, not hardcoded exploration targets for the robot.
        views = [(-2.0, 0.0), (2.0, 0.0)]
        for box, view in zip(self.obstacles, views):
            dx, dy = box["center_x"]-view[0], box["center_y"]-view[1]
            length = math.hypot(dx, dy)
            self.assertLess(length, 4.0)
            ux, uy = dx / length, dy / length
            hits = [(rect.name, ray_rectangle_distance(view[0], view[1], ux, uy, rect))
                    for rect in STATIC_RECTANGLES]
            hits = [(name, d) for name, d in hits if d is not None and d >= 0]
            nearest_name, nearest_range = min(hits, key=lambda item: item[1])
            self.assertEqual(nearest_name, box["name"], (view, hits))
            self.assertLess(nearest_range, 4.0)

    def test_static_cargo_lidar_returns_do_not_create_temporary_obstacles(self):
        layer = TemporaryObstacleLayer(confirmation_count=3, ttl_s=5.0)
        box = self.obstacles[0]
        # Observe the visible east face from within the upper-left room.
        pose = Pose2D(-1.1, 2.35, math.pi)
        right_face_x = box["center_x"] + box["size_x"]/2
        hit = (pose.x - right_face_x, 0.0)
        self.assertGreater(hit[0], 0.05)
        for i in range(5):
            layer.observe([hit], pose, self.grid, i*.1)
        self.assertEqual(layer.active_count(.5), 0)


if __name__ == "__main__":
    unittest.main()
