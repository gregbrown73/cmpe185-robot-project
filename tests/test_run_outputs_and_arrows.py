"""Offline tests for heading-arrow rendering and the grouped run interface."""
from __future__ import annotations

import csv
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))
sys.path.insert(0, str(ROOT / "tools"))

from run_storage import create_run_directory, directory_from_run_id, latest_artifact  # noqa: E402
from visualization import DisplayVisualizer, MCLDebugVisualizer  # noqa: E402
from mcl_debug import MCLDebugLogger  # noqa: E402
from experiment_logging import StudentRunLogger  # noqa: E402
from check_t5_recovery import inspect, read_csv, verify_truth  # noqa: E402
from analyze_run import choose_log  # noqa: E402


class FakeDisplay:
    def __init__(self) -> None:
        self.color = None
        self.lines = []
        self.ovals = []
        self.texts = []

    def getWidth(self): return 440
    def getHeight(self): return 440
    def setColor(self, color): self.color = color
    def setFont(self, *args): pass
    def fillRectangle(self, *args): pass
    def fillOval(self, *args): self.ovals.append((self.color, *args))
    def drawText(self, *args): self.texts.append(args[0])
    def drawLine(self, x1, y1, x2, y2):
        self.lines.append((self.color, x1, y1, x2, y2))


class FakeGrid:
    width = 100
    height = 100
    cells = []
    occupied_value = 1

    def world_to_cell(self, x, y):
        return int(50 - y), int(50 + x)


def arrow_shafts(display, px, py):
    return [(x2, y2) for color, x1, y1, x2, y2 in display.lines
            if color == 0 and (x1, y1) == (px, py)]


class RunAndArrowTests(unittest.TestCase):
    def test_direction_arrows_for_four_cardinal_angles(self):
        display = FakeDisplay()
        visualizer = DisplayVisualizer(display, FakeGrid())
        cases = [(0.0, (117, 100)),
                 (math.pi / 2, (100, 83)),
                 (math.pi, (83, 100)),
                 (-math.pi / 2, (100, 117))]
        for theta, expected in cases:
            display.lines.clear()
            visualizer._draw_heading_arrow(100, 100, theta)
            self.assertIn(expected, arrow_shafts(display, 100, 100))
            self.assertEqual(len(display.lines), 3)

    def test_student_route_display_draws_an_estimate_heading(self):
        display = FakeDisplay()
        visualizer = DisplayVisualizer(display, FakeGrid())
        estimated = SimpleNamespace(x=0, y=0, theta=math.pi / 2)
        visualizer.draw(estimated, [], [], [], 0, "mcl", "localization_active_turn", "clear")
        px, py = visualizer.world_to_pixel(0, 0)
        self.assertIn((px, py - 12), arrow_shafts(display, px, py))

    def test_student_route_shows_only_remaining_segments_and_live_pose_connector(self):
        display = FakeDisplay()
        visualizer = DisplayVisualizer(display, FakeGrid())
        path = [(-10, 0), (0, 0), (10, 0)]
        pose = SimpleNamespace(x=3, y=0, theta=0)
        visualizer.draw(
            pose, [], path, [], 1, "mcl", "drive", "clear",
            route_version=7, planning_mode="astar",
        )
        solid = [(x1, y1, x2, y2) for color, x1, y1, x2, y2 in display.lines
                 if color == 0x2563EB]
        self.assertEqual(solid, [(*visualizer.world_to_pixel(0, 0),
                                  *visualizer.world_to_pixel(10, 0))])
        connector = [(x1, y1, x2, y2) for color, x1, y1, x2, y2 in display.lines
                     if color == 0x60A5FA]
        self.assertTrue(connector)
        self.assertEqual(connector[0][:2], visualizer.world_to_pixel(3, 0))
        self.assertIn("mode: mcl | A* route v7", display.texts)
        self.assertIn("route target: 2/3", display.texts)

        # Moving without a replan moves the dashed live connector, NOT the A* path.
        display.lines.clear()
        visualizer.draw(
            SimpleNamespace(x=5, y=0, theta=0), [], path, [], 1,
            "mcl", "drive", "clear", route_version=7, planning_mode="astar",
        )
        shifted = [(x1, y1) for color, x1, y1, _, _ in display.lines
                   if color == 0x60A5FA]
        self.assertEqual(shifted[0], visualizer.world_to_pixel(5, 0))
        self.assertEqual([line[1:] for line in display.lines if line[0] == 0x2563EB], solid)

    def test_route_is_hidden_while_localization_is_untrusted(self):
        display = FakeDisplay()
        visualizer = DisplayVisualizer(display, FakeGrid())
        visualizer.draw(SimpleNamespace(x=0, y=0, theta=0), [], [(0,0),(5,0)], [],
                        0, "mcl", "localization_lost", "clear", route_active=False)
        self.assertFalse(any(color in (0x2563EB, 0x60A5FA) for color, *_ in display.lines))
        self.assertIn("route: paused (localization)", display.texts)

    def test_pose_markers_no_longer_cover_multiple_lidar_samples(self):
        display = FakeDisplay()
        visualizer = DisplayVisualizer(display, FakeGrid())
        p = SimpleNamespace(x=0, y=0, theta=0)
        visualizer.draw(p, [(0.02, 0)], [], [], 0, "mcl", "drive", "clear")
        self.assertIn((0xDC2626, *[coord - 3 for coord in visualizer.world_to_pixel(0, 0)], 6, 6), display.ovals)

    def test_shared_run_directory_and_safe_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            folder = create_run_directory(base)
            self.assertEqual(folder.parent, base / "results")
            self.assertFalse((base / "runs").exists())
            self.assertEqual(folder, directory_from_run_id(base, folder.name))
            self.assertIsNone(directory_from_run_id(base, "../../results"))
            self.assertIsNone(directory_from_run_id(base, "run_20261123_000000_000000_p1/../"))
            mcl = MCLDebugLogger(base, output_path=folder / "mcl.csv")
            p = SimpleNamespace(x=0, y=0, theta=0)
            mcl.write(0.0, p, "LOCALIZING", 0.3, {}, [])
            mcl.close()
            with StudentRunLogger(folder / "student.csv", configuration={"test": True}) as logger:
                logger.write(0.0, {"mcl_state": "LOCALIZING"})
            self.assertTrue((folder / "student.manifest.json").exists())
            self.assertEqual(latest_artifact(base, "mcl.csv"), folder / "mcl.csv")
            self.assertEqual(choose_log(base, None), folder / "student.csv")
            self.assertEqual(read_csv(folder / "mcl.csv")[0]["state"], "LOCALIZING")

    def test_newest_analysis_prefers_evaluation_when_it_exists(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            folder = create_run_directory(base)
            self.assertEqual(folder.parent, base / "results")
            self.assertFalse((base / "runs").exists())
            (folder / "student.csv").write_text("time,mcl_state\n0,LOCALIZING\n")
            (folder / "evaluation.csv").write_text("time_s,gt_x_m\n0,0\n")
            self.assertEqual(choose_log(base, None), folder / "evaluation.csv")


if __name__ == "__main__":
    unittest.main()
