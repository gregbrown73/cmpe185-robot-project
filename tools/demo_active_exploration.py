"""Show one static-map active-recovery decision, without Webots.

Example hypotheses are deliberately illustrative and NOT ground truth.  This
script is an offline smoke test for candidate generation and map clearance.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "project_starter"))

from active_exploration import ActiveExplorationPlanner  # noqa: E402
from occupancy_grid import OccupancyGrid  # noqa: E402
from odometry import Pose2D  # noqa: E402


def main() -> None:
    grid = OccupancyGrid.from_files(ROOT / "maps" / "building_map.yaml")
    safety_grid = grid.inflated(.075)
    hypotheses = [
        (.5, Pose2D(-2.2, -2.0, 0.0)),
        (.5, Pose2D(2.2, -2.0, 0.0)),
    ]
    planner = ActiveExplorationPlanner()
    action = planner.choose(hypotheses, grid, safety_grid=safety_grid)
    if action is None:
        print("No sufficiently informative, safe translation: fixed-pattern fallback")
    else:
        print(f"Selected relative turn: {action.turn_rad:+.3f} rad")
        print(f"Then translate: {action.distance_m:.3f} m")
        print(f"Predicted scan-separation gain: {action.predicted_gain:.3f}")
        print("Real Webots must still enforce LiDAR obstacle clearance.")


if __name__ == "__main__":
    main()
