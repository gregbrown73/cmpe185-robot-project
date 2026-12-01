"""Reproducible, *evaluation-side only* physical scenario variations.

The student robot never imports this module. Each five-seed block tests five
curated perturbations with fixed HOME/A/B/C and unchanged building geometry.
Locations are validated against the fine static grid BEFORE starting Webots.
"""
from __future__ import annotations

import math
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]

# Deliberately chosen interior spaces, not arbitrary random cells. Angles (rad)
# are varied as well as positions. Keep these anchored to the *world* layout.
UNCERTAIN_START_POSES = (
    (2.00, 1.65, -0.90),
    (-2.65, 1.65, 0.55),
    (2.75, -1.60, 1.10),
    (-2.70, -1.55, -1.20),
    (1.80, -1.70, 2.35),
)
KIDNAP_POSES = (
    (0.90, -2.10, math.pi),
    (-2.60, 1.80, -1.60),
    (2.40, 1.80, 2.40),
    (-2.60, -1.70, 0.60),
    (2.50, -1.70, -2.40),
)
# Center of 0.45 m square obstacle crossing the HOME -> A approach.
# Each center intersects BOTH the 23-waypoint and initial A* route after
# first planning, so all five blocked-route cases exercise actual avoidance.
# All remain absent from the known occupancy map; Supervisor alone moves it.
BLOCKER_POSES = (
    (-2.20, 0.00),
    (-2.17, 0.13),
    (-2.22, -0.16),
    (-2.18, 0.28),
    (-2.23, -0.28),
)


def variant_for_seed(seed: int, *, anchor: int = 1) -> dict:
    """Stable one-of-five variant; adjacent experiment seeds cover all five."""
    index = (int(seed) - anchor) % len(UNCERTAIN_START_POSES)
    return {
        'variant_index': index,
        'uncertain_start_pose': list(UNCERTAIN_START_POSES[index]),
        'kidnap_pose': list(KIDNAP_POSES[index]),
        'blocker_pose': list(BLOCKER_POSES[index]),
        'kidnap_time_s': float((25, 32, 39, 46, 53)[index]),
        # Seed 5 used to place at 20 s. In the frozen 50-run matrix the
        # robot was already at (-2.36,-0.50) while the 0.45 m box appeared
        # at (-2.23,-0.28), creating immediate physical overlap/contact.
        # Place that same route-blocking box two seconds earlier, before the
        # robot reaches it; all methods still receive the identical fixture.
        'blocker_place_s': float((12, 14, 16, 18, 18)[index]),
        'blocker_release_s': float((330, 360, 390, 420, 450)[index]),
    }


def validate_variants(map_path: Path | None = None) -> None:
    """Fail closed if any seeded location intersects a wall or map boundary."""
    import sys
    sys.path.insert(0, str(PROJECT_ROOT / 'controllers' / 'project_starter'))
    from occupancy_grid import OccupancyGrid

    grid = OccupancyGrid.from_files(map_path or (PROJECT_ROOT / 'maps' / 'building_map_fine.yaml'))
    # Robot radius 0.037m + generous 0.15m placement margin. The movable
    # obstacle has a 0.45m square footprint; half diagonal + 0.04m margin.
    specs = (
        ('uncertain', UNCERTAIN_START_POSES, 0.19),
        ('kidnap', KIDNAP_POSES, 0.19),
        ('blocker', BLOCKER_POSES, math.hypot(.225, .225) + .04),
    )
    for kind, locations, clearance in specs:
        if len(locations) != 5:
            raise ValueError(f'{kind}: expected five locations')
        for location in locations:
            if not all(math.isfinite(float(v)) for v in location):
                raise ValueError(f'{kind}: invalid coordinate {location}')
            if not grid.footprint_clear(float(location[0]), float(location[1]), clearance):
                raise ValueError(f'{kind}: unsafe or out-of-bounds location {location}')
            if kind != 'blocker' and math.hypot(location[0] + 3.2, location[1] + 2.2) < 0.5:
                raise ValueError(f'{kind}: too near initial HOME {location}')
    if len({tuple(x) for x in BLOCKER_POSES}) != 5:
        raise ValueError('blocker positions must be distinct')
    # All blocker placements need to obstruct the *actual* initial A route,
    # not simply be in a valid empty cell somewhere else in the building.
    from planning import SUCCESS, plan_world_path
    from json import loads
    wp = loads((PROJECT_ROOT / 'maps' / 'waypoints.json').read_text(encoding='utf-8'))
    start = tuple(wp['home']['position'])
    first_goal = tuple(wp['delivery_goals'][0]['position'])
    route, status = plan_world_path(grid.inflated(0.20), start, first_goal)
    if status != SUCCESS or len(route) < 2:
        raise ValueError('could not evaluate seeded blocker against initial A* route')
    baseline = [tuple(point) for point in wp['baseline_waypoints'][:5]]
    def segment_distance(point, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        fraction = max(0.0, min(1.0,
            ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy)
            / max(1e-12, dx * dx + dy * dy)))
        return math.hypot(point[0] - a[0] - fraction * dx,
                          point[1] - a[1] - fraction * dy)
    # Obstacle half-width 0.225 m; allow footprint margin of 0.02 m.
    for point in BLOCKER_POSES:
        for label, path in (('A*', route), ('baseline', baseline)):
            minimum = min(segment_distance(point, a, b)
                          for a, b in zip(path, path[1:]))
            if minimum > 0.245:
                raise ValueError(f'blocker {point} does not intersect {label} initial path')
