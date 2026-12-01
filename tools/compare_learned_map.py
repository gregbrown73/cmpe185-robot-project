#!/usr/bin/env python3
"""OFFLINE learned-map comparison against instructor static geometry.

This program is for evaluation only. The robot's mapper and SLAM controller
never import this tool, nor does this tool modify or feed their beliefs.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'controllers' / 'project_starter'))
from occupancy_grid import OccupancyGrid  # noqa


def evaluate(learned, reference):
    tp = fp = fn = tn = unknown = 0
    for r in range(learned.height):
        for c in range(learned.width):
            v = learned.cells[r][c]
            x, y = learned.cell_to_world(r, c)
            rr, cc = reference.world_to_cell(x, y)
            if not reference.in_bounds(rr, cc):
                continue
            if v == -1:
                unknown += 1
                continue
            actual = reference.occupied(rr, cc)
            predicted = v >= learned.occupied_value
            if actual and predicted: tp += 1
            elif actual: fn += 1
            elif predicted: fp += 1
            else: tn += 1
    n = tp + fp + fn + tn
    return dict(observed_cells=n, unknown_cells=unknown,
                observed_fraction=n / (n + unknown) if n + unknown else None,
                accuracy=(tp + tn) / n if n else None,
                occupied_precision=tp / (tp + fp) if tp + fp else None,
                occupied_recall=tp / (tp + fn) if tp + fn else None,
                occupied_iou=tp / (tp + fp + fn) if tp + fp + fn else None,
                true_positive=tp, false_positive=fp, false_negative=fn, true_negative=tn,
                note='Reference geometry is for offline evaluation only; dynamic blocker is not in reference.')


def compare(map_dir, reference_path=None):
    map_dir = Path(map_dir)
    metadata = json.loads((map_dir / 'learned_map.json').read_text(encoding='utf-8'))
    import csv
    with (map_dir / 'learned_map.csv').open(newline='', encoding='utf-8') as f:
        cells = [[int(value) for value in row] for row in csv.reader(f)]
    learned = OccupancyGrid(cells, float(metadata['resolution']),
                            float(metadata['origin'][0]), float(metadata['origin'][1]))
    reference = OccupancyGrid.from_files(reference_path or ROOT / 'maps' / 'building_map_fine.yaml')
    report = evaluate(learned, reference)
    (map_dir / 'offline_map_evaluation.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mapping_folder', type=Path, help='results/run_.../mapping')
    args = p.parse_args()
    print(json.dumps(compare(args.mapping_folder), indent=2))


if __name__ == '__main__':
    main()
