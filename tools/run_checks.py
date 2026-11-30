#!/usr/bin/env python3
"""Focused local checks for daily development; complete regressions before push.

No Webots installation or third-party packages required. Full mode retains
all unique unit and integration regression cases under tests/.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / "tests"

# Representative component and integration gates for quick iteration. The
# complete suite is still required before committing the T5-T8 milestone.
QUICK_MODULES = (
    "test_task5",
    "test_t5_false_tracking_guard",
    "test_task6",
    "test_task7",
    "test_task3",
    "test_task67_merge_integration",
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="run all tests instead of the focused quick selection")
    parser.add_argument("--baseline", action="store_true", help="also run deterministic mission in a temporary folder")
    args = parser.parse_args()

    # Offline unit tests use mock Webots controllers; never start real GUI
    # processes during regression checks even if interactive mapping is on.
    os.environ['CMPE185_MAPPING_WINDOW'] = '0'
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(TESTS))
    loader = unittest.TestLoader()
    if args.full:
        suite = loader.discover(start_dir=str(TESTS), pattern="test_*.py")
    else:
        suite = unittest.TestSuite(loader.loadTestsFromName(name) for name in QUICK_MODULES)
    print(f"[CHECKS] {'FULL' if args.full else 'QUICK'} Python regression suite", flush=True)
    result = unittest.TextTestRunner(verbosity=1).run(suite)
    if not result.wasSuccessful():
        return 1

    print("[CHECKS] Static project validation", flush=True)
    if subprocess.call([sys.executable, str(ROOT / "tools" / "validate_project.py")], cwd=ROOT):
        return 1

    if args.baseline:
        print("[CHECKS] Deterministic baseline (not a Webots run)", flush=True)
        with tempfile.TemporaryDirectory(prefix="cmpe185_release_") as tmp:
            output = str(Path(tmp) / "baseline.csv")
            if subprocess.call([sys.executable, str(ROOT / "tools" / "simulate_baseline.py"),
                                "--output", output], cwd=ROOT):
                return 1

    print("[CHECKS] PASS", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
