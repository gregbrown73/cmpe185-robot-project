#!/usr/bin/env python3
r"""Open the interactive Webots mapping or SLAM demo in FAST simulation mode.

Windows example (run from the project root):
    py tools\launch_mapping_demo.py --mode occupancy_mapping
    py tools\launch_mapping_demo.py --mode slam
    py tools\launch_mapping_demo.py --mode off  # original MCL + A* without extension

Uses a correctly quoted subprocess environment to avoid CMD's trailing-space
``set VAR=value &&`` bug. Unlike Task 9/10 experiment tools, this launcher
enables the independent live mapping window for the two extension modes.
Use --mode off for the original MCL + A* control path without the popup.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'worlds' / 'cmpe185_indoor_delivery.wbt'


def default_webots():
    executable = shutil.which('webots.exe') or shutil.which('webots')
    if executable:
        return Path(executable)
    for base in (os.environ.get('LOCALAPPDATA'), os.environ.get('PROGRAMFILES')):
        if base:
            for relative in ('Programs/Webots/msys64/mingw64/bin/webots.exe',
                             'Webots/msys64/mingw64/bin/webots.exe'):
                candidate = Path(base) / relative
                if candidate.is_file():
                    return candidate
    return None


def build_command(webots, *, fast=True, no_rendering=False):
    command = [str(webots)]
    if fast:
        command.append('--mode=fast')
    if no_rendering:
        command.append('--no-rendering')
    command.append(str(WORLD))
    return command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('off', 'occupancy_mapping', 'slam'),
                        default='slam',
                        help='navigation/extension mode (default slam; off = original MCL + A*)')
    parser.add_argument('--webots', type=Path, default=default_webots(),
                        help='path to webots.exe if not auto-discovered')
    parser.add_argument('--realtime', action='store_true',
                        help='disable FAST mode (use normal Webots real-time pacing)')
    parser.add_argument('--no-rendering', action='store_true',
                        help='disable 3D rendering to reduce load; learned-map popup remains enabled')
    args = parser.parse_args(argv)
    if not WORLD.is_file():
        parser.error(f'Webots world not found: {WORLD}')
    if args.webots is None or not args.webots.is_file():
        parser.error('Webots executable not found. Pass --webots "C:\\path\\to\\webots.exe"')
    env = os.environ.copy()
    env['CMPE185_MAPPING_MODE'] = args.mode
    env['CMPE185_MAPPING_WINDOW'] = '0' if args.mode == 'off' else '1'
    command = build_command(args.webots, fast=not args.realtime,
                            no_rendering=args.no_rendering)
    print(f'[DEMO] Mode: {args.mode}', flush=True)
    print(f'[DEMO] Webots: {args.webots}', flush=True)
    print(f'[DEMO] Simulation: {"FAST (hardware-limited)" if not args.realtime else "real-time"}', flush=True)
    if args.mode == 'off':
        print('[DEMO] Original MCL + A*; no mapping popup.', flush=True)
    else:
        print('[DEMO] Independent learned-map popup will launch when Play is pressed.', flush=True)
    if args.no_rendering:
        print('[DEMO] 3D rendering disabled to save CPU; the map popup remains enabled.', flush=True)
    try:
        subprocess.Popen(command, cwd=str(ROOT), env=env)
    except OSError as exc:
        parser.error(f'Failed to launch Webots: {exc}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
