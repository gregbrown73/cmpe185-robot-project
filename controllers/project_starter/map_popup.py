"""Independent Tk mapping window and controller-side nonblocking publisher.

No GUI toolkit is imported by the robot controller. The viewer runs in a
separate Python process and only reads learned-map artifacts. If Tk is absent
or Webots runs headlessly the main robot keeps working and saves maps.
"""
from __future__ import annotations

import os
import json
from pathlib import Path
import subprocess
import sys

from mapping import _replace_snapshot_with_retry


class MapPopupPublisher:
    def __init__(self, folder, *, enabled=True, title='CMPE185 Learned Map',
                 view_mode='learned'):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.enabled = bool(enabled) and os.environ.get('CMPE185_MAPPING_WINDOW', '1') != '0'
        self.title = title
        if view_mode not in ('learned', 'dynamic_only', 'static_dynamic'):
            raise ValueError('Unknown popup view')
        self.view_mode = view_mode
        self.process = None
        self.last_publish_s = -1e9
        self._exit_reported = False
        self.static_view_available = False

    def set_static_map(self, static_grid):
        """Export the provided *un-inflated* static map as a popup-only layer.

        Called only from the MCL + A* controller path. Never used in SLAM,
        and never supplied to the independently learned occupancy grid.
        """
        palette_free = (250, 250, 248)
        palette_wall = (37, 44, 57)
        palette_unknown = (174, 182, 191)
        pixels = bytearray()
        for row in static_grid.cells:
            for value in row:
                color = (palette_unknown if value < 0 else
                         palette_wall if value >= static_grid.occupied_value else
                         palette_free)
                pixels.extend(color)
        target_ppm = self.folder / 'reference_map.ppm'
        temp_ppm = self.folder / 'reference_map.ppm.tmp'
        temp_ppm.write_bytes(
            f'P6\n{static_grid.width} {static_grid.height}\n255\n'.encode('ascii')
            + bytes(pixels)
        )
        _replace_snapshot_with_retry(temp_ppm, target_ppm)
        metadata = {
            'width': static_grid.width, 'height': static_grid.height,
            'resolution': static_grid.resolution,
            'origin': [static_grid.origin_x, static_grid.origin_y, 0.0],
            'source': 'provided_static_map_for_MCL_Astar_view_only',
        }
        tmp = self.folder / 'reference_map.json.tmp'
        tmp.write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
        _replace_snapshot_with_retry(tmp, self.folder / 'reference_map.json')
        self.static_view_available = True

    def launch(self):
        if not self.enabled:
            return False
        viewer = Path(__file__).with_name('map_popup_viewer.py')
        log_path = self.folder / 'popup.log'
        try:
            # Tk or display failures happen in the child *after* Popen has
            # returned. Save its traceback instead of silently discarding it.
            flags = getattr(subprocess, 'CREATE_NEW_PROCESS_GROUP', 0) if os.name == 'nt' else 0
            with log_path.open('a', encoding='utf-8') as log:
                log.write(f'Launching {viewer} with {sys.executable}\n')
                log.flush()
                self.process = subprocess.Popen(
                    [sys.executable, str(viewer), str(self.folder), self.title],
                    cwd=str(viewer.parent), stdout=log,
                    stderr=subprocess.STDOUT, creationflags=flags,
                )
            print(f'[MAPPING] Independent learned-map window started (PID {self.process.pid}).',
                  flush=True)
            return True
        except (OSError, ValueError) as exc:
            print(f'[MAPPING] Popup unavailable ({exc}); see {log_path}; '
                  'map files will still be saved.', flush=True)
            self.enabled = False
            return False

    def _report_early_exit(self):
        if self.process is None or self._exit_reported:
            return
        exit_code = self.process.poll()
        if exit_code is not None:
            self._exit_reported = True
            print(f'[MAPPING] Popup viewer exited (code {exit_code}); '
                  f'check {self.folder / "popup.log"}. '
                  'Mapping data is still being saved.', flush=True)

    def close(self):
        """Close the independently spawned viewer when its robot run ends."""
        if self.process is None:
            return
        if self.process.poll() is None:
            try:
                self.process.terminate()
            except OSError:
                pass
        self.process = None

    def publish(self, mapper, time_s, pose, goals, route=(), status='', *,
                interval_s=0.70, final=False, dynamic_points=(),
                dynamic_ttl_s=None, dynamic_cell_size_m=None,
                candidate_dynamic_points=()):
        self._report_early_exit()
        if not final and time_s - self.last_publish_s < interval_s:
            return False
        annotations = {'view_mode': self.view_mode}
        if dynamic_points or self.view_mode in ('dynamic_only', 'static_dynamic'):
            annotations.update({
                'confirmed_dynamic_obstacles': [list(map(float, xy)) for xy in dynamic_points],
                'candidate_dynamic_obstacles': [list(map(float, xy)) for xy in candidate_dynamic_points],
                'dynamic_ttl_s': dynamic_ttl_s,
                'dynamic_cell_size_m': dynamic_cell_size_m,
                'reference_map_available': self.static_view_available,
            })
        try:
            mapper.save(self.folder, basename='live', pose=pose, goals=goals,
                        route=route, status=status, include_csv=False,
                        extra_metadata=annotations)
        except OSError as exc:
            print(f'[MAPPING] Failed to update popup snapshot: {exc}', flush=True)
            return False
        self.last_publish_s = time_s
        if final:
            mapper.save(self.folder, basename='learned_map', pose=pose, goals=goals,
                        route=route, status=status, include_csv=True)
        return True
