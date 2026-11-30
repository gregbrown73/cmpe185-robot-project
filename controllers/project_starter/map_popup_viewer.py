"""Responsive, standalone learned-map viewer (no third-party GUI packages).

Usage: python controllers/project_starter/map_popup_viewer.py results/run_.../mapping
Tk receives atomic PPM and JSON snapshots from the robot process. The
original MCL/static-map display is unaffected. The map always fits the
available canvas, including when the user resizes the popup.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tkinter as tk


def fit_image_to_canvas(image_width: int, image_height: int,
                        canvas_width: int, canvas_height: int, padding: int = 10):
    """Return safe (zoom, subsample, left, top, width, height) integers.

    Tk's standard-library PhotoImage supports rational pixel scaling via
    ``zoom(n).subsample(d)``. Using a small denominator is fast and permits
    fractional scaling, while always fitting *both* dimensions.
    """
    if min(image_width, image_height, canvas_width, canvas_height) <= 0:
        raise ValueError('All image and canvas dimensions must be positive')
    usable_width = max(1, canvas_width - 2 * padding)
    usable_height = max(1, canvas_height - 2 * padding)
    best_numerator, best_denominator = 0, 1
    # Keep temporary zoomed images bounded in size. These images are only a
    # few hundred pixels across (160x120 at 5 cm resolution).
    for denominator in range(1, 7):
        numerator = min(24, usable_width * denominator // image_width,
                        usable_height * denominator // image_height)
        if numerator > 0 and (best_numerator == 0 or
                              numerator * best_denominator > best_numerator * denominator or
                              (numerator * best_denominator == best_numerator * denominator
                               and numerator < best_numerator)):
            best_numerator, best_denominator = numerator, denominator
    if best_numerator == 0:
        # This tiny-canvas fallback is rarely needed; use PhotoImage's largest
        # practical integer subsample and clip only if the canvas is < 1 cell.
        best_numerator, best_denominator = 1, max(
            1, math.ceil(image_width / usable_width),
            math.ceil(image_height / usable_height))
    result_width = (image_width * best_numerator + best_denominator - 1) // best_denominator
    result_height = (image_height * best_numerator + best_denominator - 1) // best_denominator
    # ``PhotoImage.subsample`` rounds up for incomplete source pixel blocks.
    left = max(0, (canvas_width - result_width) // 2)
    top = max(0, (canvas_height - result_height) // 2)
    return best_numerator, best_denominator, left, top, result_width, result_height


def resolve_view(requested: str, has_reference: bool) -> str:
    """Use the reference-map overlay only in MCL mode, never full SLAM."""
    return 'static_dynamic' if requested == 'static_dynamic' and has_reference else 'learned'


class MapViewer:
    def __init__(self, folder: Path, title: str):
        self.folder = folder
        self.root = tk.Tk()
        self.root.title(title)
        # Default to a compact window anchored at the lower-left corner.
        # Do not move it again after the user drags or resizes it.
        w, h = 540, 460
        screen_h = self.root.winfo_screenheight()
        self.root.geometry(f'{w}x{h}+24+{max(28, screen_h - h - 75)}')
        self.root.minsize(400, 340)

        self.reference_img = None
        self.reference_meta = None
        self.source_img = None
        self.scaled_img = None
        self.meta = None
        self.last_key = None
        self.last_reference_key = None
        self.redraw_pending = False
        # No toggle: occupancy mapping draws its known static backdrop plus
        # observed moving obstacles; SLAM draws only learned geometry.
        self.canvas = tk.Canvas(self.root, bg='#d2d5db', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, padx=9, pady=(0, 0))
        self.caption = tk.StringVar(value='Waiting for LiDAR map updates ...')
        self.caption_label = tk.Label(
            self.root, textvariable=self.caption, anchor='w', padx=12,
            font=('Consolas', 9), justify='left', wraplength=800,
        )
        self.caption_label.pack(fill='x', pady=7)
        self.canvas.bind('<Configure>', self.on_canvas_resize)
        self.root.after(250, self.refresh)

    def on_canvas_resize(self, event):
        self.caption_label.configure(wraplength=max(280, event.width - 30))
        self.schedule_redraw()

    def schedule_redraw(self):
        if not self.redraw_pending:
            self.redraw_pending = True
            self.root.after(70, self.redraw)

    def refresh(self):
        metadata_path = self.folder / 'live.json'
        image_path = self.folder / 'live.ppm'
        try:
            # Only occupancy_mapping publishes this optional reference
            # image. SLAM never receives or reads the provided building map.
            ref_ppm = self.folder / 'reference_map.ppm'
            ref_json = self.folder / 'reference_map.json'
            if ref_ppm.exists() and ref_json.exists():
                ref_stat = ref_ppm.stat()
                ref_key = (ref_stat.st_mtime_ns, ref_stat.st_size)
                if ref_key != self.last_reference_key:
                    self.reference_meta = json.loads(ref_json.read_text(encoding='utf-8'))
                    self.reference_img = tk.PhotoImage(file=str(ref_ppm))
                    self.last_reference_key = ref_key
                    self.schedule_redraw()
            stat = image_path.stat()
            key = (stat.st_mtime_ns, stat.st_size)
            if key != self.last_key and metadata_path.exists():
                # Each file is replaced atomically by the controller publisher.
                meta = json.loads(metadata_path.read_text(encoding='utf-8'))
                source_img = tk.PhotoImage(file=str(image_path))
                if (source_img.width() != int(meta['width']) or
                        source_img.height() != int(meta['height'])):
                    raise ValueError('Learned-map pixels and metadata disagree')
                self.meta = meta
                self.source_img = source_img
                self.last_key = key
                self.schedule_redraw()
        except (OSError, KeyError, TypeError, ValueError, tk.TclError,
                json.JSONDecodeError):
            # An interrupted snapshot must never stop navigation or the viewer.
            pass
        self.root.after(650, self.refresh)

    def redraw(self):
        self.redraw_pending = False
        overlay = self.meta or {}
        picture = self.source_img
        image_meta = self.meta
        if picture is None or image_meta is None:
            return
        view = overlay.get('view_mode', 'learned')
        use_reference = view == 'static_dynamic' and self.reference_img is not None
        use_empty = view == 'dynamic_only'
        if use_reference:
            picture = self.reference_img
            image_meta = self.reference_meta
        elif use_empty:
            # Keep the previous fallback view for old published snapshots.
            picture = self.source_img
            image_meta = self.meta
        else:
            picture = self.source_img
            image_meta = self.meta
        width, height = int(image_meta['width']), int(image_meta['height'])
        canvas_width = max(1, self.canvas.winfo_width())
        canvas_height = max(1, self.canvas.winfo_height())
        numerator, denominator, _, _, _, _ = fit_image_to_canvas(
            width, height, canvas_width, canvas_height)
        enlarged = picture.zoom(numerator, numerator)
        self.scaled_img = enlarged.subsample(denominator, denominator)
        shown_width, shown_height = self.scaled_img.width(), self.scaled_img.height()
        left = max(0, (canvas_width - shown_width) // 2)
        top = max(0, (canvas_height - shown_height) // 2)
        self.canvas.delete('all')
        self.canvas.create_image(left, top, image=self.scaled_img, anchor='nw')
        self.canvas.create_rectangle(
            left, top, left + shown_width, top + shown_height,
            outline='#8c929a', width=1)
        if use_empty:
            self.canvas.create_rectangle(left, top, left + shown_width, top + shown_height,
                                         fill='#fafaf8', outline='#8c929a', width=1)
        ox, oy = image_meta['origin'][:2]
        res = float(image_meta['resolution'])

        def pix(xy):
            x, y = xy[:2]
            return (left + (float(x) - ox) / (res * width) * shown_width,
                    top + (height - (float(y) - oy) / res) / height * shown_height)

        # A first unexpected return appears as a translucent-looking amber
        # square, before persistence/route blockage is confirmed. These
        # candidates are NEVER used for A*; only solid red cells are.
        if view in ('static_dynamic', 'dynamic_only'):
            cell_size = float(overlay.get('dynamic_cell_size_m') or res)
            for point in overlay.get('candidate_dynamic_obstacles') or []:
                x0, y0 = pix((point[0] - cell_size / 2, point[1] + cell_size / 2))
                x1, y1 = pix((point[0] + cell_size / 2, point[1] - cell_size / 2))
                self.canvas.create_rectangle(x0, y0, x1, y1,
                                             fill='#ffbb73', outline='#f29c38', width=1)
        # Red squares are confirmed obstacle evidence, not Supervisor pose.
        if overlay.get('confirmed_dynamic_obstacles'):
            cell_size = float(overlay.get('dynamic_cell_size_m') or res)
            for point in overlay.get('confirmed_dynamic_obstacles') or []:
                x0, y0 = pix((point[0] - cell_size / 2, point[1] + cell_size / 2))
                x1, y1 = pix((point[0] + cell_size / 2, point[1] - cell_size / 2))
                self.canvas.create_rectangle(x0, y0, x1, y1,
                                             fill='#ed3045', outline='#b91c1c', width=1)

        pose = overlay.get('pose')
        path = overlay.get('route') or []
        if path:
            # Solid blue: A* segments. Pale dashed blue: current robot pose
            # to next follower target (not a collision-checked direct route).
            points = [pix(xy) for xy in path]
            for first, second in zip(points, points[1:]):
                self.canvas.create_line(*first, *second, fill='#2563eb', width=2)
            if pose:
                self.canvas.create_line(*pix(pose), *points[0],
                                        fill='#60a5fa', width=2, dash=(4, 5))

        for goal in overlay.get('goals') or []:
            point = goal.get('position') if isinstance(goal, dict) else goal
            name = goal.get('name', '?') if isinstance(goal, dict) else '?'
            x, y = pix(point)
            self.canvas.create_oval(x - 6, y - 6, x + 6, y + 6,
                                    outline='#e75c12', width=2)
            self.canvas.create_text(x + 10, y - 10, text=name, anchor='sw',
                                    fill='#cd3f12', font=('Arial', 10, 'bold'))
        pose = overlay.get('pose')
        if pose:
            x, y = pix(pose)
            self.canvas.create_oval(x - 5, y - 5, x + 5, y + 5,
                                    fill='#b81a2f', outline='white')
            distance = 17
            self.canvas.create_line(
                x, y, x + distance * math.cos(pose[2]),
                y - distance * math.sin(pose[2]), fill='#b81a2f',
                width=3, arrow='last')
        if view in ('static_dynamic', 'dynamic_only'):
            count = len(overlay.get('confirmed_dynamic_obstacles') or [])
            self.caption.set(
                f'Occupancy mapping | known walls + {count} confirmed obstacle cells\n'
                'Amber: first LiDAR hit | Red: confirmed, persistent obstacle\n'
                'Blue: active A* route | Dashes: robot to next route point')
        else:
            self.caption.set(
                f"SLAM learned map | LiDAR scans: {overlay.get('scans', 0)}\n"
                f"{overlay.get('status', '')}\n"
                'White: observed free | Dark: learned walls | Gray: unknown\n'
                'Red: previously free -> occupied | Blue: learned-map A* route\n'
                'Dashes: robot to next route point')



def main():
    folder = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path.cwd()
    title = sys.argv[2] if len(sys.argv) > 2 else 'CMPE185 Occupancy Mapping / SLAM'
    MapViewer(folder, title).root.mainloop()


if __name__ == '__main__':
    main()
