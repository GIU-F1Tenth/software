"""
Interactive editor for add-only virtual walls on top of a ROS map.

    ros2 run lidar_filter virtual_wall_editor path/to/map.yaml [--walls existing.walls.yaml]

Draw polylines over gaps (or around the whole track), review automatic gap
suggestions, and save them as ``<map>.walls.yaml`` for the
``virtual_wall_filter`` node. Walls are stored in metres in the map frame.

Press ``h`` in the window for the key list.
"""

import argparse
import os
import sys
from pathlib import Path

import matplotlib
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

from lidar_filter.virtual_walls import (
    GridSpec,
    Wall,
    WallSet,
    load_walls,
    occupied_from_image,
    rasterize,
    save_walls,
    suggest_gaps,
)

HELP = """\
Virtual wall editor
  n            start a new wall (polyline)
  left click   add a point (snaps to the nearest real wall; hold shift for free placement)
  enter        finish the wall          right click  finish the wall
  backspace    undo last point          escape       cancel / deselect
  click wall   select it; drag a vertex to move it
  d / delete   delete selected wall     c            toggle closed loop
  a            suggest gaps automatically, then:
                 y accept   x reject   tab next   A accept all   escape stop
  v            toggle raster preview (what the filter sees)
  s            save                     h            this help
  scroll       zoom                     toolbar      pan / zoom (clicks are ignored while active)
Closing the window saves if there are unsaved changes."""

OUR_KEYS = {"n", "s", "c", "a", "A", "d", "y", "x", "h", "v", "backspace", "delete",
            "enter", "escape", "tab"}

WALL_COLOR = "#e0312b"
SELECTED_COLOR = "#00b7ff"
DRAFT_COLOR = "#ffd400"
PROPOSAL_COLOR = "#ff8c00"
PREVIEW_RGBA = (0.88, 0.19, 0.17, 0.35)


def load_map(yaml_path: Path):
    yaml_path = Path(yaml_path).expanduser().resolve()
    with open(yaml_path) as f:
        config = yaml.safe_load(f)
    image_path = (yaml_path.parent / config["image"]).resolve()
    image = np.array(Image.open(image_path).convert("L"))
    return image, config


def free_from_image(image: np.ndarray, config: dict) -> np.ndarray:
    img = np.asarray(image, dtype=np.float64)
    occ_prob = img / 255.0 if int(config.get("negate", 0)) else (255.0 - img) / 255.0
    return occ_prob < float(config.get("free_thresh", 0.25))


def _release_matplotlib_keys():
    """Stop matplotlib's default shortcuts (s = save figure, c = back, ...) clashing with ours."""
    for name, keys in list(matplotlib.rcParams.items()):
        if name.startswith("keymap.") and isinstance(keys, list):
            matplotlib.rcParams[name] = [k for k in keys if k not in OUR_KEYS]


class VirtualWallEditor:
    PICK_PX = 8.0  # screen pixels

    def __init__(
        self,
        map_yaml: Path,
        output_path: Path,
        walls_path: Path | None = None,
        max_gap: float = 0.8,
        snap_px: float = 6.0,
        thickness: float = 0.09,
        use_free_filter: bool = True,
    ):
        import matplotlib.pyplot as plt  # deferred so tests can pick a backend first

        self.plt = plt
        self.map_yaml = Path(map_yaml).expanduser().resolve()
        self.output_path = Path(output_path).expanduser().resolve()
        self.max_gap = float(max_gap)
        self.snap_px = float(snap_px)
        self.thickness = float(thickness)

        self.image, self.config = load_map(self.map_yaml)
        self.grid = GridSpec.from_map_config(self.config, self.image.shape)
        self.occupied = occupied_from_image(self.image, self.config)
        self.free = free_from_image(self.image, self.config) if use_free_filter else None
        if self.occupied.any():
            self._snap_dist, (self._snap_r, self._snap_c) = ndimage.distance_transform_edt(
                ~self.occupied, return_indices=True
            )
        else:
            self._snap_dist = None

        source_map = os.path.relpath(self.map_yaml, self.output_path.parent)
        if walls_path is not None and Path(walls_path).exists():
            loaded = load_walls(walls_path)
            if not loaded.grid.matches(self.grid):
                print(
                    f"warning: {walls_path} was made for a different grid; walls are kept in "
                    "metres and will be re-saved with this map's grid.",
                    file=sys.stderr,
                )
            self.walls = WallSet(grid=self.grid, walls=loaded.walls, frame_id=loaded.frame_id,
                                 source_map=source_map)
            print(f"loaded {len(self.walls.walls)} walls from {walls_path}")
        else:
            self.walls = WallSet(grid=self.grid, source_map=source_map)

        self.mode = "idle"  # idle | draw | review
        self.draft = []  # pixel coords (col, row) of the polyline being drawn
        self.draft_closed = False
        self.cursor = None
        self.selected = None
        self.drag = None  # (wall index, vertex index)
        self.proposals = []  # pixel-coord segments
        self.prop_idx = 0
        self.preview = False
        self.dirty = False

        _release_matplotlib_keys()
        self.fig, self.ax = plt.subplots(figsize=(11, 9))
        self.fig.subplots_adjust(left=0.02, right=0.98, top=0.95, bottom=0.07)
        self.ax.imshow(self.image, cmap="gray", vmin=0, vmax=255, interpolation="nearest")
        self.preview_artist = self.ax.imshow(
            np.zeros((*self.image.shape, 4)), interpolation="nearest", visible=False
        )
        self.ax.set_xticks([])
        self.ax.set_yticks([])
        self.ax.set_title(self.map_yaml.name + "  (press h for help)")
        self.status = self.fig.text(0.02, 0.02, "", fontsize=10, family="monospace")
        self.wall_artists = []
        (self.draft_artist,) = self.ax.plot([], [], "-o", color=DRAFT_COLOR, lw=2, ms=4, zorder=5)
        (self.rubber_artist,) = self.ax.plot([], [], "--", color=DRAFT_COLOR, lw=1, zorder=5)
        self.proposal_artists = []

        c = self.fig.canvas
        c.mpl_connect("button_press_event", self.on_press)
        c.mpl_connect("button_release_event", self.on_release)
        c.mpl_connect("motion_notify_event", self.on_motion)
        c.mpl_connect("key_press_event", self.on_key)
        c.mpl_connect("scroll_event", self.on_scroll)
        c.mpl_connect("close_event", self.on_close)
        self.redraw()

    # ------------------------------------------------------------ geometry

    def wall_pixels(self, wall: Wall) -> np.ndarray:
        cols, rows = self.grid.world_to_pixel(wall.points[:, 0], wall.points[:, 1])
        return np.column_stack([cols, rows])

    def pixels_to_world(self, pix) -> np.ndarray:
        pix = np.asarray(pix, dtype=np.float64).reshape(-1, 2)
        x, y = self.grid.pixel_to_world(pix[:, 0], pix[:, 1])
        return np.column_stack([x, y])

    def snap(self, col: float, row: float, free_place: bool):
        if free_place or self._snap_dist is None:
            return col, row
        r = int(np.clip(round(row), 0, self.grid.height - 1))
        c = int(np.clip(round(col), 0, self.grid.width - 1))
        if self._snap_dist[r, c] <= self.snap_px:
            return float(self._snap_c[r, c]), float(self._snap_r[r, c])
        return col, row

    def _to_screen(self, pix: np.ndarray) -> np.ndarray:
        return self.ax.transData.transform(np.asarray(pix, dtype=np.float64).reshape(-1, 2))

    def pick(self, event):
        """Return (wall index, vertex index or None) under the cursor, or None."""
        click = np.array([event.x, event.y], dtype=np.float64)
        best_vertex = None
        best_segment = None
        for wi, wall in enumerate(self.walls.walls):
            scr = self._to_screen(self.wall_pixels(wall))
            d = np.hypot(*(scr - click).T)
            vi = int(np.argmin(d))
            if d[vi] <= self.PICK_PX and (best_vertex is None or d[vi] < best_vertex[0]):
                best_vertex = (d[vi], wi, vi)
            for a, b in zip(scr[:-1], scr[1:]):
                ab = b - a
                denom = float(ab @ ab)
                t = 0.0 if denom == 0 else float(np.clip((click - a) @ ab / denom, 0, 1))
                ds = float(np.hypot(*(click - (a + t * ab))))
                if ds <= self.PICK_PX and (best_segment is None or ds < best_segment[0]):
                    best_segment = (ds, wi)
        if best_vertex is not None:
            return best_vertex[1], best_vertex[2]
        if best_segment is not None:
            return best_segment[1], None
        return None

    # ------------------------------------------------------------ drawing

    def redraw(self):
        for a in self.wall_artists + self.proposal_artists:
            a.remove()
        self.wall_artists = []
        self.proposal_artists = []

        for wi, wall in enumerate(self.walls.walls):
            pix = self.wall_pixels(wall)
            if wall.closed and len(pix) >= 3:
                pix = np.vstack([pix, pix[:1]])
            sel = wi == self.selected
            (line,) = self.ax.plot(
                pix[:, 0], pix[:, 1], "-",
                color=SELECTED_COLOR if sel else WALL_COLOR,
                lw=3 if sel else 2,
                marker="o" if sel else None, ms=5, zorder=4,
            )
            self.wall_artists.append(line)

        if self.mode == "review":
            for i, ((c0, r0), (c1, r1)) in enumerate(self.proposals):
                cur = i == self.prop_idx
                (line,) = self.ax.plot(
                    [c0, c1], [r0, r1], "-" if cur else "--",
                    color=PROPOSAL_COLOR, lw=4 if cur else 1.5, zorder=6 if cur else 3,
                )
                self.proposal_artists.append(line)

        draft = np.asarray(self.draft).reshape(-1, 2)
        if self.draft_closed and len(draft) >= 3:
            draft = np.vstack([draft, draft[:1]])
        self.draft_artist.set_data(draft[:, 0], draft[:, 1])
        self._update_rubber()

        if self.preview:
            occ = rasterize(self.grid, self.walls.walls, self.thickness)
            rgba = np.zeros((*occ.shape, 4))
            rgba[occ] = PREVIEW_RGBA
            self.preview_artist.set_data(rgba)
        self.preview_artist.set_visible(self.preview)

        self._update_status()
        self.fig.canvas.draw_idle()

    def _update_rubber(self):
        if self.mode == "draw" and self.draft and self.cursor is not None:
            (c0, r0), (c1, r1) = self.draft[-1], self.cursor
            self.rubber_artist.set_data([c0, c1], [r0, r1])
        else:
            self.rubber_artist.set_data([], [])

    def _update_status(self):
        n = len(self.walls.walls)
        parts = [f"walls: {n}", f"mode: {self.mode}"]
        if self.mode == "draw":
            parts.append(f"points: {len(self.draft)}" + (" (closed)" if self.draft_closed else ""))
            parts.append("enter/right-click finish, backspace undo, esc cancel")
        elif self.mode == "review":
            parts.append(f"proposal {self.prop_idx + 1}/{len(self.proposals)}")
            parts.append("y accept, x reject, tab next, A accept all, esc stop")
        elif self.selected is not None:
            w = self.walls.walls[self.selected]
            parts.append(f"selected: {w.id} ({len(w.points)} pts, {w.source}"
                         + (", closed" if w.closed else "") + ")")
        if self.preview:
            parts.append(f"preview {self.thickness:.2f} m")
        parts.append("unsaved" if self.dirty else "saved")
        self.status.set_text("   |   ".join(parts))

    def _center_on(self, col, row):
        x0, x1 = sorted(self.ax.get_xlim())
        y0, y1 = sorted(self.ax.get_ylim())
        if x0 <= col <= x1 and y0 <= row <= y1:
            return
        hw, hh = (x1 - x0) / 2, (y1 - y0) / 2
        self.ax.set_xlim(col - hw, col + hw)
        self.ax.set_ylim(row + hh, row - hh)  # image axes: y inverted

    # ------------------------------------------------------------ actions

    def start_draft(self):
        self.mode = "draw"
        self.draft = []
        self.draft_closed = False
        self.selected = None

    def finish_draft(self):
        if len(self.draft) >= 2:
            wall = Wall(
                id=self.walls.next_id("wall"),
                points=self.pixels_to_world(self.draft),
                closed=self.draft_closed and len(self.draft) >= 3,
                source="manual",
            )
            self.walls.walls.append(wall)
            self.selected = len(self.walls.walls) - 1
            self.dirty = True
        self.mode = "idle"
        self.draft = []
        self.draft_closed = False

    def cancel(self):
        if self.mode in ("draw", "review"):
            self.mode = "idle"
            self.draft = []
            self.proposals = []
        else:
            self.selected = None

    def delete_selected(self):
        if self.selected is not None:
            del self.walls.walls[self.selected]
            self.selected = None
            self.dirty = True

    def toggle_closed(self):
        if self.mode == "draw":
            self.draft_closed = not self.draft_closed
        elif self.selected is not None:
            w = self.walls.walls[self.selected]
            if len(w.points) >= 3:
                w.closed = not w.closed
                self.dirty = True

    def start_review(self):
        proposals = suggest_gaps(
            self.occupied, self.grid.resolution, self.max_gap, free=self.free
        )
        # Drop proposals already covered by an existing wall.
        if self.walls.walls and proposals:
            covered = rasterize(self.grid, self.walls.walls, self.thickness)
            kept = []
            for (c0, r0), (c1, r1) in proposals:
                mc, mr = int(round((c0 + c1) / 2)), int(round((r0 + r1) / 2))
                if not covered[mr, mc]:
                    kept.append(((c0, r0), (c1, r1)))
            proposals = kept
        print(f"{len(proposals)} gap proposals (max gap {self.max_gap} m)")
        if not proposals:
            self.mode = "idle"
            return
        self.proposals = proposals
        self.prop_idx = 0
        self.mode = "review"
        self.selected = None
        self._center_on(*np.mean(self.proposals[0], axis=0))

    def _accept_proposal(self, i):
        wall = Wall(id=self.walls.next_id("gap"), points=self.pixels_to_world(self.proposals[i]),
                    source="auto")
        self.walls.walls.append(wall)
        self.dirty = True

    def review_key(self, key):
        if key == "y":
            self._accept_proposal(self.prop_idx)
            del self.proposals[self.prop_idx]
        elif key == "x":
            del self.proposals[self.prop_idx]
        elif key == "tab":
            self.prop_idx += 1
        elif key == "A":
            for i in range(len(self.proposals)):
                self._accept_proposal(i)
            self.proposals = []
        if not self.proposals:
            self.mode = "idle"
            return
        self.prop_idx %= len(self.proposals)
        self._center_on(*np.mean(self.proposals[self.prop_idx], axis=0))

    def save(self):
        save_walls(self.walls, self.output_path)
        self.dirty = False
        print(f"wrote {self.output_path} ({len(self.walls.walls)} walls)")

    # ------------------------------------------------------------ events

    def _toolbar_busy(self):
        tb = getattr(self.fig.canvas, "toolbar", None)
        return bool(tb is not None and getattr(tb, "mode", ""))

    @staticmethod
    def _shift(event):
        return bool(event.key) and "shift" in str(event.key)

    def on_press(self, event):
        if event.inaxes != self.ax or event.xdata is None or self._toolbar_busy():
            return
        if self.mode == "draw":
            if event.button == 1:
                self.draft.append(self.snap(event.xdata, event.ydata, self._shift(event)))
            elif event.button == 3:
                self.finish_draft()
            self.redraw()
        elif self.mode == "idle" and event.button == 1:
            hit = self.pick(event)
            if hit is None:
                self.selected = None
            else:
                self.selected = hit[0]
                if hit[1] is not None:
                    self.drag = hit
            self.redraw()

    def on_motion(self, event):
        if event.inaxes != self.ax or event.xdata is None:
            return
        if self.drag is not None:
            wi, vi = self.drag
            col, row = self.snap(event.xdata, event.ydata, self._shift(event))
            self.walls.walls[wi].points[vi] = self.pixels_to_world([(col, row)])[0]
            self.dirty = True
            self.redraw()
        elif self.mode == "draw":
            self.cursor = (event.xdata, event.ydata)
            self._update_rubber()
            self.fig.canvas.draw_idle()

    def on_release(self, _event):
        self.drag = None

    def on_key(self, event):
        key = event.key
        if self.mode == "review" and key in ("y", "x", "tab", "A"):
            self.review_key(key)
        elif key == "n":
            self.start_draft()
        elif key == "enter" and self.mode == "draw":
            self.finish_draft()
        elif key == "escape":
            self.cancel()
        elif key == "backspace" and self.mode == "draw" and self.draft:
            self.draft.pop()
        elif key in ("d", "delete") and self.mode == "idle":
            self.delete_selected()
        elif key == "c":
            self.toggle_closed()
        elif key == "a" and self.mode == "idle":
            self.start_review()
        elif key == "v":
            self.preview = not self.preview
        elif key == "s":
            self.save()
        elif key == "h":
            print(HELP)
        else:
            return
        self.redraw()

    def on_scroll(self, event):
        if event.inaxes != self.ax or event.xdata is None:
            return
        scale = 1 / 1.25 if event.button == "up" else 1.25
        x, y = event.xdata, event.ydata
        x0, x1 = self.ax.get_xlim()
        y0, y1 = self.ax.get_ylim()
        self.ax.set_xlim(x - (x - x0) * scale, x + (x1 - x) * scale)
        self.ax.set_ylim(y - (y - y0) * scale, y + (y1 - y) * scale)
        self.fig.canvas.draw_idle()

    def on_close(self, _event):
        if self.dirty:
            self.save()

    def run(self):
        print(HELP)
        self.plt.show()


def default_output(map_yaml: Path) -> Path:
    map_yaml = Path(map_yaml)
    return map_yaml.with_name(map_yaml.stem + ".walls.yaml")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Draw add-only virtual walls on a ROS map for virtual_wall_filter."
    )
    parser.add_argument("map_yaml", type=Path, help="map_server YAML (with image: ...)")
    parser.add_argument("--walls", type=Path, default=None,
                        help="existing walls file to edit (default: <map>.walls.yaml if present)")
    parser.add_argument("-o", "--output", type=Path, default=None,
                        help="where to save (default: the --walls file, else <map>.walls.yaml)")
    parser.add_argument("--max-gap", type=float, default=0.8,
                        help="widest opening (m) to propose; keep below the track width")
    parser.add_argument("--snap-px", type=float, default=6.0,
                        help="snap clicks to a real wall within this many map pixels")
    parser.add_argument("--thickness", type=float, default=0.09,
                        help="wall thickness (m) for the raster preview; match the node")
    parser.add_argument("--no-free-filter", action="store_true",
                        help="also suggest gaps whose midpoint is not known-free space")
    args = parser.parse_args(argv)

    walls = args.walls
    if walls is None and default_output(args.map_yaml).exists():
        walls = default_output(args.map_yaml)
    output = args.output or walls or default_output(args.map_yaml)

    VirtualWallEditor(
        args.map_yaml,
        output_path=output,
        walls_path=walls,
        max_gap=args.max_gap,
        snap_px=args.snap_px,
        thickness=args.thickness,
        use_free_filter=not args.no_free_filter,
    ).run()


if __name__ == "__main__":
    main()
