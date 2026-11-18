"""
Add-only virtual walls for LaserScan data.

Users draw polylines (in metres, map frame) on top of a saved map. At runtime
the polylines are rasterised into a boolean grid and every lidar beam is
shortened to the first virtual-wall cell it crosses:

    r_out = min(r_real, r_virtual)

so a beam can only ever get shorter -- a real obstacle is never hidden.

This module is pure numpy/scipy so it can be unit-tested without ROS.
"""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from lidar_filter.filter_base import Filter


WALLS_VERSION = 1
WALL_SOURCES = ("manual", "auto")


# --------------------------------------------------------------------------- #
# Grid geometry
# --------------------------------------------------------------------------- #


@dataclass
class GridSpec:
    """
    Geometry of a ROS map image (map_server convention).

    Row 0 is the top of the image; ``origin`` is the world pose of the
    bottom-left corner of the bottom-left cell.
    """

    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int
    origin_yaw: float = 0.0

    def __post_init__(self):
        self.resolution = float(self.resolution)
        if self.resolution <= 0.0:
            raise ValueError(f"resolution must be > 0, got {self.resolution}")
        self.width = int(self.width)
        self.height = int(self.height)
        if self.width <= 0 or self.height <= 0:
            raise ValueError(f"grid size must be positive, got {self.width}x{self.height}")
        self._cos = float(np.cos(self.origin_yaw))
        self._sin = float(np.sin(self.origin_yaw))

    @classmethod
    def from_map_config(cls, config: dict, image_shape) -> "GridSpec":
        origin = list(config.get("origin", [0.0, 0.0, 0.0])) + [0.0, 0.0, 0.0]
        height, width = image_shape[:2]
        return cls(
            resolution=config["resolution"],
            origin_x=origin[0],
            origin_y=origin[1],
            origin_yaw=origin[2],
            width=width,
            height=height,
        )

    @property
    def shape(self):
        return (self.height, self.width)

    def _to_local(self, x, y):
        dx = np.asarray(x, dtype=np.float64) - self.origin_x
        dy = np.asarray(y, dtype=np.float64) - self.origin_y
        return self._cos * dx + self._sin * dy, -self._sin * dx + self._cos * dy

    def _to_world(self, lx, ly):
        return (
            self.origin_x + self._cos * lx - self._sin * ly,
            self.origin_y + self._sin * lx + self._cos * ly,
        )

    def world_to_cell(self, x, y):
        """World metres -> integer (col, row). May be out of bounds."""
        lx, ly = self._to_local(x, y)
        cols = np.floor(lx / self.resolution).astype(np.int64)
        rows = (self.height - 1) - np.floor(ly / self.resolution).astype(np.int64)
        return cols, rows

    def cell_to_world(self, col, row):
        """Integer (col, row) -> world metres of the cell centre."""
        lx = (np.asarray(col, dtype=np.float64) + 0.5) * self.resolution
        ly = (self.height - 1 - np.asarray(row, dtype=np.float64) + 0.5) * self.resolution
        return self._to_world(lx, ly)

    def world_to_pixel(self, x, y):
        """
        World metres -> continuous image coords (col, row), pixel centres at integers.

        This matches matplotlib ``imshow`` default extents, so it is what the
        editor uses for display.
        """
        lx, ly = self._to_local(x, y)
        return lx / self.resolution - 0.5, (self.height - 0.5) - ly / self.resolution

    def pixel_to_world(self, col, row):
        lx = (np.asarray(col, dtype=np.float64) + 0.5) * self.resolution
        ly = (self.height - 0.5 - np.asarray(row, dtype=np.float64)) * self.resolution
        return self._to_world(lx, ly)

    def in_bounds(self, cols, rows):
        return (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)

    def to_dict(self):
        return {
            "resolution": self.resolution,
            "origin": [self.origin_x, self.origin_y, float(self.origin_yaw)],
            "size": [self.width, self.height],
        }

    def matches(self, other: "GridSpec", tol: float = 1e-6) -> bool:
        return (
            self.width == other.width
            and self.height == other.height
            and abs(self.resolution - other.resolution) < tol
            and abs(self.origin_x - other.origin_x) < tol
            and abs(self.origin_y - other.origin_y) < tol
            and abs(self.origin_yaw - other.origin_yaw) < tol
        )


# --------------------------------------------------------------------------- #
# Wall file
# --------------------------------------------------------------------------- #


@dataclass
class Wall:
    id: str
    points: np.ndarray  # (N, 2) metres, map frame
    closed: bool = False
    source: str = "manual"

    def __post_init__(self):
        self.points = np.asarray(self.points, dtype=np.float64).reshape(-1, 2)

    def segments(self):
        """Yield (p0, p1) pairs, including the closing segment if closed."""
        pts = self.points
        for i in range(len(pts) - 1):
            yield pts[i], pts[i + 1]
        if self.closed and len(pts) >= 3:
            yield pts[-1], pts[0]


@dataclass
class WallSet:
    grid: GridSpec
    walls: list = field(default_factory=list)
    frame_id: str = "map"
    source_map: str = ""

    def next_id(self, prefix: str) -> str:
        used = {w.id for w in self.walls}
        i = 1
        while f"{prefix}_{i:02d}" in used:
            i += 1
        return f"{prefix}_{i:02d}"


def load_walls(path) -> WallSet:
    path = Path(path).expanduser()
    with open(path) as f:
        data = yaml.safe_load(f) or {}

    version = data.get("version")
    if version != WALLS_VERSION:
        raise ValueError(f"{path}: unsupported walls file version {version!r}")
    for key in ("resolution", "origin", "size"):
        if key not in data:
            raise ValueError(f"{path}: missing required key '{key}'")

    origin = list(data["origin"]) + [0.0, 0.0, 0.0]
    width, height = data["size"]
    grid = GridSpec(
        resolution=data["resolution"],
        origin_x=origin[0],
        origin_y=origin[1],
        origin_yaw=origin[2],
        width=width,
        height=height,
    )

    walls = []
    seen = set()
    for i, raw in enumerate(data.get("walls") or []):
        wall_id = str(raw.get("id", f"wall_{i + 1:02d}"))
        if wall_id in seen:
            raise ValueError(f"{path}: duplicate wall id '{wall_id}'")
        seen.add(wall_id)
        points = np.asarray(raw.get("points", []), dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 2:
            raise ValueError(f"{path}: wall '{wall_id}' needs at least 2 [x, y] points")
        if not np.all(np.isfinite(points)):
            raise ValueError(f"{path}: wall '{wall_id}' has non-finite points")
        source = str(raw.get("source", "manual"))
        if source not in WALL_SOURCES:
            raise ValueError(f"{path}: wall '{wall_id}' has unknown source '{source}'")
        walls.append(
            Wall(id=wall_id, points=points, closed=bool(raw.get("closed", False)), source=source)
        )

    return WallSet(
        grid=grid,
        walls=walls,
        frame_id=str(data.get("frame_id", "map")),
        source_map=str(data.get("source_map", "")),
    )


def save_walls(wall_set: WallSet, path) -> None:
    path = Path(path).expanduser()
    payload = {
        "version": WALLS_VERSION,
        "frame_id": wall_set.frame_id,
        "source_map": wall_set.source_map,
        **wall_set.grid.to_dict(),
        "walls": [
            {
                "id": w.id,
                "source": w.source,
                "closed": bool(w.closed),
                "points": [[round(float(x), 4), round(float(y), 4)] for x, y in w.points],
            }
            for w in wall_set.walls
        ],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w") as f:
        yaml.safe_dump(payload, f, sort_keys=False, default_flow_style=None)
    tmp.replace(path)


# --------------------------------------------------------------------------- #
# Rasterisation
# --------------------------------------------------------------------------- #


def rasterize(grid: GridSpec, walls, thickness: float) -> np.ndarray:
    """
    Rasterise wall polylines into a bool[H, W] grid.

    Each segment is sampled densely (quarter-cell steps) so no cell along the
    centreline is missed, then the centreline is thickened to ``thickness``
    metres total width using a Euclidean distance threshold.

    The result is never thinner than 3 cells: a 1-cell diagonal line only
    touches itself at cell corners, and beams leak through those corners.
    """
    occupied = np.zeros(grid.shape, dtype=bool)
    step = grid.resolution / 4.0
    for wall in walls:
        for p0, p1 in wall.segments():
            length = float(np.hypot(*(p1 - p0)))
            n = max(2, int(np.ceil(length / step)) + 1)
            s = np.linspace(0.0, 1.0, n)
            xs = p0[0] + s * (p1[0] - p0[0])
            ys = p0[1] + s * (p1[1] - p0[1])
            cols, rows = grid.world_to_cell(xs, ys)
            ok = grid.in_bounds(cols, rows)
            occupied[rows[ok], cols[ok]] = True

    half = max(0.5 * float(thickness), grid.resolution)
    if occupied.any():
        dist = ndimage.distance_transform_edt(~occupied) * grid.resolution
        occupied = dist <= half
    return occupied


# --------------------------------------------------------------------------- #
# Ray casting filter
# --------------------------------------------------------------------------- #


class VirtualWallFilter(Filter):
    """
    Shortens beams that cross a virtual wall. Never lengthens a beam.

    ``filter_scan`` takes the pose of the *laser* (not base_link) in the
    walls' frame.
    """

    def __init__(
        self,
        grid: GridSpec,
        occupied: np.ndarray,
        max_cast_range: float = 10.0,
        fov: float | None = None,
        guard_margin: float = 0.0,
    ):
        occupied = np.asarray(occupied, dtype=bool)
        if occupied.shape != grid.shape:
            raise ValueError(f"occupied shape {occupied.shape} != grid shape {grid.shape}")
        self.grid = grid
        self.occupied = occupied
        self.max_cast_range = float(max_cast_range)
        self.fov = None if fov is None else abs(float(fov))
        self.guard_margin = float(guard_margin)
        res = grid.resolution
        self.min_step = 0.5 * res  # beams shorter than this are never cast
        # Clearance is measured centre-to-centre; a sample anywhere in its cell
        # is at least (clearance - sqrt(2)*res) from any wall cell's area.
        self._step_slack = np.sqrt(2.0) * res
        self._eps = 1e-6 * res
        # Worst case: one cell boundary per iteration along the longest beam.
        self.max_iters = int(np.ceil(2.0 * self.max_cast_range / res)) + 4
        self.empty = not occupied.any()
        # Distance (m) from each cell centre to the nearest wall cell centre.
        self._clearance = (
            None if self.empty else ndimage.distance_transform_edt(~occupied) * res
        )
        self.last_guard_triggered = False

    @classmethod
    def from_wall_set(cls, wall_set: WallSet, thickness: float, **kwargs):
        return cls(wall_set.grid, rasterize(wall_set.grid, wall_set.walls, thickness), **kwargs)

    def clearance_at(self, x: float, y: float) -> float:
        """Distance (m) from (x, y) to the nearest wall cell; inf if off-grid or no walls."""
        if self.empty:
            return float("inf")
        col, row = self.grid.world_to_cell(x, y)
        if not self.grid.in_bounds(col, row):
            return float("inf")
        return float(self._clearance[row, col])

    def _grid_entry_exit(self, ox, oy, dx, dy):
        """Slab test against the grid rectangle. Returns per-beam (t_enter, t_exit)."""
        g = self.grid
        lox, loy = g._to_local(ox, oy)
        ldx = g._cos * dx + g._sin * dy
        ldy = -g._sin * dx + g._cos * dy
        size = (g.width * g.resolution, g.height * g.resolution)
        t_lo = np.zeros_like(dx)
        t_hi = np.full_like(dx, np.inf)
        for o, d, extent in ((lox, ldx, size[0]), (loy, ldy, size[1])):
            with np.errstate(divide="ignore", invalid="ignore"):
                t1 = (0.0 - o) / d
                t2 = (extent - o) / d
            parallel = d == 0.0
            inside = (o >= 0.0) & (o <= extent)
            near = np.where(parallel, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2))
            far = np.where(parallel, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2))
            t_lo = np.maximum(t_lo, near)
            t_hi = np.minimum(t_hi, far)
        return t_lo, t_hi

    def virtual_ranges(self, angles, pose_x, pose_y, pose_yaw, t_max=None) -> np.ndarray:
        """
        Distance along each beam to the first wall cell (inf if none before t_max).

        Each iteration a beam advances by the larger of
          * the clearance at its cell minus a safety slack (big jumps through
            open space -- sphere tracing), and
          * the exact distance to leave its current cell (grid traversal),
        so every cell the beam actually crosses is examined and no wall corner
        can be stepped over. The returned distance is where the beam enters
        the wall cell.
        """
        angles = np.asarray(angles, dtype=np.float64)
        out = np.full(angles.shape, np.inf)
        if self.empty or angles.size == 0:
            return out
        limit = np.full(angles.shape, self.max_cast_range)
        if t_max is not None:
            limit = np.minimum(limit, np.asarray(t_max, dtype=np.float64))

        g = self.grid
        res = g.resolution
        world = pose_yaw + angles
        dx, dy = np.cos(world), np.sin(world)
        t, t_exit = self._grid_entry_exit(pose_x, pose_y, dx, dy)
        limit = np.minimum(limit, t_exit)

        # Work in the grid's local frame (x right, y up from the origin corner).
        lox, loy = g._to_local(pose_x, pose_y)
        ldx = g._cos * dx + g._sin * dy
        ldy = -g._sin * dx + g._cos * dy
        with np.errstate(divide="ignore"):
            inv_dx = np.where(ldx != 0.0, 1.0 / ldx, np.inf)
            inv_dy = np.where(ldy != 0.0, 1.0 / ldy, np.inf)
        step_x = np.where(ldx > 0.0, 1.0, 0.0)  # which cell edge we exit through
        step_y = np.where(ldy > 0.0, 1.0, 0.0)

        active = np.flatnonzero(t <= limit)
        for _ in range(self.max_iters):
            if active.size == 0:
                break
            ta = t[active]
            lx = lox + ldx[active] * ta
            ly = loy + ldy[active] * ta
            ix = np.clip(np.floor(lx / res), 0, g.width - 1)
            iy = np.clip(np.floor(ly / res), 0, g.height - 1)
            cols = ix.astype(np.int64)
            rows = (g.height - 1) - iy.astype(np.int64)
            clear = self._clearance[rows, cols]
            hit = clear == 0.0
            out[active[hit]] = ta[hit]

            # Distance to leave the current cell along the beam.
            tx = np.abs(((ix + step_x[active]) * res - lx) * inv_dx[active])
            ty = np.abs(((iy + step_y[active]) * res - ly) * inv_dy[active])
            to_edge = np.minimum(tx, ty) + self._eps
            t_next = ta + np.maximum(clear - self._step_slack, to_edge)
            t[active] = t_next
            active = active[~hit & (t_next <= limit[active])]
        return out

    def filter_scan(self, ranges, angles, pose_x, pose_y, pose_yaw) -> np.ndarray:
        ranges = np.asarray(ranges, dtype=np.float64)
        angles = np.asarray(angles, dtype=np.float64)
        if ranges.shape != angles.shape:
            raise ValueError(f"ranges {ranges.shape} and angles {angles.shape} differ")
        out = ranges.copy()
        self.last_guard_triggered = False
        if self.empty:
            return out

        # Laser is inside (or touching) a wall: casting would produce ~0 m
        # phantom ranges everywhere. Pass the scan through untouched.
        if self.clearance_at(pose_x, pose_y) <= self.guard_margin:
            self.last_guard_triggered = True
            return out

        real = np.where(np.isfinite(ranges), ranges, np.inf)
        cast = real > self.min_step  # nothing to shorten on very short beams
        if self.fov is not None:
            cast &= np.abs(angles) <= self.fov
        if not cast.any():
            return out

        idx = np.flatnonzero(cast)
        # Only search up to the real range: anything beyond can't shorten it.
        virt = self.virtual_ranges(angles[idx], pose_x, pose_y, pose_yaw, t_max=real[idx])
        shorter = virt < real[idx]
        out[idx[shorter]] = virt[shorter]
        return out


# --------------------------------------------------------------------------- #
# Map helpers + gap suggestion (used by the editor)
# --------------------------------------------------------------------------- #


def occupied_from_image(image: np.ndarray, config: dict) -> np.ndarray:
    """Occupied cells of a greyscale map image, following map_server's thresholds."""
    img = np.asarray(image, dtype=np.float64)
    if img.ndim == 3:
        img = img[..., :3].mean(axis=2)
    negate = int(config.get("negate", 0))
    occ_prob = img / 255.0 if negate else (255.0 - img) / 255.0
    return occ_prob > float(config.get("occupied_thresh", 0.65))


def _remove_small_components(occupied: np.ndarray, min_px: int) -> np.ndarray:
    if min_px <= 1:
        return occupied
    labels, n = ndimage.label(occupied, structure=np.ones((3, 3), dtype=bool))
    if n == 0:
        return occupied
    sizes = np.bincount(labels.ravel())
    keep = sizes >= min_px
    keep[0] = False
    return keep[labels]


def _pixel_graph(occupied: np.ndarray):
    """8-connected graph over occupied pixels. Returns (points[N,2] as (col,row), csr graph)."""
    rows, cols = np.nonzero(occupied)
    n = rows.size
    index = np.full((occupied.shape[0] + 2, occupied.shape[1] + 2), -1, dtype=np.int64)
    index[rows + 1, cols + 1] = np.arange(n)
    src, dst, weight = [], [], []
    for dr, dc, w in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, np.sqrt(2.0)), (1, -1, np.sqrt(2.0))):
        nb = index[rows + 1 + dr, cols + 1 + dc]
        ok = nb >= 0
        src.append(np.flatnonzero(ok))
        dst.append(nb[ok])
        weight.append(np.full(int(ok.sum()), w))
    graph = csr_matrix(
        (np.concatenate(weight), (np.concatenate(src), np.concatenate(dst))), shape=(n, n)
    )
    return np.column_stack([cols, rows]).astype(np.float64), graph


def _points_to_segments(p, a, b):
    """Distance from points p to segments a-b (all (N, 2), broadcastable)."""
    ab = b - a
    denom = (ab * ab).sum(axis=-1)
    ap = p - a
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(denom > 0.0, (ap * ab).sum(axis=-1) / denom, 0.0)
    t = np.clip(t, 0.0, 1.0)
    closest = a + t[:, None] * ab
    return np.hypot(*(p - closest).T)


def suggest_gaps(
    occupied: np.ndarray,
    resolution: float,
    max_gap: float,
    min_length: float = 0.1,
    free: np.ndarray | None = None,
    detour_factor: float = 3.0,
    min_component_px: int = 3,
):
    """
    Propose segments that close openings narrower than ``max_gap`` metres.

    A pair of wall pixels (p, q) is a gap candidate when they are close in a
    straight line (``min_length <= |pq| <= max_gap``) but far apart -- or not
    connected at all -- when walking along the walls (geodesic distance >
    ``detour_factor * |pq|``). That covers breaks between separate wall
    pieces, rows of boxes, and a single break in an otherwise closed loop.

    Candidates are then de-duplicated shortest-first: a candidate is dropped
    when it passes close to the midpoint of an already-accepted proposal (or
    vice versa), so each opening yields one segment.

    If ``free`` (bool image of known-free cells) is given, a candidate's
    midpoint must be free: real gaps were seen through by the lidar, whereas
    the interior of a thick wall is usually unknown.

    Returns a list of ((col0, row0), (col1, row1)) pixel coordinates, both
    ends on real wall pixels, ordered top-to-bottom then left-to-right.
    Expect false positives; the user reviews every proposal.
    """
    occupied = _remove_small_components(np.asarray(occupied, dtype=bool), min_component_px)
    if not occupied.any():
        return []

    max_px = float(max_gap) / resolution
    min_px = float(min_length) / resolution
    points, graph = _pixel_graph(occupied)
    n = len(points)
    labels, _ = ndimage.label(occupied, structure=np.ones((3, 3), dtype=bool))
    comp = labels[points[:, 1].astype(np.int64), points[:, 0].astype(np.int64)]

    pairs = cKDTree(points).query_pairs(r=max_px, output_type="ndarray")
    if pairs.size == 0:
        return []
    euclid = np.hypot(*(points[pairs[:, 0]] - points[pairs[:, 1]]).T)
    keep = euclid >= min_px
    pairs, euclid = pairs[keep], euclid[keep]
    if pairs.size == 0:
        return []

    # Geodesic distances, only out to the largest detour we care about.
    limit = detour_factor * max_px
    geo = np.full(len(pairs), np.inf)
    sources = np.unique(pairs[:, 0])
    batch = max(1, int(2e7 // max(n, 1)))
    order = np.argsort(pairs[:, 0], kind="stable")
    sorted_src = pairs[order, 0]
    for start in range(0, len(sources), batch):
        chunk = sources[start:start + batch]
        dist = dijkstra(graph, directed=False, indices=chunk, limit=limit)
        lo = np.searchsorted(sorted_src, chunk[0], side="left")
        hi = np.searchsorted(sorted_src, chunk[-1], side="right")
        sel = order[lo:hi]
        row_of = np.searchsorted(chunk, pairs[sel, 0])
        geo[sel] = dist[row_of, pairs[sel, 1]]

    is_gap = geo > detour_factor * euclid
    if free is not None:
        free = np.asarray(free, dtype=bool)
        mid = np.rint(0.5 * (points[pairs[:, 0]] + points[pairs[:, 1]])).astype(np.int64)
        is_gap &= free[mid[:, 1], mid[:, 0]]
    cand = np.flatnonzero(is_gap)
    cand = cand[np.argsort(euclid[cand], kind="stable")]

    # Shortest-first de-duplication. A candidate is the same opening as an
    # accepted one when it passes through that one's midpoint (e.g. box1->box3
    # through the box1/box2 gap), or when it links the same two wall pieces
    # nearby (e.g. the top and bottom edges of the gap between two boxes).
    # Each accepted proposal removes everything it covers in one vector op.
    suppress = 0.25 * max_px
    A = points[pairs[cand, 0]]
    B = points[pairs[cand, 1]]
    M = 0.5 * (A + B)
    c0, c1 = comp[pairs[cand, 0]], comp[pairs[cand, 1]]
    K = np.column_stack([np.minimum(c0, c1), np.maximum(c0, c1)])
    accepted = []
    while len(A):
        a, b, m, k = A[0], B[0], M[0], K[0]
        accepted.append((a, b, m))
        covered = (
            (_points_to_segments(m[None, :], A, B) < suppress)
            | (_points_to_segments(M, a[None, :], b[None, :]) < suppress)
            | ((K == k).all(axis=1) & (np.hypot(*(M - m).T) < max_px))
        )
        covered[0] = True
        keep = ~covered
        A, B, M, K = A[keep], B[keep], M[keep], K[keep]

    accepted.sort(key=lambda s: (s[2][1], s[2][0]))
    return [((float(a[0]), float(a[1])), (float(b[0]), float(b[1]))) for a, b, _ in accepted]
