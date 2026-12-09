"""Room geometry from a scanned point cloud: floor and up, real-world scale, boxes for physics,
where the robot starts, and where objects can go.

Everything here works on plain numpy arrays so it can be tested on made-up rooms.

Frames: the scan comes in whatever frame the 3D step used. `level_room` turns it into the room
frame the trainer uses: metres, +Y up, the floor at y = 0 (three.js convention). Grid cells are
square in x and z.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

# --------------------------------------------------------------------------- settings

#: size of one grid cell (m)
CELL = 0.04
#: points closer than this to the floor count as floor (m)
FLOOR_BAND = 0.035
#: points down to this far below the fitted floor still count as floor: a scan spreads the floor out
#: by several cm, more below the plane than above it (m)
FLOOR_BELOW = 0.15
#: anything above this is ceiling or too high to matter, and is dropped (m)
CEILING_CUT = 2.2
#: a vertical gap bigger than this splits one column of points into two solid layers (m)
LAYER_GAP = 0.3
#: the least points a cell needs before it counts as holding something
MIN_POINTS = 3
#: height steps boxes are merged at (m)
HEIGHT_STEP = 0.03
#: neighbouring cells whose tops differ by less than this are the same piece of furniture (m)
JOIN = 0.06
#: tops above this are walls or tall units as far as the robot is concerned, and become WALL_TOP (m)
TALL = 1.3
WALL_TOP = 2.0
#: a standing region smaller than this many cells is noise
MIN_CELLS = 4
#: the invisible edge walls are built on blocks of this many cells a side
EDGE_BLOCK = 2
#: the invisible wall round the scanned floor is this tall (m)
EDGE_WALL = 1.2
#: where a phone filming a room at chest height usually is (m above the floor); when the scan's
#: own scale puts it outside PHONE_RANGE, the scale is set from this instead. On the rendered test
#: kitchen the 3D step's own scale came out about 20% small and this put it within 8%.
PHONE_HEIGHT = 1.3
PHONE_RANGE = (1.15, 1.5)
#: a filmed ceiling is a better ruler than the phone (people hold phones anywhere from knee to head
#: height; ceilings are 2.3-2.7 m): a ceiling the scan puts in CEILING_RANGE is left as it is, one
#: outside it sets the scale from CEILING_HEIGHT.
CEILING_HEIGHT = 2.45
CEILING_RANGE = (2.2, 3.2)
#: a floor plane with this share of the scan more than 15 cm below it is a bed or a table hiding the real
#: floor (about 20% for a bed in a small room); reflections in a shiny floor and stray points give 4-8%
HIDDEN_FLOOR = 0.12
#: the floor is one flat plane: anything standing lower than this on it (scan noise, a cable, a
#: rug's edge, a skirting board) is floor the robot drives over, never a box
BUMP = 0.2
#: the bin's footprint, as a circle round its middle (the kitchen's bin is 0.33 m square)
BIN_RADIUS = 0.22


# --------------------------------------------------------------------------- planes, floor, up


def fit_plane(pts: np.ndarray) -> tuple[np.ndarray, float]:
    """Least-squares plane n.x = d through points; n is a unit vector."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    n = vt[-1]
    return n, float(n @ c)


def ransac_planes(pts: np.ndarray, count: int = 8, thresh: float = 0.02, iters: int = 400,
                  min_share: float = 0.02, seed: int = 0) -> list[tuple[np.ndarray, float, int]]:
    """The `count` biggest planes, found one after another (each plane's points removed before the
    next search). Returns (unit normal, offset, number of points) for each."""
    rng = np.random.default_rng(seed)
    rest = pts
    total = len(pts)
    planes = []
    for _ in range(count):
        if len(rest) < 50:
            break
        tri = rest[rng.integers(0, len(rest), size=(iters, 3))]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        norm = np.linalg.norm(n, axis=1)
        ok = norm > 1e-9
        n, tri = n[ok] / norm[ok, None], tri[ok]
        d = np.einsum("ij,ij->i", n, tri[:, 0])
        # score every candidate on a sample, then refine the best on all points
        sample = rest[rng.integers(0, len(rest), size=min(len(rest), 20000))]
        scores = (np.abs(sample @ n.T - d) < thresh).sum(axis=0)
        best = int(np.argmax(scores))
        inl = np.abs(rest @ n[best] - d[best]) < thresh
        if inl.sum() < min_share * total:
            break
        nn, dd = fit_plane(rest[inl])
        inl = np.abs(rest @ nn - dd) < thresh
        planes.append((nn, dd, int(inl.sum())))
        rest = rest[~inl]
    return planes


def oriented_planes(pts: np.ndarray, cams: np.ndarray) -> list:
    """The scan's large planes, each turned to face the cameras: (n, d, size, side), where side is each
    camera's distance in front of the plane."""
    out = []
    for n, d, size in ransac_planes(pts):
        side = cams @ n - d
        if np.median(side) < 0:
            n, d, side = -n, -d, -side
        out.append((n, d, size, side))
    return out


def find_ceiling(planes: list, up: np.ndarray):
    """The ceiling: the largest plane above (nearly) every camera, facing down. (n, d) or None."""
    best = None
    for n, d, size, side in planes:
        if n @ up < -0.8 and (side > 0.2).mean() >= 0.95 and (best is None or size > best[2]):
            best = (n, d, size)
    return None if best is None else best[:2]


def lowest_layer(h: np.ndarray, cam_h: np.ndarray) -> float | None:
    """Height of the floor along up when no plane caught it (a floor under a bed, bags and clothes):
    where the room's points start, coming up from below. Walls give every height about the same
    number of points, so a floor seen only in patches makes no peak; but below the floor there are
    only a few stray points. The floor is the first 5 cm band with at least half the points of a
    typical band below the cameras, counting up from the lowest 1% (stray points further down)."""
    below = h[h < np.median(cam_h) - 0.6]
    if len(below) < 2000:
        return None
    hist, edges = np.histogram(below, bins=np.arange(np.percentile(below, 1), below.max() + 0.05, 0.05))
    if len(hist) < 3:
        return None
    first = np.flatnonzero(hist >= 0.5 * np.median(hist))
    return None if not len(first) else float((edges[first[0]] + edges[first[0] + 1]) / 2)


def find_floor(pts: np.ndarray, cams: np.ndarray, cam_down: np.ndarray, planes: list | None = None) -> tuple[np.ndarray, float]:
    """The floor plane: a large plane that every camera is above, roughly facing the way the phone's
    top pointed (a phone held to film a room is never upside down). Of the planes that fit, the one
    furthest below the cameras (a table top is also below them, but closer).

    A floor mostly hidden under clutter makes no plane. Then up comes from the ceiling, if one was
    filmed (or else from how the phone was held), and the floor is the lowest clear layer of points.
    The same check catches a plane that is really a bed or a table with floor seen below it.

    pts: (N,3) scan points; cams: (M,3) camera centres; cam_down: (M,3) each camera's image-down
    direction. Returns (up, floor offset) with the floor being up.x = offset.
    """
    hint = -cam_down.mean(axis=0)
    hint /= np.linalg.norm(hint)
    planes = oriented_planes(pts, cams) if planes is None else planes
    best = None
    for n, d, size, side in planes:
        if (side > 0.2).mean() < 0.95 or n @ hint < 0.5:
            continue
        height = float(np.median(side))
        if best is None or height > best[2] + 0.15 or (abs(height - best[2]) <= 0.15 and size > best[3]):
            best = (n, d, height, size)
    ceiling = find_ceiling(planes, hint)
    up = best[0] if best is not None else -ceiling[0] if ceiling is not None else hint
    # a plane with much of the scan well below it is a bed or a table, not the floor
    if best is not None and ((pts @ best[0] - best[1]) < -0.15).mean() < HIDDEN_FLOOR:
        return best[0], best[1]
    layer = lowest_layer(pts @ up, cams @ up)
    if layer is None:
        raise ValueError("no floor found: film more of the floor")
    return up, layer


def rotation_to_y(up: np.ndarray) -> np.ndarray:
    """A rotation matrix taking `up` to +Y."""
    up = up / np.linalg.norm(up)
    y = np.array([0.0, 1.0, 0.0])
    v = np.cross(up, y)
    c = float(up @ y)
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1 / (1 + c))


@dataclass
class Leveling:
    """Takes scan coordinates to the room frame: room = scale * (R @ p) + t."""
    R: np.ndarray
    t: np.ndarray
    scale: float
    scale_guessed: bool
    phone_height: float
    #: what set the scale: "scan" (left as the 3D step had it), "ceiling" or "phone"
    scale_from: str = "scan"
    #: ceiling height (m) when one was filmed
    ceiling: float | None = None

    def apply(self, p: np.ndarray) -> np.ndarray:
        return self.scale * (p @ self.R.T) + self.t

    def matrix(self) -> np.ndarray:
        m = np.eye(4)
        m[:3, :3] = self.scale * self.R
        m[:3, 3] = self.t
        return m


def level_room(pts: np.ndarray, cams: np.ndarray, cam_down: np.ndarray) -> Leveling:
    """Find the floor, turn the scan so up is +Y with the floor at 0, and check the scale. A phone
    filming a room at chest height is held 1.15-1.5 m up, and a filmed ceiling is 2.2-3.2 m up. If
    either looks right the scan's own scale is kept; else the scale is set from CEILING_HEIGHT, or with
    no ceiling from PHONE_HEIGHT."""
    planes = oriented_planes(pts, cams)
    up, d = find_floor(pts, cams, cam_down, planes)
    R = rotation_to_y(up)
    heights = cams @ up - d
    h = float(np.median(heights))
    ceiling = find_ceiling(planes, up)
    c = float(-ceiling[1] - d) if ceiling is not None else None
    if c is not None and c <= 1.5:
        c = None
    # the scan's own scale stands if the phone or the ceiling is at a believable height (a high ceiling
    # in an old flat is real; so is a phone held low); else the ceiling sets it, or failing that the phone
    if PHONE_RANGE[0] <= h <= PHONE_RANGE[1] or (c is not None and CEILING_RANGE[0] <= c <= CEILING_RANGE[1]):
        s, source = 1.0, "scan"
    elif c is not None:
        s, source = CEILING_HEIGHT / c, "ceiling"
    else:
        s, source = PHONE_HEIGHT / h, "phone"
    # floor points sit at up.x = d, which R takes to y = d; shift that to 0
    t = np.array([0.0, -s * d, 0.0])
    return Leveling(R=R, t=t, scale=s, scale_guessed=source != "scan", phone_height=h * s,
                    scale_from=source, ceiling=None if c is None else c * s)


def wall_direction(pts: np.ndarray, sample: int = 60000, seed: int = 0) -> float:
    """The angle (rad, 0..pi/2) of the room's walls about +Y, from where wall points line up best.
    Rotating the room by minus this puts its walls along x and z, so boxes fit them squarely."""
    rng = np.random.default_rng(seed)
    p = pts[(pts[:, 1] > 0.3) & (pts[:, 1] < CEILING_CUT)]
    if len(p) > sample:
        p = p[rng.choice(len(p), sample, replace=False)]
    xz = p[:, [0, 2]]
    best, best_score = 0.0, -1.0
    for a in np.radians(np.arange(0, 90, 1.0)):
        c, s = np.cos(a), np.sin(a)
        u = xz @ np.array([c, s])
        v = xz @ np.array([-s, c])
        # walls make tall spikes in the histogram of positions across them
        score = 0.0
        for w in (u, v):
            hist, _ = np.histogram(w, bins=np.arange(w.min(), w.max() + 0.03, 0.03))
            score += float((hist.astype(float) ** 2).sum())
        if score > best_score:
            best, best_score = a, score
    return best


# --------------------------------------------------------------------------- grid


@dataclass
class Grid:
    """Cells over the floor in the room frame. Cell (i, k) covers x in [x0 + i*CELL, +CELL) and
    z in [z0 + k*CELL, +CELL)."""
    x0: float
    z0: float
    nx: int
    nz: int

    def centre(self, i, k) -> tuple[np.ndarray, np.ndarray]:
        return self.x0 + (np.asarray(i) + 0.5) * CELL, self.z0 + (np.asarray(k) + 0.5) * CELL

    def cell_of(self, x, z) -> tuple[np.ndarray, np.ndarray]:
        return np.floor((np.asarray(x) - self.x0) / CELL).astype(int), np.floor((np.asarray(z) - self.z0) / CELL).astype(int)


@dataclass
class Box:
    """An axis-aligned box in the room frame: centre and half sizes (m)."""
    centre: tuple[float, float, float]
    half: tuple[float, float, float]
    name: str = ""


@dataclass
class Columns:
    """What stands on each cell."""
    grid: Grid
    #: cells where the floor itself was seen
    floor_seen: np.ndarray
    #: top of the solid that stands on the floor (0 = nothing)
    base_top: np.ndarray
    #: solids in the air above that, as (i, k, bottom, top)
    overhead: list[tuple[int, int, float, float]] = field(default_factory=list)


def columns(pts: np.ndarray, margin: float = 0.2) -> Columns:
    """Sort level room points into cells and stack each cell's points into solid layers.

    The lowest layer is taken as solid down to the floor (a worktop, a table, a sofa: the scan
    mostly sees their tops). Higher layers (wall cupboards, shelves) are solid between their lowest
    and highest points."""
    keep = (pts[:, 1] > -FLOOR_BELOW) & (pts[:, 1] < CEILING_CUT)
    p = pts[keep]
    lo = p[:, [0, 2]].min(axis=0) - margin
    hi = p[:, [0, 2]].max(axis=0) + margin
    grid = Grid(float(lo[0]), float(lo[1]), int(np.ceil((hi[0] - lo[0]) / CELL)), int(np.ceil((hi[1] - lo[1]) / CELL)))
    i, k = grid.cell_of(p[:, 0], p[:, 2])
    floor = p[:, 1] < FLOOR_BAND
    floor_count = np.zeros((grid.nx, grid.nz), int)
    np.add.at(floor_count, (i[floor], k[floor]), 1)
    floor_seen = floor_count >= 1

    above = ~floor
    ia, ka, ya = i[above], k[above], p[above, 1]
    order = np.lexsort((ya, ka, ia))
    ia, ka, ya = ia[order], ka[order], ya[order]
    cell_id = ia * grid.nz + ka
    starts = np.flatnonzero(np.r_[True, cell_id[1:] != cell_id[:-1]])
    ends = np.r_[starts[1:], len(cell_id)]
    base_top = np.zeros((grid.nx, grid.nz))
    overhead = []
    for s, e in zip(starts, ends):
        ys = ya[s:e]
        cut = np.flatnonzero(np.diff(ys) > LAYER_GAP)
        bounds = np.split(ys, cut + 1)
        first = True
        for layer in bounds:
            if len(layer) < MIN_POINTS:
                continue
            if first:
                base_top[ia[s], ka[s]] = layer.max()
                first = False
            else:
                overhead.append((int(ia[s]), int(ka[s]), float(layer.min()), float(max(layer.max(), layer.min() + 0.03))))
    # one stray point above the floor is not furniture: drop lone cells. (No smoothing of the tops here:
    # a 3x3 median across a wall one or two cells thick mixes in the empty floor beside it; the
    # tops are evened out per piece of furniture in boxes_for_physics.)
    base_top[base_top < BUMP] = 0.0
    solid = ndimage.binary_opening(base_top > 0, structure=np.ones((2, 2)))
    base_top = np.where(solid, base_top, 0.0)
    return Columns(grid=grid, floor_seen=floor_seen, base_top=base_top, overhead=overhead)


def free_floor(cols: Columns) -> np.ndarray:
    """Cells the robot may drive on: floor that was seen, plus any unseen patch that seen floor and
    furniture surround (the scan missed it, but it is inside the room), with nothing standing on it."""
    standing = cols.base_top > 0
    seen = ndimage.binary_closing(cols.floor_seen, structure=np.ones((5, 5)))
    inside = ndimage.binary_fill_holes(seen | standing)
    return inside & ~standing


def room_plan(cols: Columns) -> np.ndarray:
    """The room's floor plan: the cells inside its walls (furniture included, the walls and tall
    cupboards not), with no holes and no ragged edges. Its outline is where the solid walls go, so
    the room you see is closed even where the scan missed a piece of wall."""
    standing = cols.base_top > 0
    seen = ndimage.binary_closing(cols.floor_seen, structure=np.ones((5, 5)))
    inside = ndimage.binary_fill_holes(seen | standing)
    low = inside & (cols.base_top <= TALL)
    low = ndimage.binary_opening(low, structure=np.ones((3, 3)))
    lab, n = ndimage.label(low)
    if n == 0:
        return low
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    plan = lab == sizes.argmax()
    return ndimage.binary_fill_holes(ndimage.binary_closing(plan, structure=np.ones((3, 3))))


def wall_runs(plan: np.ndarray, g: Grid) -> list[tuple[float, float, float, float, float, float]]:
    """The plan's outline as straight wall pieces (x0, z0, x1, z1, nx, nz): from one end to the
    other along the cell edges, with (nx, nz) the way into the room."""
    out = []
    pad = np.pad(plan, 1)
    sides = [  # cells whose neighbour that way is outside, where the wall is, and its normal
        (plan & ~pad[:-2, 1:-1], 0, (1.0, 0.0)),
        (plan & ~pad[2:, 1:-1], 1, (-1.0, 0.0)),
        (plan & ~pad[1:-1, :-2], 0, (0.0, 1.0)),
        (plan & ~pad[1:-1, 2:], 1, (0.0, -1.0)),
    ]
    for m, far, (nx, nz) in sides:
        along_z = nx != 0
        lines = m if along_z else m.T
        for a in range(lines.shape[0]):
            row = lines[a].astype(np.int8)
            edges = np.flatnonzero(np.diff(np.r_[0, row, 0]))
            for b0, b1 in zip(edges[::2], edges[1::2]):
                if along_z:
                    x = g.x0 + (a + far) * CELL
                    out.append((x, g.z0 + b0 * CELL, x, g.z0 + b1 * CELL, nx, nz))
                else:
                    z = g.z0 + (a + far) * CELL
                    out.append((g.x0 + b0 * CELL, z, g.x0 + b1 * CELL, z, nx, nz))
    return out


def merge_rects(mask: np.ndarray) -> list[tuple[int, int, int, int]]:
    """Cover the True cells of a 2D mask with rectangles (i0, k0, i1, k1), end exclusive, taking the
    largest rectangle left each time, so ragged outlines give a few big boxes and some small ones
    rather than many strips."""
    m = mask.copy()
    out = []
    while m.any():
        i0, k0, i1, k1 = _largest_rect(m)
        m[i0:i1, k0:k1] = False
        out.append((i0, k0, i1, k1))
    return out


def _largest_rect(m: np.ndarray) -> tuple[int, int, int, int]:
    """The largest all-True rectangle in m (the histogram method, row by row)."""
    nx, nz = m.shape
    height = np.zeros(nz, int)
    best, best_area = (0, 0, 1, 1), 0
    for i in range(nx):
        height = np.where(m[i], height + 1, 0)
        if height.max() * nz <= best_area:
            continue
        stack: list[int] = []
        for k in range(nz + 1):
            h = height[k] if k < nz else 0
            while stack and height[stack[-1]] >= h:
                top = stack.pop()
                left = stack[-1] + 1 if stack else 0
                area = height[top] * (k - left)
                if area > best_area:
                    best_area = area
                    best = (i - height[top] + 1, left, i + 1, k)
            stack.append(k)
    return best


def boxes_for_physics(cols: Columns, free: np.ndarray) -> list[Box]:
    """Boxes MuJoCo collides with: everything standing on the floor (merged where its top is level
    within HEIGHT_STEP), the solids in the air, and an invisible wall round the scanned floor."""
    g = cols.grid
    out: list[Box] = []
    standing = (cols.base_top > 0.05) & ~free
    # one box run per piece of furniture: neighbouring cells whose tops are within JOIN of each other
    # form a region, which gets one top (its median, to HEIGHT_STEP) and a tidied outline
    # above TALL the robot can do nothing with a top, so walls and tall units become one height
    base = np.where(cols.base_top > TALL, WALL_TOP, cols.base_top)
    regions = height_regions(base, standing)
    tops = np.zeros_like(base)
    sizes = np.bincount(regions.ravel())
    for r in range(1, regions.max() + 1):
        cells = regions == r
        if sizes[r] < MIN_CELLS:  # a speck of noise, not furniture
            standing &= ~cells
            continue
        tops[cells] = np.round(np.median(base[cells]) / HEIGHT_STEP) * HEIGHT_STEP
    covered = np.zeros_like(standing)
    for top in np.unique(tops[standing]):
        mask = ndimage.binary_fill_holes(ndimage.binary_closing(tops == top, structure=np.ones((3, 3))))
        mask = ndimage.binary_opening(mask, structure=np.ones((2, 2))) & ~free & ~covered
        covered |= mask
        for i0, k0, i1, k1 in merge_rects(mask):
            out.append(_box(g, i0, k0, i1, k1, 0.0, float(top), f"Solid{len(out)}"))
    # solids in the air, merged by their quantized bottom and top
    if cols.overhead:
        oh = np.array(cols.overhead)
        key = np.round(oh[:, 2:] / 0.1).astype(int)
        for b, t in {tuple(r) for r in key}:
            sel = (key[:, 0] == b) & (key[:, 1] == t)
            m = np.zeros((g.nx, g.nz), bool)
            m[oh[sel, 0].astype(int), oh[sel, 1].astype(int)] = True
            m = ndimage.binary_opening(m, structure=np.ones((2, 2)))
            for i0, k0, i1, k1 in merge_rects(m):
                lo = float(np.median(oh[sel, 2]))
                hi = float(np.median(oh[sel, 3]))
                if lo > 0.25:  # under that, the robot treats it as standing (it cannot pass under)
                    out.append(_box(g, i0, k0, i1, k1, lo, hi, f"High{len(out)}"))
    # keep the robot on floor that was scanned: wall off every free-floor edge that no box covers
    # (on a coarser grid: these are invisible, and their outline need not follow every cell)
    ring = ndimage.binary_dilation(free, iterations=2) & ~free & ~covered
    f = EDGE_BLOCK
    nx, nz = -(-g.nx // f), -(-g.nz // f)
    coarse = np.zeros((nx * f, nz * f), bool)
    coarse[:g.nx, :g.nz] = ring
    coarse = coarse.reshape(nx, f, nz, f).any(axis=(1, 3))
    for i0, k0, i1, k1 in merge_rects(coarse):
        out.append(_box(g, i0 * f, k0 * f, i1 * f, k1 * f, 0.0, EDGE_WALL, f"Edge{len(out)}"))
    return out


def height_regions(top: np.ndarray, mask: np.ndarray) -> np.ndarray:
    """Label (1, 2, ...) the cells of `mask` joined to a side neighbour whose top is within JOIN."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    nx, nz = mask.shape
    idx = np.arange(nx * nz).reshape(nx, nz)
    a, b = [], []
    for sl_a, sl_b in (((slice(0, -1), slice(None)), (slice(1, None), slice(None))),
                       ((slice(None), slice(0, -1)), (slice(None), slice(1, None)))):
        ok = mask[sl_a] & mask[sl_b] & (np.abs(top[sl_a] - top[sl_b]) < JOIN)
        a.append(idx[sl_a][ok])
        b.append(idx[sl_b][ok])
    a, b = np.concatenate(a), np.concatenate(b)
    graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(nx * nz, nx * nz))
    _, lab = connected_components(graph, directed=False)
    lab = lab.reshape(nx, nz)
    out = np.zeros((nx, nz), int)
    _, out[mask] = np.unique(lab[mask], return_inverse=True)
    out[mask] += 1
    return out


def box_tops(cols: Columns, boxes: list[Box]) -> np.ndarray:
    """The top of the standing boxes over each cell (0 where there is none): what the physics will
    actually have there, so things put on a surface sit exactly on its box."""
    g = cols.grid
    tops = np.zeros((g.nx, g.nz))
    for b in boxes:
        if not b.name.startswith("Solid"):
            continue
        i0, k0 = g.cell_of(b.centre[0] - b.half[0] + CELL / 2, b.centre[2] - b.half[2] + CELL / 2)
        i1, k1 = g.cell_of(b.centre[0] + b.half[0] - CELL / 2, b.centre[2] + b.half[2] - CELL / 2)
        top = b.centre[1] + b.half[1]
        tops[i0:i1 + 1, k0:k1 + 1] = np.maximum(tops[i0:i1 + 1, k0:k1 + 1], top)
    return tops


def _box(g: Grid, i0, k0, i1, k1, bottom, top, name) -> Box:
    x0, z0 = g.x0 + i0 * CELL, g.z0 + k0 * CELL
    x1, z1 = g.x0 + i1 * CELL, g.z0 + k1 * CELL
    top = max(top, bottom + 0.02)
    return Box(((x0 + x1) / 2, (bottom + top) / 2, (z0 + z1) / 2), ((x1 - x0) / 2, (top - bottom) / 2, (z1 - z0) / 2), name)


# --------------------------------------------------------------------------- robot and objects


@dataclass
class Spots:
    spawn: tuple[float, float]
    #: the robot starts facing this way (unit x, z)
    facing: tuple[float, float]
    bin: tuple[float, float]
    #: (x, y, z) places on surfaces and on the floor where objects can stand
    surface: list[tuple[float, float, float]]
    floor: list[tuple[float, float, float]]


def place(cols: Columns, free: np.ndarray, robot_radius: float, reach: tuple[float, float],
          arm_reach: float, n_surface: int = 8, n_floor: int = 3, seed: int = 0, tops: np.ndarray | None = None) -> Spots:
    """Where the robot starts (the free floor with the most room round it), the way it faces (the
    nearest surface it can work at), a spot for the bin, and spots for objects: on surfaces at a
    height the claw reaches, near floor the robot can stand on, away from edges. `tops` (box_tops) are
    the surface heights to use; without it, the scan's own column tops."""
    g = cols.grid
    rng = np.random.default_rng(seed)
    clear = ndimage.distance_transform_edt(free) * CELL
    # the start: the widest open floor. A narrow room (a strip beside a bed) is fine as long as the
    # robot fits with a few cm to spare.
    need = robot_radius + 0.05
    if clear.max() < need:
        raise ValueError(f"not enough free floor: the robot needs a clear strip {2 * need:.1f} m wide")
    si, sk = np.unravel_index(int(np.argmax(clear)), clear.shape)
    sx, sz = g.centre(si, sk)

    # surfaces the claw can work at, from floor the robot can stand on
    stand = clear >= robot_radius + 0.03
    near_stand = ndimage.distance_transform_edt(~stand) * CELL <= arm_reach
    top = cols.base_top if tops is None else tops
    surf = (top >= reach[0]) & (top <= reach[1]) & ~free
    # only where the scan's own surface is at the box's height: nothing floats or sinks in
    surf &= np.abs(cols.base_top - top) < 0.06  # within TOP_SNAP: the mesh is flattened to the box there
    surf = ndimage.binary_erosion(surf, iterations=2)  # 8 cm from every edge
    ok = surf & near_stand
    ii, kk = np.nonzero(ok)
    xs, zs = g.centre(ii, kk)
    if len(ii):
        d = np.hypot(xs - sx, zs - sz)
        j = int(np.argmin(d))
        fx, fz = xs[j] - sx, zs[j] - sz
        n = np.hypot(fx, fz)
        facing = (float(fx / n), float(fz / n))
    else:
        facing = (0.0, -1.0)
    surface = _spread(np.c_[xs, top[ii, kk], zs], n_surface, 0.15, rng)

    bin_xz = _bin_spot(g, free, clear, (si, sk), robot_radius, arm_reach)

    # a few things on the floor, away from the start and the bin
    fi, fk = np.nonzero(clear >= 0.2)
    fx2, fz2 = g.centre(fi, fk)
    away = (np.hypot(fx2 - sx, fz2 - sz) > 0.6) & (np.hypot(fx2 - bin_xz[0], fz2 - bin_xz[1]) > 0.5)
    floor_pts = np.c_[fx2[away], np.zeros(away.sum()), fz2[away]]
    floor = _spread(floor_pts, n_floor, 0.4, rng)
    return Spots(spawn=(float(sx), float(sz)), facing=facing, bin=bin_xz, surface=surface, floor=floor)


def _bin_spot(g: Grid, free: np.ndarray, clear: np.ndarray, start: tuple[int, int], robot_radius: float,
              arm_reach: float) -> tuple[float, float]:
    """The bin: out of the way. Of the spots it fits, the one that leaves the robot the most floor
    it can still drive to (so never across a way through), then the one closest against a wall or
    furniture, then the one nearest 1.2 m from the start (at least 0.7 m) and within the claw's reach of floor the robot can get to."""
    can = clear >= robot_radius + 0.03
    lab, _ = ndimage.label(can)
    reach = lab == lab[start]
    total = reach.sum()
    xs, zs = g.centre(*np.indices(free.shape))
    sx, sz = g.centre(*start)
    d0 = np.hypot(xs - sx, zs - sz)
    ok = (clear >= BIN_RADIUS + 0.02) & (d0 > 0.7)
    if not ok.any():
        ok = (clear >= BIN_RADIUS + 0.02) & (d0 > 0.5)
    if not ok.any():
        raise ValueError("no room for the bin")
    cand = np.argwhere(ok)
    # nearest the walls first, a few hundred at most
    cand = cand[np.argsort(clear[ok], kind="stable")][:400]
    blocked_r = BIN_RADIUS + robot_radius
    best, best_key = None, None
    for i, k in cand:
        bx, bz = g.centre(i, k)
        d = np.hypot(xs - bx, zs - bz)
        left = reach & (d > blocked_r)
        if not left[start]:
            continue
        lab2, _ = ndimage.label(left)
        kept = lab2 == lab2[start]
        # the robot must get close enough to drop things in
        if not (kept & (d <= blocked_r + 0.25)).any() or (d[kept].min() > BIN_RADIUS + arm_reach):
            continue
        key = (round((total - kept.sum()) / total, 2), round(float(clear[i, k]), 2), abs(float(d0[i, k]) - 1.2))
        if best_key is None or key < best_key:
            best, best_key = (float(bx), float(bz)), key
    if best is None:
        raise ValueError("no room for the bin out of the robot's way")
    return best


def _spread(cands: np.ndarray, n: int, gap: float, rng) -> list[tuple[float, float, float]]:
    """Up to n of the candidate points, at least `gap` apart, picked at random."""
    out: list[np.ndarray] = []
    for j in rng.permutation(len(cands)):
        c = cands[j]
        if all(np.hypot(*(c[[0, 2]] - o[[0, 2]])) >= gap for o in out):
            out.append(c)
            if len(out) == n:
                break
    return [tuple(float(v) for v in c) for c in out]
