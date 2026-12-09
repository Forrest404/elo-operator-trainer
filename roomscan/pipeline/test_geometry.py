"""Tests for geometry.py on made-up rooms whose true layout is known.
(Drafted for roomscan/pipeline/; not yet run.)"""
import numpy as np
import pytest
from scipy import ndimage

import geometry as G


def surface(rng, lo, hi, n):
    return rng.uniform(lo, hi, size=(n, 3))


def made_up_room(seed=0):
    """4 x 3.5 m room, +Y up, floor at 0: walls 2.4 m, worktop 0.6 deep x 0.9 high along z=0,
    wall cupboard 1.5-2.1 m over it, table 1.0 x 0.8 with its top at 0.75."""
    rng = np.random.default_rng(seed)
    parts = [
        surface(rng, [0, 0, 0], [4, 0, 3.5], 60000),
        surface(rng, [0, 0, 0], [4, 2.4, 0], 15000),
        surface(rng, [0, 0, 3.5], [4, 2.4, 3.5], 15000),
        surface(rng, [0, 0, 0], [0, 2.4, 3.5], 15000),
        surface(rng, [4, 0, 0], [4, 2.4, 3.5], 15000),
        surface(rng, [0, 0.9, 0], [4, 0.9, 0.6], 12000),
        surface(rng, [0, 0, 0.6], [4, 0.9, 0.6], 6000),
        surface(rng, [0, 1.5, 0], [4, 1.5, 0.35], 4000),
        surface(rng, [0, 1.5, 0.35], [4, 2.1, 0.35], 6000),
        surface(rng, [1.5, 0.75, 2.0], [2.5, 0.75, 2.8], 5000),
    ]
    pts = np.concatenate(parts) + rng.normal(0, 0.004, (sum(len(p) for p in parts), 3))
    a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    cams = np.c_[2 + 1.0 * np.cos(a), 1.3 + rng.normal(0, 0.03, len(a)), 1.7 + 0.6 * np.sin(a)]
    down = np.tile([0, -1.0, 0], (len(a), 1)) + rng.normal(0, 0.15, (len(a), 3))
    return pts, cams, down


def random_frame(pts, cams, down, scale, seed=1):
    rng = np.random.default_rng(seed)
    q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    if np.linalg.det(q) < 0:
        q[:, 0] *= -1
    t = rng.normal(0, 2, 3)
    return scale * pts @ q.T + t, scale * cams @ q.T + t, down @ q.T


@pytest.fixture(scope="module")
def room():
    return made_up_room()


def test_level_room_puts_floor_at_zero_and_up_along_y(room):
    pts, cams, down = random_frame(*room, scale=1.0)
    lev = G.level_room(pts, cams, down)
    p = lev.apply(pts)
    assert abs(np.median(p[:60000, 1])) < 0.01
    assert not lev.scale_guessed
    assert lev.phone_height == pytest.approx(1.3, abs=0.03)
    assert np.median(p[120000:132000, 1]) == pytest.approx(0.9, abs=0.01)


def test_level_room_rescales_when_the_phone_comes_out_too_low(room):
    pts, cams, down = random_frame(*room, scale=0.8)
    lev = G.level_room(pts, cams, down)
    assert lev.scale_guessed
    assert lev.scale == pytest.approx(1 / 0.8, rel=0.04)
    assert np.median(lev.apply(pts)[120000:132000, 1]) == pytest.approx(0.9, abs=0.04)


def test_floor_is_not_the_table_or_the_worktop(room):
    up, d = G.find_floor(*room)
    assert up @ [0, 1, 0] > 0.99 and abs(d) < 0.01


def test_wall_direction_finds_the_walls():
    pts, _, _ = made_up_room()
    a = np.radians(25)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    err = (np.degrees(G.wall_direction(pts @ R.T)) + 25) % 90
    assert min(err, 90 - err) < 1.5


def test_boxes_cover_the_worktop_table_and_cupboard(room):
    pts, _, _ = room
    cols = G.columns(pts)
    free = G.free_floor(cols)
    boxes = G.boxes_for_physics(cols, free)

    def top_at(x, z):
        tops = [b.centre[1] + b.half[1] for b in boxes if b.name.startswith("Solid")
                and abs(x - b.centre[0]) <= b.half[0] and abs(z - b.centre[2]) <= b.half[2]]
        return max(tops) if tops else 0.0

    assert top_at(2.0, 0.3) == pytest.approx(0.9, abs=0.04)
    assert top_at(2.0, 2.4) == pytest.approx(0.75, abs=0.04)
    assert top_at(1.0, 1.2) == 0.0
    assert any(abs(b.centre[1] - b.half[1] - 1.5) < 0.1 and b.centre[2] < 0.4 for b in boxes if b.name.startswith("High"))
    gi, gk = cols.grid.cell_of(np.array([2.0, 1.0]), np.array([0.3, 1.2]))
    assert not free[gi[0], gk[0]] and free[gi[1], gk[1]]
    assert all(h > 0 for b in boxes for h in b.half)


def test_edge_walls_close_off_the_scanned_floor(room):
    pts, _, _ = room
    cols = G.columns(pts)
    free = G.free_floor(cols)
    g = cols.grid
    blocked = np.zeros_like(free)
    for b in G.boxes_for_physics(cols, free):
        if b.centre[1] - b.half[1] > 0.25:
            continue
        i0, k0 = g.cell_of(b.centre[0] - b.half[0] + 1e-6, b.centre[2] - b.half[2] + 1e-6)
        i1, k1 = g.cell_of(b.centre[0] + b.half[0] - 1e-6, b.centre[2] + b.half[2] - 1e-6)
        blocked[i0:i1 + 1, k0:k1 + 1] = True
    edge = ndimage.binary_dilation(free) & ~free
    assert (blocked | free)[edge].all()


def test_place_puts_the_robot_in_the_open_facing_a_surface(room):
    pts, _, _ = room
    cols = G.columns(pts)
    free = G.free_floor(cols)
    s = G.place(cols, free, robot_radius=0.3, reach=(0.35, 1.05), arm_reach=0.6)
    sx, sz = s.spawn
    assert sz > 0.6 + 0.45
    assert not (1.05 < sx < 2.95 and 1.55 < sz < 3.25)
    assert np.hypot(*s.facing) == pytest.approx(1.0)
    assert s.surface
    for x, y, z in s.surface:
        on_worktop = z < 0.53 and abs(y - 0.9) < 0.04
        on_table = 1.57 < x < 2.43 and 2.07 < z < 2.73 and abs(y - 0.75) < 0.04
        assert on_worktop or on_table
    bx, bz = s.bin
    assert 0.7 <= np.hypot(bx - sx, bz - sz) <= 1.6
    assert free[cols.grid.cell_of(bx, bz)]
    for x, y, z in s.floor:
        assert y == 0 and free[cols.grid.cell_of(x, z)]


def test_place_says_so_when_there_is_no_room():
    rng = np.random.default_rng(0)
    cols = G.columns(surface(rng, [0, 0, 0], [0.5, 0, 0.5], 3000))
    with pytest.raises(ValueError, match="free floor"):
        G.place(cols, G.free_floor(cols), robot_radius=0.3, reach=(0.35, 1.05), arm_reach=0.6)


def test_merge_rects_covers_exactly_the_mask():
    m = np.random.default_rng(3).random((30, 40)) > 0.4
    cover = np.zeros_like(m, int)
    for i0, k0, i1, k1 in G.merge_rects(m):
        cover[i0:i1, k0:k1] += 1
    assert (cover == m).all()


def test_a_bumpy_worktop_is_still_a_few_boxes():
    """A real scan's worktop top wobbles by several cm; it must not shatter into hundreds of boxes."""
    pts, _, _ = made_up_room()
    rng = np.random.default_rng(5)
    top = (np.abs(pts[:, 1] - 0.9) < 0.02) & (pts[:, 2] < 0.6)
    # smooth bumps of +-4 cm over the worktop, plus noise
    pts = pts.copy()
    pts[top, 1] += 0.04 * np.sin(pts[top, 0] * 3) * np.cos(pts[top, 2] * 7) + rng.normal(0, 0.01, top.sum())
    cols = G.columns(pts)
    boxes = [b for b in G.boxes_for_physics(cols, G.free_floor(cols)) if b.name.startswith("Solid")]
    assert len(boxes) < 40
    worktop = [b for b in boxes if b.centre[2] < 0.6 and b.half[0] > 0.5]
    assert worktop and all(abs(b.centre[1] + b.half[1] - 0.9) < 0.04 for b in worktop)


def test_a_floor_scanned_a_little_low_still_counts_as_floor():
    """Real scans put floor points a few cm either side of the fitted plane, more below than above."""
    pts, _, _ = made_up_room()
    rng = np.random.default_rng(6)
    pts = pts.copy()
    pts[:60000, 1] = rng.normal(-0.08, 0.015, 60000)
    cols = G.columns(pts)
    gi, gk = cols.grid.cell_of(np.array([1.0, 3.0]), np.array([1.2, 1.2]))
    assert cols.floor_seen[gi, gk].all()
    assert G.free_floor(cols).sum() > 0.8 * G.free_floor(G.columns(made_up_room()[0])).sum()


def test_a_patch_of_floor_the_scan_missed_inside_the_room_is_still_free():
    pts, _, _ = made_up_room()
    hole = (np.abs(pts[:, 0] - 1.0) < 0.4) & (np.abs(pts[:, 2] - 1.6) < 0.4) & (pts[:, 1] < 0.05)
    cols = G.columns(pts[~hole])
    free = G.free_floor(cols)
    i, k = cols.grid.cell_of(1.0, 1.6)
    assert free[i, k]
    assert not any(b.name.startswith("Edge") and abs(b.centre[0] - 1.0) < 0.6 and abs(b.centre[2] - 1.6) < 0.6
                   for b in G.boxes_for_physics(cols, free))
