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


def cluttered_bedroom(seed=0, scale=1.0):
    """A small room as a real phone scan of a bedroom came out: a ceiling filmed a lot, the floor mostly
    hidden under a bed, bags and clothes (only a thin, noisy layer of it seen), phones held anywhere
    from knee to head height, pointing every way."""
    rng = np.random.default_rng(seed)
    parts = [
        surface(rng, [0, 0, 0], [3, 0, 3.5], 2500) + rng.normal(0, 0.03, (2500, 3)) * [0, 1, 0],  # a little floor, noisy
        surface(rng, [0, 2.45, 0], [3, 2.45, 3.5], 40000),  # the ceiling
        surface(rng, [0, 0, 0], [3, 2.45, 0], 12000),
        surface(rng, [0, 0, 3.5], [3, 2.45, 3.5], 12000),
        surface(rng, [0, 0, 0], [0, 2.45, 3.5], 12000),
        surface(rng, [3, 0, 0], [3, 2.45, 3.5], 12000),
        surface(rng, [0, 0.55, 0], [1.4, 0.55, 2.0], 15000),  # bed
        surface(rng, [1.8, 0.05, 0.2], [2.9, 0.5, 1.5], 20000),  # bags and clothes heaped on the floor
        surface(rng, [2.3, 0.75, 2.6], [3.0, 0.75, 3.5], 6000),  # desk
    ]
    pts = np.concatenate(parts) + rng.normal(0, 0.006, (sum(len(q) for q in parts), 3))
    a = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    cams = np.c_[1.5 + 0.6 * np.cos(a), rng.uniform(0.6, 1.8, len(a)), 1.75 + 0.8 * np.sin(a)]
    down = np.tile([0, -1.0, 0], (len(a), 1)) + rng.normal(0, 0.35, (len(a), 3))
    return random_frame(pts * 1.0, cams, down, scale=scale, seed=seed + 3)


def test_a_floor_hidden_under_clutter_is_found_below_a_filmed_ceiling():
    pts, cams, down = cluttered_bedroom()
    lev = G.level_room(pts, cams, down)
    p = lev.apply(pts)
    assert np.median(p[:2500, 1]) == pytest.approx(0.0, abs=0.04)  # the floor at 0
    assert np.median(p[2500:42500, 1]) == pytest.approx(2.45, abs=0.06)  # the ceiling level and up top


@pytest.mark.parametrize("below", ["reflections", "noise"])
def test_a_shiny_floor_or_stray_points_below_it_do_not_move_the_floor(below):
    pts, cams, down = made_up_room()
    rng = np.random.default_rng(5)
    k = int(0.06 * len(pts))
    if below == "reflections":  # a glossy floor: the room mirrored in it, seen as points under the floor
        above = pts[pts[:, 1] > 0.1]
        extra = above[rng.choice(len(above), k, replace=False)] * [1, -1, 1]
    else:
        extra = np.c_[rng.uniform(0, 4, k), rng.uniform(-1.0, -0.16, k), rng.uniform(0, 3.5, k)]
    lev = G.level_room(np.concatenate([pts, extra]), cams, down)
    assert np.median(lev.apply(pts[:60000])[:, 1]) == pytest.approx(0.0, abs=0.02)
    assert lev.scale == 1.0


def test_a_filmed_ceiling_sets_the_scale_when_the_scan_gets_it_wrong():
    pts, cams, down = cluttered_bedroom(scale=1.4)  # the 3D step made the room 40% too big
    lev = G.level_room(pts, cams, down)
    assert lev.scale_from == "ceiling"
    assert lev.ceiling == pytest.approx(2.45, abs=0.05)
    assert lev.scale == pytest.approx(1 / 1.4, rel=0.05)
    # a ceiling at a believable height is left as the scan has it, wherever the phone was held
    lev = G.level_room(*cluttered_bedroom(scale=1.1))
    assert lev.scale == 1.0 and lev.scale_from == "scan"


@pytest.mark.parametrize("height", [3.4, 3.8])
def test_a_high_ceiling_leaves_a_right_sized_scan_alone(height):
    pts, cams, down = made_up_room()
    rng = np.random.default_rng(2)
    ceiling = np.c_[rng.uniform(0, 4, 30000), np.full(30000, height) + rng.normal(0, 0.004, 30000), rng.uniform(0, 3.5, 30000)]
    lev = G.level_room(np.concatenate([pts, ceiling]), cams, down)
    assert lev.scale == 1.0 and lev.scale_from == "scan"


def test_the_underside_of_wall_cupboards_is_not_a_ceiling():
    # the scan came out 20% big; the only plane facing down above the phone is the wall cupboards' underside
    pts, cams, down = random_frame(*made_up_room(), scale=1.2)
    lev = G.level_room(pts, cams, down)
    assert lev.scale_from == "phone"
    assert lev.scale == pytest.approx(1 / 1.2, rel=0.04)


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
    assert 0.7 <= np.hypot(bx - sx, bz - sz)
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


def test_low_bumps_on_the_floor_are_flat_floor():
    """The floor is one flat plane: anything lower than BUMP on it (scan noise, a cable, a rug's
    edge, a skirting board) is driven over, not walled off."""
    pts, _, _ = made_up_room()
    rng = np.random.default_rng(7)
    bump = surface(rng, [0.8, 0.12, 1.4], [1.2, 0.12, 1.8], 800)  # a 12 cm high lump
    skirting = surface(rng, [0.0, 0.0, 0.6], [0.06, 0.15, 3.5], 3000)  # along a wall
    cols = G.columns(np.concatenate([pts, bump, skirting]))
    free = G.free_floor(cols)
    i, k = cols.grid.cell_of(1.0, 1.6)
    assert free[i, k]
    assert not any(b.name.startswith("Solid") and b.centre[1] + b.half[1] < G.BUMP
                   for b in G.boxes_for_physics(cols, free))


def test_a_narrow_room_still_gets_a_start():
    """A 0.8 m strip of floor (beside a bed, say) is room enough for the 0.55 m robot."""
    rng = np.random.default_rng(8)
    parts = [
        surface(rng, [0, 0, 0], [0.8, 0, 4], 20000),
        surface(rng, [0, 0, 0], [0, 2.4, 4], 15000),
        surface(rng, [0.8, 0.6, 0], [2.6, 0.6, 4], 20000),  # a bed filling the rest
        surface(rng, [2.6, 0, 0], [2.6, 2.4, 4], 15000),
        surface(rng, [0, 0, 0], [2.6, 2.4, 0], 8000),
        surface(rng, [0, 0, 4], [2.6, 2.4, 4], 8000),
    ]
    cols = G.columns(np.concatenate(parts))
    free = G.free_floor(cols)
    s = G.place(cols, free, robot_radius=0.3, reach=(0.35, 1.05), arm_reach=0.6)
    assert 0.25 < s.spawn[0] < 0.55


def strip_room(seed=8, width=1.0):
    """A strip of floor `width` wide and 4 m long beside a bed that fills the rest of the room."""
    rng = np.random.default_rng(seed)
    parts = [
        surface(rng, [0, 0, 0], [width, 0, 4], 20000),
        surface(rng, [0, 0, 0], [0, 2.4, 4], 15000),
        surface(rng, [width, 0.6, 0], [2.8, 0.6, 4], 20000),
        surface(rng, [2.8, 0, 0], [2.8, 2.4, 4], 15000),
        surface(rng, [0, 0, 0], [2.8, 2.4, 0], 8000),
        surface(rng, [0, 0, 4], [2.8, 2.4, 4], 8000),
    ]
    return G.columns(np.concatenate(parts))


def robot_room_left(cols, free, spots, robot_radius=0.3):
    """The share of the floor the robot could drive to that it still can with the bin in place."""
    g = cols.grid
    clear = ndimage.distance_transform_edt(free) * G.CELL
    can = clear >= robot_radius + 0.03
    xs, zs = g.centre(*np.indices(free.shape))
    can_bin = can & (np.hypot(xs - spots.bin[0], zs - spots.bin[1]) > G.BIN_RADIUS + robot_radius)
    lab, _ = ndimage.label(can)
    lab_b, _ = ndimage.label(can_bin)
    si, sk = g.cell_of(*spots.spawn)
    return (lab_b == lab_b[si, sk]).sum() / (lab == lab[si, sk]).sum()


@pytest.mark.parametrize("width", [1.0, 1.4])
def test_the_bin_never_blocks_the_way(width):
    cols = strip_room(width=width)
    free = G.free_floor(cols)
    s = G.place(cols, free, robot_radius=0.3, reach=(0.35, 1.05), arm_reach=0.6)
    assert robot_room_left(cols, free, s) > 0.85


def test_the_bin_stands_against_a_wall_out_of_the_way(room):
    pts, _, _ = room
    cols = G.columns(pts)
    free = G.free_floor(cols)
    s = G.place(cols, free, robot_radius=0.3, reach=(0.35, 1.05), arm_reach=0.6)
    clear = ndimage.distance_transform_edt(free) * G.CELL
    assert clear[cols.grid.cell_of(*s.bin)] <= G.BIN_RADIUS + 0.12
    assert robot_room_left(cols, free, s) > 0.9


def test_things_are_only_put_where_the_surface_really_is(room):
    """A box's top is one height for its whole piece of furniture; a spot goes only where the
    scan's own surface is at that height, so nothing ends up floating or sunk in."""
    pts, _, _ = room
    cols = G.columns(pts)
    free = G.free_floor(cols)
    tops = G.box_tops(cols, G.boxes_for_physics(cols, free))
    s = G.place(cols, free, robot_radius=0.3, reach=(0.35, 1.05), arm_reach=0.6, tops=tops)
    for x, y, z in s.surface:
        i, k = cols.grid.cell_of(x, z)
        assert abs(cols.base_top[i, k] - y) < 0.06
        assert abs(tops[i, k] - y) < 1e-9


def outline_length(runs):
    return sum(np.hypot(x1 - x0, z1 - z0) for x0, z0, x1, z1, _, _ in runs)


@pytest.mark.parametrize("gap", [False, True])
def test_the_room_has_solid_walls_all_round_even_where_the_scan_missed_one(gap):
    pts, _, _ = made_up_room()
    if gap:  # a 1 m piece of the far wall never filmed
        pts = pts[~((np.abs(pts[:, 2] - 3.5) < 0.05) & (np.abs(pts[:, 0] - 2.0) < 0.5))]
    cols = G.columns(pts)
    plan = G.room_plan(cols)
    runs = G.wall_runs(plan, cols.grid)
    assert outline_length(runs) == pytest.approx(2 * (4 + 3.5), abs=0.8)
    # closed: every wall end meets another wall's end
    ends = np.array([e for x0, z0, x1, z1, _, _ in runs for e in ((x0, z0), (x1, z1))])
    for e in ends:
        assert (np.hypot(*(ends - e).T) < 1e-6).sum() >= 2
    # the normals point into the room
    for x0, z0, x1, z1, nx, nz in runs:
        mx, mz = (x0 + x1) / 2 + 0.1 * nx, (z0 + z1) / 2 + 0.1 * nz
        assert -0.05 < mx < 4.05 and -0.05 < mz < 3.55
    free = G.free_floor(cols)
    assert (free & ~plan).sum() <= 0.01 * free.sum()
