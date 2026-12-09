"""Tests for preview.py: the map of the room so far, shown while filming."""
import json
import math

import numpy as np

import preview as P
from test_geometry import made_up_room, random_frame


def scanned_room():
    """The made-up room with a 3D scan's spread of points (about 1.5 cm across), so its walls come out
    the 2-3 cells thick a real scan's do (a wall one cell thick is dropped as stray points)."""
    pts, cams, down = made_up_room()
    rng = np.random.default_rng(7)
    pts = pts + rng.normal(0, 0.015, pts.shape) * [1, 0, 1]
    return pts, cams, down


def walk(pts_keep=None, seed=4):
    """The made-up room in a random frame, with each camera looking outwards and level, and the
    heading a phone would report: its own yaw in the room plus an unknown offset of 37 degrees."""
    pts, cams, down = scanned_room()
    if pts_keep is not None:
        pts = pts[pts_keep(pts)]
    out = cams[:, [0, 2]] - np.array([2.0, 1.7])
    fwd = np.c_[out[:, 0], np.zeros(len(out)), out[:, 1]]
    fwd /= np.linalg.norm(fwd, axis=1, keepdims=True)
    yaw_room = np.degrees(np.arctan2(fwd[:, 0], -fwd[:, 2]))
    heading = (yaw_room + 37) % 360
    # random_frame rotates points; turn the forward vectors the same way (no shift for directions)
    p2, c2, d2 = random_frame(pts, cams, down, scale=0.8, seed=seed)
    _, f2, _ = random_frame(np.zeros((1, 3)), fwd, fwd, scale=1.0, seed=seed)
    _, o2, _ = random_frame(np.zeros((1, 3)), np.zeros_like(fwd), np.zeros_like(fwd), scale=1.0, seed=seed)
    return p2, c2, d2, f2 - o2, heading


def cells(m, ch):
    return sum(row.count(ch) for row in m["rows"])


def test_a_whole_room_is_mapped_with_no_gaps_to_speak_of():
    pts, cams, down, fwd, _ = walk()
    m = P.make_map(pts, cams, down, fwd)
    json.dumps(m, allow_nan=False)
    assert len(m["rows"]) == m["nz"] and all(len(r) == m["nx"] for r in m["rows"])
    assert set("".join(m["rows"])) <= set(" .#W?")
    assert m["coverage"] > 0.95
    assert cells(m, "W") > 50 and cells(m, "#") > 50
    # 4 x 3.5 m room at 8 cm: about 50 x 44 cells of floor and furniture
    assert 1800 < cells(m, ".") + cells(m, "#") + cells(m, "W") + cells(m, "?") < 2600
    assert len(m["cams"]) == len(cams)


def test_an_unfilmed_corner_shows_as_a_gap():
    # nothing at all of the corner x > 2.6, z > 1.8 (floor, walls and all), as if the phone never looked there
    def keep(p):
        return ~((p[:, 0] > 2.6) & (p[:, 2] > 1.8))
    pts, cams, down, fwd, _ = walk(keep)
    m = P.make_map(pts, cams, down, fwd)
    assert m["coverage"] < 0.85
    assert cells(m, "?") > 100


def part_seen(keep, cam_z, cam_x=2.0):
    """Only the points keep() lets through, with the phone standing round (cam_x, cam_z)."""
    pts, cams, down = scanned_room()
    pts = pts[keep(pts)]
    a = np.linspace(0, 2 * np.pi, len(cams), endpoint=False)
    cams = cams.copy()
    cams[:, 0] = cam_x + 0.2 * np.cos(a)
    cams[:, 2] = cam_z + 0.2 * np.sin(a)
    fwd = np.c_[np.cos(a), np.zeros(len(a)), np.sin(a)]
    return P.make_map(pts, cams, down, fwd)


def test_half_a_room_filmed_is_never_called_complete():
    # the far half of the room (walls, floor and all) never filmed; the phone stood at the edge of what it saw
    m = part_seen(lambda p: p[:, 2] < 1.75, cam_z=1.75)
    assert m["coverage"] < 0.75 and not m["closed"]
    assert cells(m, "?") > 100


def test_a_phone_standing_beyond_what_it_has_filmed_sees_gaps_round_it():
    m = part_seen(lambda p: p[:, 2] < 1.2, cam_z=2.6)
    assert m["coverage"] < 0.75 and not m["closed"]
    assert cells(m, "?") > 100


def test_a_room_closed_but_for_a_door_can_be_complete():
    # a 0.9 m doorway in the wall at x = 4: the room is still the room
    m = part_seen(lambda p: ~((p[:, 0] > 3.9) & (p[:, 2] > 1.2) & (p[:, 2] < 2.1) & (p[:, 1] < 2.0)), cam_z=1.7)
    assert m["closed"] and m["coverage"] > 0.9


def test_the_walls_run_along_the_map():
    pts, cams, down, fwd, _ = walk()
    m = P.make_map(pts, cams, down, fwd)
    rows = np.array([list(r) for r in m["rows"]])
    walls = rows == "W"
    # a wall is a straight line of cells: some row or column is mostly wall
    assert max(walls.mean(axis=0).max(), walls.mean(axis=1).max()) > 0.7


def test_the_compass_offset_turns_phone_headings_into_map_directions():
    pts, cams, down, fwd, heading = walk()
    m = P.make_map(pts, cams, down, fwd, headings=list(heading))
    off = m["compassOffsetDeg"]
    assert off is not None
    for (_, _, yaw), h in zip(m["cams"], heading):
        d = (h - off - yaw + 180) % 360 - 180
        assert abs(d) < 3
    # without headings there is no offset
    assert P.make_map(pts, cams, down, fwd)["compassOffsetDeg"] is None
    # headings that are missing for some photos are skipped
    some = [h if i % 3 else None for i, h in enumerate(heading)]
    off2 = P.make_map(pts, cams, down, fwd, headings=some)["compassOffsetDeg"]
    assert abs((off2 - off + 180) % 360 - 180) < 3


def test_preview_photos_cover_the_whole_walk_and_always_the_newest():
    paths = [f"{i:04d}.jpg" for i in range(1, 61)]
    pick = P.pick_preview(paths, most=16, newest=4)
    assert len(pick) == 16 and pick == sorted(pick)
    assert pick[-4:] == paths[-4:] and pick[0] == paths[0]
    assert P.pick_preview(paths[:10], most=16, newest=4) == paths[:10]


def test_with_headings_the_preview_photos_take_in_every_direction_filmed():
    paths = [f"{i:04d}.jpg" for i in range(1, 101)]
    # 90 photos facing north, then 6 facing east and 4 more north at the end
    heads = [[0.0, 0.0]] * 40 + [[90.0, 0.0]] * 6 + [[0.0, 0.0]] * 54
    pick = P.pick_preview(paths, most=16, newest=4, headings=heads)
    assert len(pick) == 16 and pick == sorted(pick) and pick[-4:] == paths[-4:]
    east = {paths[i] for i in range(40, 46)}
    assert len(east & set(pick)) >= 4
    # downward and level shots count as different directions
    heads = [[0.0, 0.0]] * 94 + [[0.0, -50.0]] * 6
    pick = P.pick_preview(paths[:94] + paths[94:], most=16, newest=0, headings=heads)
    assert len({paths[i] for i in range(94, 100)} & set(pick)) >= 4


def test_a_new_map_only_once_enough_new_photos_have_come_in():
    assert not P.due(total=7, last=0)
    assert P.due(total=8, last=0)
    assert not P.due(total=13, last=8)
    assert P.due(total=14, last=8)
