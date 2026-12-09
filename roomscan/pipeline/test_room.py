"""Tests for room.py: from scan points and cameras to the layout the trainer loads."""
import json
import math

import numpy as np
import pytest

import room as R
from test_geometry import made_up_room, random_frame


@pytest.fixture(scope="module")
def built():
    pts, cams, down = random_frame(*made_up_room(), scale=0.8, seed=4)
    return R.build_layout(pts, cams, down, photos=24)


def box_top_at(layout, x, z, prefix="Solid"):
    tops = [b["centre"][1] + b["half"][1] for b in layout["boxes"] if b["name"].startswith(prefix)
            and abs(x - b["centre"][0]) <= b["half"][0] and abs(z - b["centre"][2]) <= b["half"][2]]
    return max(tops) if tops else 0.0


def test_layout_is_plain_json_with_finite_numbers(built):
    layout, _ = built
    text = json.dumps(layout, allow_nan=False)
    assert json.loads(text)["version"] == 1
    assert layout["mesh"] == "scan.glb"


def test_the_robot_faces_minus_z_towards_a_surface_it_can_reach(built):
    layout, _ = built
    sx, sz = layout["spawn"]
    # straight ahead (-z) of the spawn, within arm reach plus the robot's radius, is a worktop or table
    ahead = [box_top_at(layout, sx, sz - d) for d in np.arange(0.3, 1.2, 0.04)]
    assert any(0.7 < t < 0.95 for t in ahead)


def test_worktop_and_table_heights_survive_the_scale_and_turns(built):
    layout, _ = built
    tops = sorted({round(b["centre"][1] + b["half"][1], 2) for b in layout["boxes"] if b["name"].startswith("Solid")})
    assert any(abs(t - 0.9) < 0.04 for t in tops)
    assert any(abs(t - 0.75) < 0.04 for t in tops)
    assert layout["scale"]["guessed"] is True
    assert layout["scale"]["factor"] == pytest.approx(1 / 0.8, rel=0.04)


def test_boxes_line_up_with_x_and_z(built):
    # the made-up room's walls are 4 m and 3.5 m long; after squaring up, one of the long solid boxes
    # (the worktop run) is about 4 m along x or z, not a diagonal staircase of small boxes
    layout, _ = built
    longest = max(2 * max(b["half"][0], b["half"][2]) for b in layout["boxes"] if b["name"].startswith("Solid"))
    assert longest > 3.0


def test_bin_and_props(built):
    layout, _ = built
    labels = [p["label"] for p in layout["props"]]
    assert sorted(l for l in labels if l in R.TRASH) == sorted(R.TRASH)
    assert {"Apple", "Mug", "Plate"} <= set(labels)
    sx, sz = layout["spawn"]
    bx, bz = layout["bin"]
    assert 0.7 <= math.hypot(bx - sx, bz - sz) <= 1.6
    for p in layout["props"]:
        x, y, z = p["pos"]
        on = box_top_at(layout, x, z)
        assert y == pytest.approx(on, abs=0.002), p  # exactly on the box: inside it, MuJoCo throws it out
        assert math.hypot(x - bx, z - bz) > 0.3


def test_the_floor_covers_the_spawn_and_every_box_has_size(built):
    layout, _ = built
    (x0, z0), (x1, z1) = layout["floor"]["min"], layout["floor"]["max"]
    sx, sz = layout["spawn"]
    assert x0 < sx < x1 and z0 < sz < z1
    assert all(h > 0 for b in layout["boxes"] for h in b["half"])


def test_transform_takes_scan_points_into_the_room(built):
    layout, M = built
    pts, cams, down = random_frame(*made_up_room(), scale=0.8, seed=4)
    room_pts = pts @ M[:3, :3].T + M[:3, 3]
    floor = room_pts[:60000]
    assert abs(np.median(floor[:, 1])) < 0.01
    cam_y = (cams @ M[:3, :3].T + M[:3, 3])[:, 1]
    assert np.median(cam_y) == pytest.approx(1.3, abs=0.05)


def test_quarter_turn_points_the_facing_along_minus_z():
    for fx, fz in [(1, 0), (0, 1), (-1, 0), (0, -1), (0.7, 0.71)]:
        k = R.quarter_turns(fx, fz)
        x, z = R.turn_xz(np.array([[fx, fz]]), k)[0]
        assert z < -0.7


def test_assign_props_puts_everything_on_surfaces_and_never_drops_trash():
    # the drill counts an item on the floor as already dropped, so nothing starts there if a surface has room
    surface = [(0, 0.9, k) for k in range(10)]
    floor = [(0, 0, 2), (1, 0, 2), (2, 0, 2)]
    props = R.assign_props(surface, floor)
    assert sorted(p["label"] for p in props if p["label"] in R.TRASH) == sorted(R.TRASH)
    assert all(p["pos"][1] > 0 for p in props)
    assert len({tuple(p["pos"]) for p in props}) == len(props)
    # too few surfaces: as much trash as fits, never on the floor (it would count as dropped), no extras
    props = R.assign_props(surface[:2], floor)
    assert [p["label"] for p in props] == R.TRASH[:2]
    assert all(p["pos"][1] > 0 for p in props)


def test_a_room_with_nothing_at_claw_height_fails_clearly():
    pts, cams, down = made_up_room()
    on_wall = (np.abs(pts[:, 0]) < 0.03) | (np.abs(pts[:, 0] - 4) < 0.03) | (np.abs(pts[:, 2]) < 0.03) | (np.abs(pts[:, 2] - 3.5) < 0.03)
    keep = on_wall | (pts[:, 1] < 0.05) | (pts[:, 1] > 1.45)  # no worktop, no table
    pts, cams, down = random_frame(pts[keep], cams, down, scale=0.8, seed=4)
    with pytest.raises(ValueError, match="no table or worktop"):
        R.build_layout(pts, cams, down, photos=24)


def test_the_mesh_floor_is_flattened_but_furniture_is_left_alone():
    boxes = [{"name": "Solid0", "centre": [0.0, 0.45, 0.0], "half": [0.5, 0.45, 0.5]},
             {"name": "Edge1", "centre": [3.0, 0.6, 0.0], "half": [0.1, 0.6, 2.0]}]
    v = np.array([[2.0, 0.07, 1.0],    # a bump on the floor
                  [2.0, -0.04, 1.5],   # floor scanned a little low
                  [0.2, 0.10, 0.2],    # the bottom of the box's furniture
                  [2.0, 0.60, 1.0],    # something higher than a bump
                  [3.0, 0.10, 0.0]])   # inside an invisible edge wall: still floor
    out = R.flatten_floor(v, boxes)
    assert out[[0, 1, 4], 1].tolist() == [0.0, 0.0, 0.0]
    assert out[2, 1] == pytest.approx(0.10) and out[3, 1] == pytest.approx(0.60)


def test_a_flat_floor_fills_the_holes_under_the_scan():
    layout = {"floor": {"min": [-1.0, -2.0], "max": [3.0, 1.0]}}
    v, f, c = R.floor_patch(layout, np.array([0.5, 0.4, 0.3]))
    assert v[:, 1].max() < 0 and v[:, 1].min() > -0.01
    assert v[:, 0].min() == -1.0 and v[:, 0].max() == 3.0 and v[:, 2].min() == -2.0 and v[:, 2].max() == 1.0
    assert f.shape == (2, 3) and np.allclose(c, [0.5, 0.4, 0.3])
    # facing up, so it shows from above
    a, b, d = v[f[0]]
    assert np.cross(b - a, d - a)[1] > 0
