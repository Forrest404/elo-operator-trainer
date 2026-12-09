"""Tests for texture.py: the room's solid walls and floor, the tidied scan, and photo textures."""
import json
import struct

import numpy as np
import pytest

import room as R
import texture as T


def box_layout(w=4.0, d=3.0, height=2.5, cell=0.1):
    """A layout whose plan is a w x d rectangle from (0, 0), with its four walls, no turns."""
    nx, nz = int(round(w / cell)), int(round(d / cell))
    rows = ["1" * nz] * nx
    walls = [[0, 0, 0, d, 1, 0], [w, 0, w, d, -1, 0], [0, 0, w, 0, 0, 1], [0, d, w, d, 0, -1]]
    return {"shell": {"height": height, "walls": walls, "turns": 0,
                      "plan": {"x0": 0.0, "z0": 0.0, "cell": cell, "rows": rows}},
            "boxes": [{"name": "Solid0", "centre": [2.0, 0.375, 1.5], "half": [0.5, 0.375, 0.4]}]}


def tri_area(v, f):
    return 0.5 * np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1)


def normals(v, f):
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    return n / np.linalg.norm(n, axis=1, keepdims=True)


def test_the_shell_is_a_whole_floor_and_four_walls_facing_in():
    v, f, kind = T.shell_mesh(box_layout(), step=0.25)
    a = tri_area(v, f)
    assert a[kind == T.FLOOR].sum() == pytest.approx(12.0)
    assert a[kind == T.WALL].sum() == pytest.approx(14.0 * 2.5)
    n = normals(v, f)
    assert (n[kind == T.FLOOR, 1] > 0.99).all()
    centre = v[f].mean(axis=1)
    into = np.c_[2.0 - centre[:, 0], np.zeros(len(f)), 1.5 - centre[:, 2]]
    assert ((n * into).sum(axis=1)[kind == T.WALL] > 0).all()
    # small enough pieces that each can take its own photo
    assert a.max() <= 0.25 * 0.25 / 2 + 1e-9


def test_furniture_is_its_boxes_facing_out_and_walls_are_left_to_the_shell():
    layout = box_layout()
    layout["boxes"] += [
        {"name": "Solid1", "centre": [-0.1, 1.0, 1.5], "half": [0.1, 1.0, 1.5]},   # a wall: the shell has it
        {"name": "High2", "centre": [3.0, 1.8, 0.3], "half": [0.5, 0.3, 0.2]},    # a wall cupboard
        {"name": "Edge3", "centre": [2.0, 0.6, -0.1], "half": [2.0, 0.6, 0.1]},   # invisible
    ]
    v, f = T.furniture_mesh(layout, R.Plan.from_layout(layout), step=0.25)
    a = tri_area(v, f)
    # the table: top 1.0 x 0.8 and four sides 0.75 high; the cupboard: all six sides
    table = 1.0 * 0.8 + 2 * (1.0 + 0.8) * 0.75
    cupboard = 2 * (1.0 * 0.4 + 1.0 * 0.6 + 0.4 * 0.6)
    assert a.sum() == pytest.approx(table + cupboard)
    assert v[:, 0].min() >= 1.5 - 1e-9  # nothing of the wall box
    top = v[f].mean(axis=1)[:, 1] > 0.75 - 1e-9
    assert np.isclose(v[f[top]][:, :, 1], 0.75).sum() > 0  # the table's top is at its box top exactly
    n = normals(v, f)
    centre = v[f].mean(axis=1)
    mid = np.where(centre[:, 1:2] > 1.2, [[3.0, 1.8, 0.3]], [[2.0, 0.375, 1.5]])
    assert ((n * (centre - mid)).sum(axis=1) > 0).all()


def test_neighbouring_faces_share_a_photo_where_it_sees_them_nearly_as_well():
    v, f = grid_wall(n=6)
    rng = np.random.default_rng(0)
    score = np.c_[np.full(len(f), 1.0), np.full(len(f), 1.0)] + rng.uniform(0, 0.1, (len(f), 2))
    label = score.argmax(axis=1)
    out = T.smooth_labels(f, score, label)
    nb = T.face_neighbours(f)
    differ = lambda lab: sum((lab[a] != lab[b]) for a in range(len(f)) for b in nb[a] if b >= 0)
    assert differ(out) < differ(label) / 2
    # a photo that does not see a face is never given to it
    score[:5, 1] = 0
    out = T.smooth_labels(f, score, np.ones(len(f), int))
    assert (out[:5] == 0).all()


def test_colours_are_blended_in_where_no_photo_sees():
    v, f = grid_wall(n=10)
    known = np.full((len(v), 3), np.nan)
    x = v[:, 0]
    known[x < -0.5] = [1.0, 0, 0]
    known[x > 0.5] = [0, 0, 1.0]
    out = T.fill_colours(v, f, known)
    assert not np.isnan(out).any()
    mid = np.abs(x) < 0.05
    assert out[mid, 0].mean() == pytest.approx(0.5, abs=0.05) and out[mid, 2].mean() == pytest.approx(0.5, abs=0.05)
    cols = [out[np.isclose(x, xx), 0].mean() for xx in np.unique(np.round(x, 6))]
    assert all(a >= b for a, b in zip(cols, cols[1:]))  # red fades steadily from left to right
    assert np.allclose(out[x < -0.5], [1, 0, 0])


def look_at(eye, target):
    """A camera at eye looking at target (OpenCV: x right, y down, z forward), as camera-to-room R, t."""
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross([0, -1.0, 0], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.c_[x, y, z], np.asarray(eye, float)


def cam(eye, target, w=400, h=300, fpx=300.0):
    R_, t = look_at(np.asarray(eye, float), target)
    return {"R": R_, "t": t, "K": np.array([[fpx, 0, w / 2], [0, fpx, h / 2], [0, 0, 1]]), "wh": (w, h)}


def grid_wall(z=3.0, n=10, size=2.0):
    """A wall at z of n x n squares, centred on x = 0, y = 1, facing -z."""
    s = np.linspace(-size / 2, size / 2, n + 1)
    xs, ys = np.meshgrid(s, s + 1.0, indexing="ij")
    v = np.c_[xs.ravel(), ys.ravel(), np.full(xs.size, z)]
    idx = np.arange(v.shape[0]).reshape(n + 1, n + 1)
    a, b, c_, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    return v, np.r_[np.c_[a, c_, b], np.c_[a, d, c_]]


def test_each_face_takes_the_nearest_photo_that_really_sees_it():
    v, f = grid_wall()
    # a post between the near camera and part of the wall; the far camera sees past it
    pv, pf = grid_wall(z=1.0, n=1, size=0.4)
    pv[:, 0] += 0.38
    v2, f2 = np.r_[v, pv], np.r_[f, pf + len(v)]
    near = cam([0.6, 1.0, 0.5], [0.6, 1.0, 3.0])
    far = cam([0.0, 1.0, -2.0], [0.0, 1.0, 3.0])
    label, uv = T.choose_views(v2, f2, [near, far])
    wall = label[:len(f)]
    centre = v[f].mean(axis=1)
    # where the line from the near camera to the face crosses z = 1
    cross = near["t"] + (centre - near["t"]) * ((1.0 - 0.5) / (centre[:, 2] - 0.5))[:, None]
    hidden = (np.abs(cross[:, 0] - 0.38) < 0.2) & (np.abs(cross[:, 1] - 1.0) < 0.2)
    cross_far = far["t"] + (centre - far["t"]) * ((1.0 + 2.0) / (centre[:, 2] + 2.0))[:, None]
    hidden_far = (np.abs(cross_far[:, 0] - 0.38) < 0.23) & (np.abs(cross_far[:, 1] - 1.0) < 0.23)  # with the edges
    assert hidden.any()
    surely_hidden_far = (np.abs(cross_far[:, 0] - 0.38) < 0.17) & (np.abs(cross_far[:, 1] - 1.0) < 0.17)
    assert (wall[hidden] != 0).all() and (wall[surely_hidden_far] != 1).all()
    assert (wall[hidden & ~hidden_far] == 1).all()
    near_sees = (~hidden) & (centre[:, 0] > 0.55)
    assert near_sees.sum() > 20 and (wall[near_sees] == 0).mean() > 0.8
    # the corners' pixels are where that photo sees them
    for i in np.flatnonzero(wall == 0)[:5]:
        p, _ = T._project(v[f[i]], near)
        assert np.allclose(uv[i], p)


def test_photos_are_evened_out_where_they_overlap():
    rng = np.random.default_rng(0)
    base = rng.uniform(0.2, 0.6, (500, 3))
    samples = [(i, 0, base[i]) for i in range(500)] + [(i, 1, base[i] * 1.5) for i in range(500)]
    g = T.exposure_gains(samples, 2)
    assert g[1] / g[0] == pytest.approx(1 / 1.5, rel=0.02)
    assert np.exp(np.log(g).mean()) == pytest.approx(1.0, rel=0.02)


def test_the_glb_holds_one_textured_part_per_photo_and_one_coloured_part():
    import io

    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", (8, 8), (200, 10, 10)).save(buf, "JPEG")
    parts = [
        {"pos": np.eye(3, dtype=np.float32), "idx": np.array([[0, 1, 2]]), "uv": np.zeros((3, 2), np.float32), "jpeg": buf.getvalue()},
        {"pos": np.eye(3, dtype=np.float32), "idx": np.array([[0, 2, 1]]), "color": np.full((3, 3), 0.5, np.float32)},
    ]
    data = T.glb_bytes(parts)
    assert data[:4] == b"glTF" and struct.unpack("<I", data[8:12])[0] == len(data)
    n = struct.unpack("<I", data[12:16])[0]
    doc = json.loads(data[20:20 + n])
    prims = doc["meshes"][0]["primitives"]
    assert len(prims) == 2 and "TEXCOORD_0" in prims[0]["attributes"] and "COLOR_0" in prims[1]["attributes"]
    assert doc["images"][0]["mimeType"] == "image/jpeg"
    import trimesh

    scene = trimesh.load(io.BytesIO(data), file_type="glb")
    assert len(scene.geometry) == 2
