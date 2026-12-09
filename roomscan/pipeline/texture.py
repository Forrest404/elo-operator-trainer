"""The room you see, painted with the photos themselves.

The scan's own surfaces are only as good as the 3D step: walls with holes, a lumpy floor, shards of
furniture, colours smeared over 2.5 cm. So the room is built from clean parts and painted from the
photos:

  - the shell: a flat floor over the room's whole plan and solid walls along its outline, up to the
    ceiling, so there are no holes;
  - the furniture: its physics boxes, so what you see is exactly what the robot touches and things
    put on a table sit on the table you see;
  - every face painted from the photo that sees it best (head on, close, not hidden behind
    something), with neighbouring faces kept on the same photo so there are no seams of teeth, and
    each photo's brightness evened out against the others. Where no photo sees a surface, the
    colours round it are blended in.

The GLB has one part per photo used (the photo as its texture, as JPEG) and one part with vertex
colours for the faces no photo sees.
"""
from __future__ import annotations

import io
import json
import struct

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

import geometry as G

FURNITURE, FLOOR, WALL = 0, 1, 2
#: the shell is cut into pieces this size (m), so each can take the photo that sees it best
STEP = 0.1
#: how much neighbouring faces prefer the same photo, against how well each photo sees a face
SAME_PHOTO = 0.35
#: faces are grouped in cubes this size (m) and one photo is picked per group where it can be:
#: furniture, and the flat walls and floor (where one photo covers more)
GROUP = 0.4
GROUP_FLAT = 1.0
#: the longest side of a photo kept as a texture (px)
TEXTURE_MAX = 2048


# --------------------------------------------------------------------------- the shell


def _grid_quads(origin, du, dv, nu, nv):
    """A grid of nu x nv quads from origin along du and dv (whole lengths): vertices and triangles
    facing du x dv."""
    s = np.linspace(0, 1, nu + 1)
    t = np.linspace(0, 1, nv + 1)
    S, T_ = np.meshgrid(s, t, indexing="ij")
    v = origin + S.ravel()[:, None] * du + T_.ravel()[:, None] * dv
    idx = np.arange(v.shape[0]).reshape(nu + 1, nv + 1)
    a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
    return v, np.r_[np.c_[a, b, c], np.c_[a, c, d]]


def shell_mesh(layout: dict, step: float = STEP):
    """The floor over the room's plan and the walls round it, in the layout's frame. Returns
    vertices, triangles and each triangle's kind (FLOOR or WALL). Floors face up, walls face in."""
    from room import turn_xz

    sh = layout["shell"]
    p = sh["plan"]
    mask = np.array([[c == "1" for c in r] for r in p["rows"]], bool)
    cell, k = p["cell"], sh["turns"]
    vs, fs, kinds = [], [], []
    n = 0
    for i0, k0, i1, k1 in G.merge_rects(mask):
        x0, z0 = p["x0"] + i0 * cell, p["z0"] + k0 * cell
        x1, z1 = p["x0"] + i1 * cell, p["z0"] + k1 * cell
        nu, nv = max(1, int(np.ceil((x1 - x0) / step))), max(1, int(np.ceil((z1 - z0) / step)))
        # along z then along x: (0,0,1) x (1,0,0) = +y, facing up
        v, f = _grid_quads(np.array([x0, 0.0, z0]), np.array([0, 0, z1 - z0]), np.array([x1 - x0, 0, 0]), nv, nu)
        xz = turn_xz(v[:, [0, 2]], k)
        v = np.c_[xz[:, 0], v[:, 1], xz[:, 1]]
        vs.append(v), fs.append(f + n), kinds.append(np.full(len(f), FLOOR))
        n += len(v)
    h = sh["height"]
    for x0, z0, x1, z1, nx, nz in sh["walls"]:
        a, b = np.array([x0, 0.0, z0]), np.array([x1, 0.0, z1])
        along = b - a
        length = float(np.linalg.norm(along))
        if length < 1e-6:
            continue
        up = np.array([0, h, 0.0])
        nu, nv = max(1, int(np.ceil(length / step))), max(1, int(np.ceil(h / step)))
        # facing along x up; flip the order where that points out of the room
        if np.cross(along, up) @ np.array([nx, 0, nz]) > 0:
            v, f = _grid_quads(a, along, up, nu, nv)
        else:
            v, f = _grid_quads(a, up, along, nv, nu)
        vs.append(v), fs.append(f + n), kinds.append(np.full(len(f), WALL))
        n += len(v)
    return np.concatenate(vs), np.concatenate(fs), np.concatenate(kinds)


# --------------------------------------------------------------------------- the furniture


def _face(origin, du, dv, normal, step):
    """One side of a box as a grid of pieces about `step` across, facing `normal`."""
    nu = max(1, int(np.ceil(np.linalg.norm(du) / step)))
    nv = max(1, int(np.ceil(np.linalg.norm(dv) / step)))
    if np.cross(du, dv) @ normal >= 0:
        return _grid_quads(origin, du, dv, nu, nv)
    return _grid_quads(origin, dv, du, nv, nu)


def furniture_mesh(layout: dict, plan, step: float = STEP):
    """The furniture as its physics boxes: tops and sides (and the undersides of things up in the
    air), facing out. Tall boxes along the walls are the walls themselves, which the shell has."""
    h = layout["shell"]["height"]
    vs, fs = [], []
    n = 0
    for b in layout["boxes"]:
        name = b["name"]
        if not (name.startswith("Solid") or name.startswith("High")):
            continue
        c, hh = np.array(b["centre"], float), np.array(b["half"], float)
        lo, hi = c - hh, c + hh
        hi[1] = min(hi[1], h)
        if name.startswith("Solid") and hi[1] >= G.TALL and not plan.inside(c[[0, 2]][None])[0]:
            continue
        if hi[1] <= lo[1]:
            continue
        dx, dy, dz = np.array([hi[0] - lo[0], 0, 0]), np.array([0, hi[1] - lo[1], 0]), np.array([0, 0, hi[2] - lo[2]])
        sides = [
            (np.array([lo[0], hi[1], lo[2]]), dx, dz, np.array([0, 1.0, 0])),
            (lo, dy, dz, np.array([-1.0, 0, 0])),
            (np.array([hi[0], lo[1], lo[2]]), dy, dz, np.array([1.0, 0, 0])),
            (lo, dx, dy, np.array([0, 0, -1.0])),
            (np.array([lo[0], lo[1], hi[2]]), dx, dy, np.array([0, 0, 1.0])),
        ]
        if lo[1] > 0.05:
            sides.append((lo, dx, dz, np.array([0, -1.0, 0])))
        for o, du, dv, nrm in sides:
            v, f = _face(o, du, dv, nrm, step)
            vs.append(v), fs.append(f + n)
            n += len(v)
    if not vs:
        return np.zeros((0, 3)), np.zeros((0, 3), int)
    return np.concatenate(vs), np.concatenate(fs)


# --------------------------------------------------------------------------- which photo paints each face


def _project(p, cam):
    """Pixel coordinates and depth of points p in a camera {R (camera to room), t, K}."""
    pc = (p - cam["t"]) @ cam["R"]
    z = pc[:, 2]
    zs = np.where(np.abs(z) < 1e-9, 1e-9, z)
    K = cam["K"]
    return np.c_[K[0, 0] * pc[:, 0] / zs + K[0, 2], K[1, 1] * pc[:, 1] / zs + K[1, 2]], z


def view_scores(v, f, cams, margin: float = 2.0):
    """For every face and photo, how well that photo sees the face (0 where it does not: off the
    picture, edge on, or hidden behind something)."""
    import open3d as o3d

    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.core.Tensor(v.astype(np.float32)), o3d.core.Tensor(f.astype(np.uint32)))
    centre = v[f].mean(axis=1)
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    score = np.zeros((len(f), len(cams)), np.float32)
    for j, cam in enumerate(cams):
        w, h = cam["wh"]
        uv, z = _project(v, cam)
        inside = (z > 0.05) & (uv[:, 0] >= margin) & (uv[:, 0] <= w - 1 - margin) & (uv[:, 1] >= margin) & (uv[:, 1] <= h - 1 - margin)
        ok = inside[f].all(axis=1)
        d = centre - cam["t"]
        dist = np.linalg.norm(d, axis=1)
        dirs = d / np.maximum(dist[:, None], 1e-9)
        cos = np.abs((n * dirs).sum(axis=1))
        ok &= cos > 0.25
        idx = np.flatnonzero(ok)
        if not len(idx):
            continue
        rays = np.c_[np.repeat(cam["t"][None], len(idx), axis=0), dirs[idx]].astype(np.float32)
        hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        seen = hit >= dist[idx] - np.maximum(0.03, 0.02 * dist[idx])
        idx = idx[seen]
        cuv, _ = _project(centre[idx], cam)
        r = np.maximum(np.abs(cuv[:, 0] - w / 2) / (w / 2), np.abs(cuv[:, 1] - h / 2) / (h / 2))
        score[idx, j] = cos[idx] / dist[idx] * (1 - 0.4 * r ** 2) * cam["K"][0, 0] / 1000
    return score


def choose_views(v, f, cams, score=None, group_size=None):
    """Which photo paints each face (-1: none sees it) and each face corner's pixel in it. Faces are
    grouped in GROUP cubes by the way they face; a group takes the photo that suits most of it, and
    a face keeps its own best photo only where the group's is much worse or does not see it."""
    if score is None:
        score = view_scores(v, f, cams)
    best = score.argmax(axis=1)
    best_s = score[np.arange(len(f)), best]
    centre = v[f].mean(axis=1)
    n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    axis = np.abs(n).argmax(axis=1)
    size = np.full(len(f), GROUP) if group_size is None else np.asarray(group_size, float)
    key = np.c_[np.floor(centre / size[:, None]).astype(int), axis * 2 + (n[np.arange(len(f)), axis] > 0), size * 100]
    _, group = np.unique(key, axis=0, return_inverse=True)
    group = group.ravel()
    total = np.zeros((group.max() + 1, len(cams)), np.float64)
    np.add.at(total, group, score)
    pick = total.argmax(axis=1)[group]
    pick_s = score[np.arange(len(f)), pick]
    label = np.where(pick_s >= 0.6 * best_s, pick, best)
    label = np.where(best_s > 0, label, -1)
    label = smooth_labels(f, score, label)
    uv = np.zeros((len(f), 3, 2))
    for j, cam in enumerate(cams):
        sel = np.flatnonzero(label == j)
        if len(sel):
            p, _ = _project(v[f[sel]].reshape(-1, 3), cam)
            uv[sel] = p.reshape(-1, 3, 2)
    return label, uv


def face_neighbours(f: np.ndarray) -> np.ndarray:
    """For each face, the (up to 3) faces it shares an edge with; -1 where there are fewer."""
    e = np.sort(np.r_[f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]], axis=1)
    fid = np.tile(np.arange(len(f)), 3)
    order = np.lexsort((e[:, 1], e[:, 0]))
    e, fid = e[order], fid[order]
    same = (e[1:] == e[:-1]).all(axis=1)
    a, b = fid[:-1][same], fid[1:][same]
    src, dst = np.r_[a, b], np.r_[b, a]
    order = np.argsort(src, kind="stable")
    src, dst = src[order], dst[order]
    first = np.r_[0, np.flatnonzero(np.diff(src)) + 1]
    slot = np.arange(len(src)) - np.repeat(first, np.diff(np.r_[first, len(src)]))
    nb = np.full((len(f), 3), -1)
    keep = slot < 3
    nb[src[keep], slot[keep]] = dst[keep]
    return nb


def smooth_labels(f: np.ndarray, score: np.ndarray, label: np.ndarray, same: float = SAME_PHOTO, rounds: int = 24) -> np.ndarray:
    """Neighbouring faces moved onto the same photo where it sees them nearly as well: each face
    takes, of its own photo and its neighbours', the one with the best fit (how well it sees the face,
    against its best) less `same` for every neighbour on a different photo."""
    nb = face_neighbours(f)
    top = np.maximum(score.max(axis=1), 1e-12)
    fit = score / top[:, None]
    best = np.where(score.max(axis=1) > 0, score.argmax(axis=1), -1)
    label = label.copy()
    rows = np.arange(len(f))
    # half the faces move each round (all at once, neighbours would swap places back and forth)
    half = np.random.default_rng(0).random((rounds, len(f))) < 0.5
    for r in range(rounds):
        nl = np.where(nb >= 0, label[np.maximum(nb, 0)], -1)
        cand = np.c_[label, best, nl]
        cost = np.full(cand.shape, np.inf)
        for k in range(cand.shape[1]):
            ok = cand[:, k] >= 0
            d = np.where(ok, fit[rows, np.maximum(cand[:, k], 0)], 0.0)
            ok &= d > 0
            differ = ((nl >= 0) & (nl != cand[:, k][:, None])).sum(axis=1)
            cost[ok, k] = -d[ok] + same * differ[ok]
        pick = cand[rows, cost.argmin(axis=1)]
        wrong = (label < 0) | (fit[rows, np.maximum(label, 0)] <= 0)  # on a photo that does not see it: move now
        pick = np.where(np.isfinite(cost.min(axis=1)) & (half[r] | wrong), pick, label)
        label = pick
    return label


def fill_colours(v: np.ndarray, f: np.ndarray, known: np.ndarray, rounds: int = 400) -> np.ndarray:
    """Colours for every vertex: where `known` has one (not NaN) it stays; the rest are blended in
    from their neighbours along the mesh. Vertices no known colour reaches stay NaN."""
    e = np.r_[f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]
    A = coo_matrix((np.ones(2 * len(e)), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]])), shape=(len(v), len(v))).tocsr()
    fixed = ~np.isnan(known).any(axis=1)
    val = np.where(fixed[:, None], known, 0.0)
    w = fixed.astype(float)
    for _ in range(rounds):
        num, den = A @ (val * w[:, None]), A @ w
        upd = ~fixed & (den > 0)
        if not upd.any():
            break
        val[upd] = num[upd] / den[upd, None]
        w[upd] = 1.0
    return np.where(w[:, None] > 0, val, np.nan)


def exposure_gains(samples, n_photos: int, clip=(0.6, 1.6)) -> np.ndarray:
    """A brightness gain per photo (per colour channel) that makes the photos agree where they see the
    same face: samples are (face, photo, rgb). Least squares on the logs, the gains' mean log 0."""
    by_face: dict[int, list] = {}
    for fi, j, rgb in samples:
        by_face.setdefault(fi, []).append((j, np.log(np.maximum(np.asarray(rgb, float), 1e-3))))
    rows, rhs = [], []
    for obs in by_face.values():
        for (j0, l0), (j1, l1) in zip(obs, obs[1:]):
            if j0 != j1:
                rows.append((j0, j1))
                rhs.append(l1 - l0)  # g0 - g1 = l1 - l0 makes l0 + g0 = l1 + g1
    if not rows:
        return np.ones((n_photos, 3))
    A = np.zeros((len(rows) + 1, n_photos))
    for r, (j0, j1) in enumerate(rows):
        A[r, j0], A[r, j1] = 1, -1
    A[-1] = 1.0
    b = np.r_[np.asarray(rhs), np.zeros((1, 3))]
    logs, *_ = np.linalg.lstsq(A, b, rcond=None)
    return np.clip(np.exp(logs), *clip)


# --------------------------------------------------------------------------- the GLB


def glb_bytes(parts: list[dict]) -> bytes:
    """A GLB of one mesh: per part pos (n,3), idx (m,3), and either uv (n,2) with jpeg (bytes), or
    color (n,3) (sRGB, as the trainer reads it). Materials are unlit."""
    blob = bytearray()
    views, accessors, prims, materials, textures, images = [], [], [], [], [], []

    def add(data: bytes, target=None) -> int:
        while len(blob) % 4:
            blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), **({"target": target} if target else {})})
        blob.extend(data)
        return len(views) - 1

    def accessor(a: np.ndarray, kind: str, ctype: int, target: int, minmax=False) -> int:
        a = np.ascontiguousarray(a)
        acc = {"bufferView": add(a.tobytes(), target), "componentType": ctype, "count": int(a.shape[0]), "type": kind}
        if minmax:
            acc["min"], acc["max"] = a.min(axis=0).tolist(), a.max(axis=0).tolist()
        accessors.append(acc)
        return len(accessors) - 1

    for part in parts:
        attrs = {"POSITION": accessor(part["pos"].astype(np.float32), "VEC3", 5126, 34962, minmax=True)}
        mat = {"pbrMetallicRoughness": {"metallicFactor": 0.0, "roughnessFactor": 1.0}, "doubleSided": True,
               "extensions": {"KHR_materials_unlit": {}}}
        if "jpeg" in part:
            attrs["TEXCOORD_0"] = accessor(part["uv"].astype(np.float32), "VEC2", 5126, 34962)
            images.append({"bufferView": add(part["jpeg"]), "mimeType": "image/jpeg"})
            textures.append({"sampler": 0, "source": len(images) - 1})
            mat["pbrMetallicRoughness"]["baseColorTexture"] = {"index": len(textures) - 1}
        else:
            attrs["COLOR_0"] = accessor(part["color"].astype(np.float32), "VEC3", 5126, 34962)
        materials.append(mat)
        ind = accessor(part["idx"].astype(np.uint32).ravel(), "SCALAR", 5125, 34963)
        prims.append({"attributes": attrs, "indices": ind, "material": len(materials) - 1})

    doc = {"asset": {"version": "2.0", "generator": "elo roomscan"}, "scene": 0, "scenes": [{"nodes": [0]}],
           "nodes": [{"mesh": 0, "name": "Scan"}], "meshes": [{"primitives": prims}], "materials": materials,
           "accessors": accessors, "bufferViews": views, "buffers": [{"byteLength": 0}],
           "extensionsUsed": ["KHR_materials_unlit"]}
    if textures:
        doc.update(textures=textures, images=images,
                   samplers=[{"magFilter": 9729, "minFilter": 9987, "wrapS": 33071, "wrapT": 33071}])
    while len(blob) % 4:
        blob.append(0)
    doc["buffers"][0]["byteLength"] = len(blob)
    js = json.dumps(doc, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    total = 12 + 8 + len(js) + 8 + len(blob)
    return (struct.pack("<III", 0x46546C67, 2, total) + struct.pack("<II", len(js), 0x4E4F534A) + js
            + struct.pack("<II", len(blob), 0x004E4942) + bytes(blob))


# --------------------------------------------------------------------------- the whole job


def photo_K(K_model: np.ndarray, photo_wh, model_wh) -> np.ndarray:
    """The camera matrix for the full photo, from the one the 3D step found for its smaller copy
    (MapAnything shrinks each photo, then crops it to model_wh)."""
    from mapanything.utils.image import crop_resize_if_necessary
    from PIL import Image

    probe = np.array([[1000.0, 0, 0], [0, 1000.0, 0], [0, 0, 1]])
    out = crop_resize_if_necessary(Image.new("RGB", tuple(photo_wh)), resolution=tuple(model_wh), intrinsics=probe)
    Kp = out[1]
    sx, sy, tx, ty = Kp[0, 0] / 1000, Kp[1, 1] / 1000, Kp[0, 2], Kp[1, 2]
    K = np.array(K_model, float)
    return np.array([[K[0, 0] / sx, 0, (K[0, 2] - tx) / sx], [0, K[1, 1] / sy, (K[1, 2] - ty) / sy], [0, 0, 1]])


def _sample(img: np.ndarray, px: np.ndarray, shrink: int) -> np.ndarray:
    """Colours (0-1) of a shrunk photo at full-size pixel positions."""
    x = np.clip((px[:, 0] / shrink).astype(int), 0, img.shape[1] - 1)
    y = np.clip((px[:, 1] / shrink).astype(int), 0, img.shape[0] - 1)
    return img[y, x]


def textured_room(photos, rec: dict, M: np.ndarray, layout: dict, log=print) -> bytes:
    """The room's GLB: the shell and the furniture boxes, painted from the photos (paths, in the
    order the 3D step had them)."""
    from PIL import Image, ImageOps

    from room import Plan

    plan = Plan.from_layout(layout)
    sv, sf, skind = shell_mesh(layout)
    bv, bf = furniture_mesh(layout, plan)
    v = np.r_[sv, bv]
    f = np.r_[sf, bf + len(sv)]
    kind = np.r_[skind, np.full(len(bf), FURNITURE)]

    s = float(np.cbrt(np.linalg.det(M[:3, :3])))
    A = M[:3, :3] / s
    model_wh = (rec["rgb"].shape[2], rec["rgb"].shape[1])
    imgs, cams = [], []
    for i, path in enumerate(photos):
        img = ImageOps.exif_transpose(Image.open(path)).convert("RGB")
        K = photo_K(rec["K"][i], img.size, model_wh)
        k_ = min(1.0, TEXTURE_MAX / max(img.size))
        if k_ < 1:
            img = img.resize((round(img.width * k_), round(img.height * k_)), Image.LANCZOS)
            K = np.diag([k_, k_, 1.0]) @ K
        imgs.append(img)
        cams.append({"R": A @ rec["pose"][i][:3, :3], "t": M[:3, :3] @ rec["pose"][i][:3, 3] + M[:3, 3], "K": K, "wh": img.size})
    score = view_scores(v, f, cams)
    label, uv = choose_views(v, f, cams, score, np.where(kind == FURNITURE, GROUP, GROUP_FLAT))
    log(f"textures: {np.mean(label >= 0):.0%} of the faces painted from {len(np.unique(label[label >= 0]))} photos")

    # brightness: what each photo sees at faces several photos see
    SHRINK = 8
    small = [np.asarray(im.resize((max(1, im.width // SHRINK), max(1, im.height // SHRINK)), Image.BILINEAR), float) / 255 for im in imgs]
    centre = v[f].mean(axis=1)
    multi = np.flatnonzero((score > 0).sum(axis=1) >= 2)
    multi = np.random.default_rng(0).permutation(multi)[:20000]
    samples = []
    for j, cam in enumerate(cams):
        sel = multi[score[multi, j] > 0]
        if len(sel):
            p, _ = _project(centre[sel], cam)
            samples += [(int(fi), j, c) for fi, c in zip(sel, _sample(small[j], p, SHRINK))]
    samples.sort(key=lambda s_: s_[0])
    gain = exposure_gains(samples, len(cams))

    # where no photo sees: the painted colours round it blended in, else that kind of surface's colour
    known = np.full((len(v), 3), np.nan)
    for j in np.unique(label[label >= 0]):
        sel = np.flatnonzero(label == j)
        known[f[sel].ravel()] = _sample(small[j], uv[sel].reshape(-1, 2), SHRINK) * gain[j]
    filled = fill_colours(v, f, known)
    for kd in (FLOOR, WALL, FURNITURE):
        sel = np.unique(f[kind == kd])
        have = sel[~np.isnan(known[sel]).any(axis=1)]
        typical = np.median(known[have], axis=0) if len(have) else np.array([0.75, 0.73, 0.7])
        miss = sel[np.isnan(filled[sel]).any(axis=1)]
        filled[miss] = typical

    parts = []
    for j in np.unique(label[label >= 0]):
        sel = np.flatnonzero(label == j)
        used, inv = np.unique(f[sel], return_inverse=True)
        vert_uv = np.zeros((len(used), 2))
        vert_uv[inv.ravel()] = uv[sel].reshape(-1, 2)
        w, h = cams[j]["wh"]
        img = np.clip(np.asarray(imgs[j], float) * gain[j], 0, 255).astype(np.uint8)
        buf = io.BytesIO()
        Image.fromarray(img).save(buf, "JPEG", quality=90)
        parts.append({"pos": v[used], "idx": inv.reshape(-1, 3), "uv": (vert_uv + 0.5) / [w, h], "jpeg": buf.getvalue()})
    rest = np.flatnonzero(label < 0)
    if len(rest):
        used, inv = np.unique(f[rest], return_inverse=True)
        parts.append({"pos": v[used], "idx": inv.reshape(-1, 3), "color": np.clip(filled[used], 0, 1)})
    return glb_bytes(parts)
