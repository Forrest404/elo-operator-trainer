"""A map of the room so far, made while the phone is still filming.

The worker (worker.py) holds the 3D model and calls map_once whenever enough new photos have come in: it
works out the room from some of them and writes preview.json, a top-down map (floor seen, things
standing, walls, gaps not filmed yet) and where the phone has been.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

import geometry as G
import room as R

#: map cell (m)
CELL = 0.08
#: a new map once this many photos exist, and then after this many more
FIRST, EVERY = 8, 6
#: a wall seen with holes still closes the room (cells, each side)
WALL_SEAL = 2
#: a gap worth filming is this many cells wide somewhere, and this many cells in all
GAP_WIDTH, GAP_CELLS = 3, 12
#: how far round the phone (and round what was seen) the map looks for parts of the room not filmed (cells)
REACH = 15
#: for telling whether the filmed walls close the room, walls are grown by this many cells, which shuts
#: doorways and gaps up to about 1 m
DOOR_SEAL = 6
#: the most coverage a room whose walls are not closed round the phone can show: never "complete"
OPEN_MAX = 0.7
#: the coverage at which the phone says the room looks complete (as COMPLETE in src/roomscan/coverage.ts)
COMPLETE = 0.75
#: photos per map: the newest few, the rest spread over the whole walk
MOST, NEWEST = 24, 4


def _direction(h) -> tuple | None:
    """Which way a photo looks, coarsely: 30 degree sectors, and level or down at the floor."""
    if not h or h[0] is None or not math.isfinite(h[0]):
        return None
    pitch = h[1] if len(h) > 1 and h[1] is not None and math.isfinite(h[1]) else 0.0
    return int((h[0] % 360) // 30), pitch < -25


def pick_preview(paths: list, most: int = MOST, newest: int = NEWEST, headings: list | None = None) -> list:
    """The photos for one map: the newest few, and the rest spread over the directions filmed (when the
    phone sent headings) or else over the whole walk."""
    if len(paths) <= most:
        return list(paths)
    cut = len(paths) - newest
    older, new = list(range(cut)), list(range(cut, len(paths)))
    want = most - newest
    dirs = [_direction(headings[i]) if headings and i < len(headings) else None for i in older]
    if sum(d is not None for d in dirs) >= len(older) // 2:
        groups: dict = {}
        for i, d in zip(older, dirs):
            groups.setdefault(d, []).append(i)
        # round robin over the directions; within one, spread over time
        rounds = {d: _spread_order(g) for d, g in groups.items()}
        chosen: list[int] = []
        while len(chosen) < want:
            for d in list(rounds):
                if rounds[d] and len(chosen) < want:
                    chosen.append(rounds[d].pop(0))
            rounds = {d: r for d, r in rounds.items() if r}
    else:
        chosen = list(np.unique(np.linspace(0, cut - 1, want).round().astype(int)))
    return [paths[i] for i in sorted(set(chosen) | set(new))]


def _spread_order(g: list[int]) -> list[int]:
    """The items of g in an order that spreads them out: first, last, middle, quarters..."""
    out, seen = [], set()
    n = len(g)
    step = 1
    while len(out) < n:
        for j in np.linspace(0, n - 1, step + 1).round().astype(int):
            if j not in seen:
                seen.add(j)
                out.append(g[j])
        step *= 2
    return out


def due(total: int, last: int) -> bool:
    return total >= FIRST and (last == 0 or total - last >= EVERY)


def _yaw(f: np.ndarray) -> np.ndarray:
    """Facing in the map, degrees clockwise seen from above: 0 = -z (up on the map), 90 = +x."""
    return np.degrees(np.arctan2(f[:, 0], -f[:, 2])) % 360


def _offset(headings, yaws) -> float | None:
    """The angle to subtract from a phone heading to get a map direction: a circular average of
    heading - yaw, done twice so a few wrong headings don't pull it."""
    d = np.array([h - y for h, y in zip(headings, yaws) if h is not None and math.isfinite(h)])
    if len(d) < 3:
        return None
    a = np.radians(d)
    mean = math.atan2(np.sin(a).mean(), np.cos(a).mean())
    close = np.abs((a - mean + np.pi) % (2 * np.pi) - np.pi) < np.radians(30)
    if close.sum() < 3:
        return None
    mean = math.atan2(np.sin(a[close]).mean(), np.cos(a[close]).mean())
    return round(math.degrees(mean) % 360, 1)


def make_map(pts: np.ndarray, cams: np.ndarray, cam_down: np.ndarray, cam_fwd: np.ndarray, headings=None) -> dict:
    """The map, from scan points and cameras in the scan's own frame. headings: the phone's heading
    for each camera (or None), to find the turn from phone headings to the map."""
    lev = G.level_room(pts, cams, cam_down)
    p = lev.apply(pts)
    Rw = R.ry(G.wall_direction(p))
    p = p @ Rw.T
    c = lev.apply(cams) @ Rw.T
    f = (cam_fwd @ lev.R.T) @ Rw.T

    cols = G.columns(p)
    g = cols.grid
    # the build works on a 4 cm grid; the map shows 8 cm cells: a cell holds the most of what is in it
    k = round(CELL / G.CELL)
    nx, nz = -(-g.nx // k), -(-g.nz // k)

    def coarse(m):
        pad = np.zeros((nx * k, nz * k), m.dtype)
        pad[: g.nx, : g.nz] = m
        return pad.reshape(nx, k, nz, k).max(axis=(1, 3))

    top = coarse(cols.base_top)
    wall = top > G.TALL
    standing = (top > 0.05) & ~wall
    seen = ndimage.binary_closing(coarse(cols.floor_seen), structure=np.ones((3, 3))) & ~wall & ~standing
    occupied = seen | standing | wall

    # the room: reachable from where the phone has been without crossing a wall. The map looks REACH
    # cells beyond what was seen and beyond the phone, so the far side of an unfilmed room, or the floor
    # round a phone standing past what it has filmed, shows as gaps. An unfilmed corner is reachable (its
    # walls were never seen) and so a gap; the other side of a filmed wall is not.
    ii, kk = np.nonzero(occupied)
    i0, i1 = np.percentile(ii, [0.5, 99.5]).round().astype(int)
    k0, k1 = np.percentile(kk, [0.5, 99.5]).round().astype(int)
    ci = np.floor((c[:, 0] - g.x0) / CELL).astype(int)
    ck = np.floor((c[:, 2] - g.z0) / CELL).astype(int)
    lo_i, hi_i = min(i0, ci.min()) - REACH, max(i1, ci.max()) + REACH + 1
    lo_k, hi_k = min(k0, ck.min()) - REACH, max(k1, ck.max()) + REACH + 1

    def grow(m):  # the layer on the grown grid: from (lo_i, lo_k) to (hi_i, hi_k), outside the scan empty
        out = np.zeros((hi_i - lo_i, hi_k - lo_k), bool)
        a, b = max(lo_i, 0), min(hi_i, nx)
        e, f = max(lo_k, 0), min(hi_k, nz)
        out[a - lo_i: b - lo_i, e - lo_k: f - lo_k] = m[a:b, e:f]
        return out

    seen, standing, wall, occupied = grow(seen), grow(standing), grow(wall), grow(occupied)
    nx, nz = seen.shape
    gx0, gz0 = g.x0 + lo_i * CELL, g.z0 + lo_k * CELL
    ci, ck = ci - lo_i, ck - lo_k

    def from_phone(seal):
        """The open cells (walls grown by seal) the phone can walk to, and whether that reaches the edge."""
        open_ = ~ndimage.binary_dilation(wall, iterations=seal)
        # a phone standing in a grown wall walks from the nearest open cell
        _, (ni, nk) = ndimage.distance_transform_edt(~open_, return_indices=True)
        lab, _ = ndimage.label(open_)
        ids = {int(lab[ni[a, b], nk[a, b]]) for a, b in zip(ci, ck)} - {0}
        reach = np.isin(lab, list(ids))
        edge = reach[[0, -1], :].any() or reach[:, [0, -1]].any()
        return reach, edge

    reach, _ = from_phone(WALL_SEAL)
    room, leaks = from_phone(DOOR_SEAL)
    closed = not leaks
    if closed:  # gaps only inside the room the walls close (grown back out to the walls), not past a doorway
        reach &= ndimage.binary_dilation(room, iterations=DOOR_SEAL + 1)
    gap = reach & ~occupied
    # thin strips beside furniture and specks between points are not places to go and film: keep the
    # patches at least GAP_WIDTH cells wide somewhere, and of them those of GAP_CELLS or more
    core = ndimage.binary_opening(gap, structure=np.ones((GAP_WIDTH, GAP_WIDTH)))
    gl, n = ndimage.label(gap)
    keep = set(np.unique(gl[core]).tolist()) - {0}
    if keep:
        sizes = ndimage.sum(gap, gl, sorted(keep))
        keep = {lab for lab, sz in zip(sorted(keep), sizes) if sz >= GAP_CELLS}
    gap = np.isin(gl, list(keep))

    inside = occupied | gap
    ii, kk = np.nonzero(inside)
    a0, a1, b0, b1 = ii.min(), ii.max() + 1, kk.min(), kk.max() + 1
    chars = np.full((nx, nz), " ")
    chars[seen] = "."
    chars[standing] = "#"
    chars[wall] = "W"
    chars[gap] = "?"
    chars = chars[a0:a1, b0:b1]
    x0, z0 = gx0 + a0 * CELL, gz0 + b0 * CELL
    rows = ["".join(chars[:, r]) for r in range(chars.shape[1])]  # one string per z row, x along it

    yaws = _yaw(f)
    n_seen, n_gap = int(seen.sum()), int(gap.sum())
    return {
        "version": 1,
        "cell": CELL,
        "x0": round(float(x0), 3),
        "z0": round(float(z0), 3),
        "nx": int(a1 - a0),
        "nz": int(b1 - b0),
        "rows": rows,
        "cams": [[round(float(x), 2), round(float(z), 2), round(float(y), 1)] for (x, _, z), y in zip(c, yaws)],
        "coverage": round(min(n_seen / max(n_seen + n_gap, 1), 1.0 if closed else OPEN_MAX), 3),
        "closed": closed,
        "compassOffsetDeg": _offset(headings, yaws) if headings is not None else None,
    }


# --------------------------------------------------------------------------- the worker


def headings_for(folder: Path, names: list[str], both: bool = False) -> list | None:
    """The phone's heading (or [heading, pitch] with both) for each photo, None where it sent none."""
    try:
        h = json.loads((folder / "images" / "headings.json").read_text())
    except (OSError, ValueError):
        return None
    out = [(h.get(n) if both else h.get(n, [None])[0]) for n in names]
    return out if any(v is not None for v in out) else None


def write_json(path: Path, obj: dict) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, allow_nan=False))
    os.replace(tmp, path)


def map_once(model, folder: Path, device: str) -> dict:
    """One map of the scan in folder, from the photos so far; written to preview.json and returned."""
    import run as RUN

    photos = sorted((folder / "images").glob("*.jp*g"))
    total = len(photos)
    heads = headings_for(folder, [p.name for p in photos], both=True)
    pick = pick_preview(photos, headings=heads)
    t = time.time()
    rec = RUN.infer(model, pick, device)
    pts = RUN.confident_points(rec, keep=0.9, most=400_000)
    pose = rec["pose"]
    m = make_map(pts, pose[:, :3, 3], pose[:, :3, 1], pose[:, :3, 2], headings_for(folder, [p.name for p in pick]))
    m.update(made=int(time.time() * 1000), photosUsed=len(pick), photosTotal=total, seconds=round(time.time() - t, 1))
    write_json(folder / "preview.json", m)
    print(f"map from {len(pick)} of {total} photos in {time.time() - t:.1f} s, coverage {m['coverage']}", flush=True)
    return m


if __name__ == "__main__":
    # one map of a room folder, for trying things out: python preview.py <room folder>
    import run as RUN

    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--device", default="mps")
    a = ap.parse_args()
    os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")
    map_once(RUN.load_model(a.device), a.folder, a.device)
