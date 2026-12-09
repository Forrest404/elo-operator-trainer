"""From scan points and cameras to the room the trainer loads (layout.json).

The room frame: metres, +Y up, the floor at y = 0, the walls along x and z, and the robot's start
facing -Z (the trainer always starts the robot facing -Z). Every step that turns the room is folded
into one matrix, so the mesh made from the same photos lands exactly on the physics boxes.
"""
from __future__ import annotations

import math

import numpy as np
from scipy import ndimage

import geometry as G

#: the robot's base is 0.548 m across; a little more keeps it off walls
ROBOT_RADIUS = 0.3
#: surface heights the claw can work at (m)
REACH = (0.35, 1.05)
#: from the base centre, how far the claw reaches out (m)
ARM_REACH = 0.6

#: the kitchen's trash, in the order they are given a spot
TRASH = ["Soda can", "Plastic bottle", "Paper ball", "Takeaway box", "Banana peel"]
#: other things to pick up, when there is room on the surfaces
EXTRAS = ["Apple", "Mug", "Plate"]


def ry(angle: float) -> np.ndarray:
    """Rotation about +Y taking direction (cos a, sin a) in (x, z) to +x."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def turn_xz(xz: np.ndarray, k: int) -> np.ndarray:
    """(x, z) pairs turned by k quarter turns, the same way as ry(k * pi / 2)."""
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][k % 4]
    xz = np.asarray(xz, float)
    return np.c_[c * xz[:, 0] + s * xz[:, 1], -s * xz[:, 0] + c * xz[:, 1]]


def quarter_turns(fx: float, fz: float) -> int:
    """How many quarter turns bring the facing (fx, fz) closest to -Z."""
    return int(np.argmin([turn_xz(np.array([[fx, fz]]), k)[0, 1] for k in range(4)]))


def assign_props(surface, floor) -> list[dict]:
    """Labels for the spots. Everything goes on surfaces the claw can reach: the drill counts an item
    on the floor as already dropped. Trash first, as much as fits; the extras only where a surface is
    left. `floor` is not used. pos is where the prop's bottom rests."""
    s = list(surface)
    out = []
    for label in TRASH:
        if s:
            out.append({"label": label, "pos": [float(v) for v in s.pop(0)]})
    for label in EXTRAS:
        if s:
            out.append({"label": label, "pos": [float(v) for v in s.pop(0)]})
    return out


def build_layout(pts: np.ndarray, cams: np.ndarray, cam_down: np.ndarray, photos: int, seed: int = 0):
    """Level, square up and turn the scan; boxes for physics; start, bin and props.

    pts (N,3) scan points, cams (M,3) camera centres and cam_down (M,3) each camera's image-down
    direction, all in the scan's own frame. Returns (layout dict, M) where M is the 4x4 similarity
    taking scan coordinates to the room."""
    notes = []
    lev = G.level_room(pts, cams, cam_down)
    if lev.scale_from == "ceiling":
        notes.append(f"scale set from the ceiling, taken as {G.CEILING_HEIGHT} m (the scan put it at "
                     f"{G.CEILING_HEIGHT / lev.scale:.2f} m)")
    elif lev.scale_from == "phone":
        notes.append(f"scale set from a phone height of {G.PHONE_HEIGHT} m (the scan put it at "
                     f"{G.PHONE_HEIGHT / lev.scale:.2f} m)")
    p = lev.apply(pts)
    Rw = ry(G.wall_direction(p))
    p = p @ Rw.T

    cols = G.columns(p)
    free = G.free_floor(cols)
    boxes = G.boxes_for_physics(cols, free)
    spots = G.place(cols, free, ROBOT_RADIUS, REACH, ARM_REACH, n_surface=10, n_floor=5, seed=seed,
                    tops=G.box_tops(cols, boxes))
    if not spots.surface:
        raise ValueError("no table or worktop between 35 and 105 cm high was found for the trash. "
                         "Film the room again, pointing the phone at the tables and worktops too")

    k = quarter_turns(*spots.facing)
    Rq = ry(k * math.pi / 2)
    A = Rq @ Rw
    M = np.eye(4)
    M[:3, :3] = A @ (lev.scale * lev.R)
    M[:3, 3] = A @ lev.t

    def xz(v):
        return turn_xz(np.array([[v[0], v[-1]]]), k)[0]

    out_boxes = []
    for b in boxes:
        cx, cz = xz(b.centre)
        hx, hy, hz = b.half
        if k % 2:
            hx, hz = hz, hx
        out_boxes.append({"name": b.name, "centre": [float(cx), float(b.centre[1]), float(cz)], "half": [float(hx), float(hy), float(hz)]})

    spawn = xz(spots.spawn)
    bin_xz = xz(spots.bin)

    def turned(spots3):
        keep = []
        for x, y, z in spots3:
            tx, tz = xz((x, z))
            if math.hypot(tx - bin_xz[0], tz - bin_xz[1]) > 0.35:
                keep.append((float(tx), float(y), float(tz)))
        return keep

    props = assign_props(turned(spots.surface), turned(spots.floor))
    trash = sum(p["label"] in TRASH for p in props)
    if not trash:
        raise ValueError("no table or worktop the robot can reach was found for the trash. "
                         "Film the room again, pointing the phone at the tables and worktops too")
    if trash < len(TRASH):
        notes.append(f"only room for {trash} pieces of trash on the tables and worktops")

    # the ground: all the floor the robot can reach, with the edge walls round it
    g = cols.grid
    ii, kk = np.nonzero(ndimage.binary_dilation(free, iterations=4))
    corners = np.array([[g.x0 + ii.min() * G.CELL, g.z0 + kk.min() * G.CELL], [g.x0 + (ii.max() + 1) * G.CELL, g.z0 + (kk.max() + 1) * G.CELL]])
    c = turn_xz(np.array([[corners[a, 0], corners[b, 1]] for a in (0, 1) for b in (0, 1)]), k)
    fmin, fmax = c.min(axis=0), c.max(axis=0)
    top = max([2.4] + [b["centre"][1] + b["half"][1] for b in out_boxes])

    layout = {
        "version": 1,
        "mesh": "scan.glb",
        "photos": int(photos),
        "floor": {"min": [float(fmin[0]), float(fmin[1])], "max": [float(fmax[0]), float(fmax[1])]},
        "bounds": {"min": [float(fmin[0]), 0.0, float(fmin[1])], "max": [float(fmax[0]), float(top), float(fmax[1])]},
        "boxes": out_boxes,
        "spawn": [float(spawn[0]), float(spawn[1])],
        "bin": [float(bin_xz[0]), float(bin_xz[1])],
        "props": props,
        "scale": {"factor": float(lev.scale), "guessed": bool(lev.scale_guessed), "from": lev.scale_from, "phoneHeight": float(lev.phone_height)},
        "notes": notes,
    }
    return layout, M


def flatten_floor(v: np.ndarray, boxes: list[dict], bump: float = G.BUMP, margin: float = 0.04) -> np.ndarray:
    """The mesh's floor as one flat plane: every vertex lower than `bump` that is not under the
    furniture's boxes goes to y = 0 (the physics floor is flat, so the floor you see is too)."""
    out = v.copy()
    low = out[:, 1] < bump
    for b in boxes:
        if not b["name"].startswith("Solid"):
            continue
        (cx, _, cz), (hx, _, hz) = b["centre"], b["half"]
        low &= ~((np.abs(out[:, 0] - cx) <= hx + margin) & (np.abs(out[:, 2] - cz) <= hz + margin))
    out[low, 1] = 0.0
    return out


def floor_patch(layout: dict, colour: np.ndarray, below: float = 0.004):
    """A flat rectangle over the whole floor, just under the scan's own: it shows wherever the scan
    left a hole. Returns vertices, two up-facing triangles and their colours."""
    (x0, z0), (x1, z1) = layout["floor"]["min"], layout["floor"]["max"]
    v = np.array([[x0, -below, z0], [x1, -below, z0], [x1, -below, z1], [x0, -below, z1]], float)
    f = np.array([[0, 2, 1], [0, 3, 2]])
    return v, f, np.tile(np.asarray(colour, float), (4, 1))
