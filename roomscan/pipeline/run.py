"""Turn a folder of room photos into a room the trainer can load.

    python run.py <room folder> [--max 48] [--device mps|cpu]

Reads <room>/images/*.jpg. Writes, in <room>:
  status.json   {stage, percent, message} while it works; stage "done" or "failed" at the end
  layout.json   boxes for physics, the robot's start, the bin, the props (see room.py)
  scan.glb      the room to look at: a coloured mesh in the same frame as layout.json
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback
from pathlib import Path

import numpy as np

import room as R

STAGES = {"queued": 0, "photos": 2, "model": 5, "3d": 15, "room": 60, "mesh": 70, "save": 95, "done": 100}


class Status:
    def __init__(self, folder: Path):
        self.path = folder / "status.json"

    def __call__(self, stage: str, message: str = "", percent: float | None = None, **extra):
        data = {"stage": stage, "percent": round(STAGES.get(stage, 0) if percent is None else percent), "message": message,
                "updated": time.time(), **extra}
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data))
        os.replace(tmp, self.path)
        print(f"[{data['percent']:3d}%] {stage}: {message}", flush=True)


def pick_photos(paths: list[Path], most: int) -> list[Path]:
    """Up to `most` photos spread evenly over the walk."""
    paths = sorted(paths)
    if len(paths) <= most:
        return paths
    idx = np.round(np.linspace(0, len(paths) - 1, most)).astype(int)
    return [paths[i] for i in idx]


def load_model(device: str):
    import torch  # noqa: F401
    from mapanything.models import MapAnything

    return MapAnything.from_pretrained("facebook/map-anything-apache").to(device).eval()


def infer(model, paths: list[Path], device: str) -> dict:
    """MapAnything on the photos: per view the 3D points, colours, depth, camera and a mask."""
    import torch
    from mapanything.utils.image import load_images

    views = load_images([str(p) for p in paths])
    with torch.no_grad():
        out = model.infer(views, memory_efficient_inference=True, use_amp=device != "cpu", amp_dtype="bf16",
                          apply_mask=True, mask_edges=True)

    def np_(t):
        return t.float().cpu().numpy()[0]

    res = {k: [] for k in ("pts", "rgb", "depth", "K", "pose", "mask", "conf")}
    for o in out:
        res["pts"].append(np_(o["pts3d"]))
        res["rgb"].append(np.clip(np_(o["img_no_norm"]), 0, 1))
        res["depth"].append(np_(o["depth_z"])[..., 0])
        res["K"].append(np_(o["intrinsics"]))
        res["pose"].append(np_(o["camera_poses"]))
        res["mask"].append(np_(o["mask"])[..., 0] > 0.5)
        res["conf"].append(np_(o["conf"]))
    return {k: np.stack(v) for k, v in res.items()}


def reconstruct(paths: list[Path], device: str, status: Status, model=None) -> dict:
    """MapAnything on the photos, with the model given (kept by the worker) or loaded for this once."""
    import torch

    own = model is None
    if own:
        status("model", "loading the 3D model")
        model = load_model(device)
    status("3d", f"working out the room in 3D from {len(paths)} photos (about a minute)")
    rec = infer(model, paths, device)
    if own:
        del model
        if device == "mps":
            torch.mps.empty_cache()
    return rec


def confident_points(rec: dict, keep: float = 0.75, most: int = 1_500_000, seed: int = 0) -> np.ndarray:
    """The scan's points that are masked in and among the most confident `keep` share."""
    m = rec["mask"]
    cut = np.quantile(rec["conf"][m], 1 - keep)
    sel = m & (rec["conf"] >= cut)
    pts = rec["pts"][sel]
    if len(pts) > most:
        pts = pts[np.random.default_rng(seed).choice(len(pts), most, replace=False)]
    return pts


def fuse_mesh(rec: dict, M: np.ndarray, layout: dict, triangles: int = 200_000, voxel: float = 0.025):
    """Depth fusion (TSDF) of every view in the room frame, cut to the room, trimmed to `triangles`."""
    import open3d as o3d

    s = float(np.cbrt(np.linalg.det(M[:3, :3])))
    A = M[:3, :3] / s
    lo, hi = np.array(layout["bounds"]["min"]), np.array(layout["bounds"]["max"])
    # a cube over the room (ScalableTSDFVolume returns nothing at all in Open3D 0.20 on Apple silicon)
    length = float(max(hi[0] - lo[0], hi[2] - lo[2], hi[1] + 0.4) + 0.6)
    vol = o3d.pipelines.integration.UniformTSDFVolume(
        length=length, resolution=int(np.ceil(length / voxel)), sdf_trunc=4 * voxel,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8, origin=[lo[0] - 0.3, -0.2, lo[2] - 0.3])
    n, h, w = rec["depth"].shape
    for i in range(n):
        pose = np.eye(4)
        pose[:3, :3] = A @ rec["pose"][i][:3, :3]
        pose[:3, 3] = M[:3, :3] @ rec["pose"][i][:3, 3] + M[:3, 3]
        depth = (rec["depth"][i] * s * rec["mask"][i]).astype(np.float32)
        color = (rec["rgb"][i] * 255).astype(np.uint8)
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(np.ascontiguousarray(color)), o3d.geometry.Image(np.ascontiguousarray(depth)),
            depth_scale=1.0, depth_trunc=6.0, convert_rgb_to_intensity=False)
        K = rec["K"][i]
        intr = o3d.camera.PinholeCameraIntrinsic(w, h, K[0, 0], K[1, 1], K[0, 2], K[1, 2])
        vol.integrate(rgbd, intr, np.linalg.inv(pose))
    mesh = vol.extract_triangle_mesh()
    box = o3d.geometry.AxisAlignedBoundingBox(lo - [0.3, 0.1, 0.3], hi + [0.3, 0.3, 0.3])
    mesh = mesh.crop(box)
    # drop small floating bits
    ids, counts, _ = mesh.cluster_connected_triangles()
    ids, counts = np.asarray(ids), np.asarray(counts)
    mesh.remove_triangles_by_mask(counts[ids] < 200)
    mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) > triangles:
        mesh = mesh.simplify_quadric_decimation(triangles)
    return np.asarray(mesh.vertices), np.asarray(mesh.triangles), np.asarray(mesh.vertex_colors)


def save_glb(path: Path, v: np.ndarray, f: np.ndarray, c: np.ndarray):
    import trimesh

    colors = np.c_[(np.clip(c, 0, 1) * 255).astype(np.uint8), np.full(len(c), 255, np.uint8)]
    trimesh.Trimesh(vertices=v, faces=f, vertex_colors=colors, process=False).export(path)


def run(folder: Path, most: int, device: str, reuse: bool = False, model=None) -> bool:
    """Build the room in folder. Returns whether it worked; status.json says how it went."""
    status = Status(folder)
    started = time.time()
    try:
        photos = sorted((folder / "images").glob("*.jp*g"))
        status("photos", f"{len(photos)} photos received")
        if len(photos) < 12:
            raise ValueError(f"only {len(photos)} photos: walk round the room again and take at least 20")
        pick = pick_photos(photos, most)
        cache = folder / "recon.npz"
        if reuse and cache.exists():
            rec = dict(np.load(cache))
        else:
            rec = reconstruct(pick, device, status, model)
            if reuse:
                np.savez(cache, **rec)

        status("room", "finding the floor, walls and worktops")
        pts = confident_points(rec)
        cams = rec["pose"][:, :3, 3]
        down = rec["pose"][:, :3, 1]  # OpenCV camera: image-down is +y
        layout, M = R.build_layout(pts, cams, down, photos=len(pick))

        status("mesh", "building the room you will see")
        v, f, c = fuse_mesh(rec, M, layout)
        # the floor you see: flat, and whole where the scan left holes, in the floor's own colour
        v = R.flatten_floor(v, layout["boxes"])
        on_floor = v[:, 1] == 0
        colour = np.median(c[on_floor], axis=0) if on_floor.any() else np.array([0.6, 0.6, 0.6])
        pv, pf, pc = R.floor_patch(layout, colour)
        v, f, c = np.r_[v, pv], np.r_[f, pf + len(v)], np.r_[c, pc]
        status("save", "saving")
        save_glb(folder / "scan.glb", v, f, c)
        layout["seconds"] = round(time.time() - started)
        layout["triangles"] = int(len(f))
        tmp = folder / "layout.tmp"
        tmp.write_text(json.dumps(layout, allow_nan=False, indent=1))
        os.replace(tmp, folder / "layout.json")
        status("done", "your room is ready", notes=layout["notes"])
        return True
    except Exception as e:  # noqa: BLE001 - every failure is reported to the page
        traceback.print_exc()
        msg = str(e) if isinstance(e, ValueError) else f"processing failed ({type(e).__name__}: {e})"
        status("failed", msg, percent=100)
        return False


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--max", type=int, default=48)
    ap.add_argument("--device", default="mps")
    ap.add_argument("--reuse", action="store_true", help="keep the 3D result in recon.npz and use it next time (for working on the steps after it)")
    a = ap.parse_args()
    os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")
    sys.exit(0 if run(a.folder, a.max, a.device, a.reuse) else 1)
