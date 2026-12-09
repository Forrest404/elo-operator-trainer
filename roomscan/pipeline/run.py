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

        status("mesh", "painting the room from your photos")
        import texture as TX

        glb = TX.textured_room(pick, rec, M, layout)
        status("save", "saving")
        tmp = folder / "scan.tmp"
        tmp.write_bytes(glb)
        os.replace(tmp, folder / "scan.glb")
        layout["seconds"] = round(time.time() - started)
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
