"""The room scanner's worker: holds the 3D model and does what the server asks, one thing at a time.

    python worker.py [--device mps]

Loading the model takes most of a minute, so it is loaded once, when the room scanner starts. The
server sends JSON lines on stdin:
    {"map": "<room folder>"}   map that scan while it is filmed (preview.json), until told otherwise
    {"map": null}              stop mapping
    {"build": "<room folder>"} build the room (stops mapping first), then reply {"built": ..., "ok": ...}
and gets {"ready": true} once the model is loaded. Each job's own output goes to the room folder
(preview.log, run.log). The worker exits when stdin closes.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import queue
import sys
import threading
import traceback
from pathlib import Path


def serve(commands: "queue.Queue", out, load, build, map_once, due, poll: float = 0.5) -> None:
    """The command loop. commands: lines (None = the end); out(line) sends a line to the server;
    load() -> model; build(model, folder) -> ok; map_once(model, folder, last) -> new last;
    due(folder, last) -> whether a new map is worth making."""
    model = load()
    out(json.dumps({"ready": True}))
    mapping, last = None, 0
    while True:
        try:
            line = commands.get(timeout=poll) if mapping else commands.get()
        except queue.Empty:
            line = ""
        if line is None:
            return
        if line:
            try:
                cmd = json.loads(line)
            except ValueError:
                continue
            if not isinstance(cmd, dict):
                continue
            if "map" in cmd:
                mapping, last = cmd["map"], 0
            if cmd.get("build"):
                mapping = None
                folder = cmd["build"]
                try:
                    ok = bool(build(model, folder))
                except Exception:  # noqa: BLE001 - a broken build fails its room, not the worker
                    traceback.print_exc()
                    ok = False
                out(json.dumps({"built": folder, "ok": ok}))
            continue
        if mapping and due(mapping, last):
            try:
                last = map_once(model, mapping, last)
            except Exception:  # noqa: BLE001 - a bad map is skipped
                traceback.print_exc()
                last = last + 1


@contextlib.contextmanager
def logging_to(path: Path):
    """Send this job's printing (and warnings, tracebacks) to a file in the room folder."""
    with open(path, "a", buffering=1) as f, contextlib.redirect_stdout(f), contextlib.redirect_stderr(f):
        yield


def main(device: str) -> None:
    import numpy as np  # noqa: F401
    import preview as P
    import run as RUN

    proto = sys.stdout
    lines: queue.Queue = queue.Queue()

    def read():
        for line in sys.stdin:
            lines.put(line.strip())
        lines.put(None)

    threading.Thread(target=read, daemon=True).start()

    def out(s):
        proto.write(s + "\n")
        proto.flush()

    def load():
        print("loading the 3D model", file=sys.stderr, flush=True)
        m = RUN.load_model(device)
        print("3D model loaded", file=sys.stderr, flush=True)
        return m

    def build(model, folder):
        folder = Path(folder)
        with logging_to(folder / "run.log"):
            ok = RUN.run(folder, most=48, device=device, model=model)
        _free(device)
        return ok

    def photos(folder):
        return len(list((Path(folder) / "images").glob("*.jp*g")))

    def map_once(model, folder, last):
        folder = Path(folder)
        with logging_to(folder / "preview.log"):
            return P.map_once(model, folder, device)

    serve(lines, out, load, build, map_once, lambda folder, last: P.due(photos(folder), last))


def _free(device: str) -> None:
    if device == "mps":
        import torch

        torch.mps.empty_cache()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="mps")
    os.environ.setdefault("PYTORCH_ENABLE_MPS_FALLBACK", "1")
    main(ap.parse_args().device)
