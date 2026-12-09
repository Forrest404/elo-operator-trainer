"""Tests for worker.py: one process holds the model, maps scans and builds rooms on command."""
import json
import queue
import threading
import time

import worker as W


def run_worker(commands, *, map_result=False, build_ok=True, photos=lambda folder: 8, rest=0.0, rest_done=0.0):
    """Runs serve() with fakes. commands: lines, or (delay s, line) to send that long after the start;
    None ends it. Returns the replies and the calls made (map/build, folder, time)."""
    q = queue.Queue()
    out, calls = [], []
    t0 = time.monotonic()

    def build(model, folder):
        calls.append(("build", folder, time.monotonic() - t0))
        if build_ok == "raise":
            raise RuntimeError("boom")
        return build_ok

    def map_once(model, folder):
        calls.append(("map", folder, time.monotonic() - t0))
        if map_result == "raise":
            raise RuntimeError("no floor found")
        return map_result

    def feed():
        for c in commands:
            delay, line = c if isinstance(c, tuple) else (0, c)
            time.sleep(max(0.0, t0 + delay - time.monotonic()))
            q.put(line)

    threading.Thread(target=feed, daemon=True).start()
    t = threading.Thread(target=W.serve, args=(q, out.append, lambda: "model", build, map_once, photos),
                         kwargs={"poll": 0.01, "rest": rest, "rest_done": rest_done})
    t.start()
    t.join(10)
    assert not t.is_alive()
    return [json.loads(o) for o in out], [(k, f) for k, f, _ in calls], calls


def test_says_ready_maps_on_command_and_stops_mapping_to_build():
    msgs, calls, _ = run_worker([json.dumps({"map": "/r/a"}), (0.2, json.dumps({"build": "/r/a"})), (0.4, None)])
    assert msgs[0] == {"ready": True}
    assert msgs[-1] == {"built": "/r/a", "ok": True}
    assert calls[0] == ("map", "/r/a") and calls[-1] == ("build", "/r/a")


def test_a_failed_or_broken_build_is_reported_and_the_worker_carries_on():
    msgs, _, _ = run_worker([json.dumps({"build": "/r/a"}), json.dumps({"build": "/r/b"}), None], build_ok="raise")
    assert msgs[1:] == [{"built": "/r/a", "ok": False}, {"built": "/r/b", "ok": False}]


def test_map_null_stops_mapping_and_junk_lines_are_ignored():
    n = iter(range(8, 10_000, 6))
    msgs, calls, _ = run_worker(["not json", json.dumps({"map": "/r/a"}), (0.2, json.dumps({"map": None})), (0.4, None)],
                                photos=lambda f: next(n))
    assert calls and all(c == ("map", "/r/a") for c in calls)
    assert msgs == [{"ready": True}]


def test_a_new_map_waits_for_six_new_photos():
    msgs, calls, _ = run_worker([json.dumps({"map": "/r/a"}), (0.3, None)], photos=lambda f: 13)
    assert calls == [("map", "/r/a")]


def test_a_failed_map_is_not_tried_again_until_more_photos_come():
    _, calls, _ = run_worker([json.dumps({"map": "/r/a"}), (0.3, None)], map_result="raise", photos=lambda f: 8)
    assert calls == [("map", "/r/a")]


def test_maps_rest_between_them_so_a_finish_is_not_always_kept_waiting():
    n = iter(range(8, 10_000, 6))
    _, _, calls = run_worker([json.dumps({"map": "/r/a"}), (0.75, None)], photos=lambda f: next(n), rest=0.2)
    times = [t for k, _, t in calls]
    assert 3 <= len(times) <= 4
    assert all(b - a >= 0.19 for a, b in zip(times, times[1:]))


def test_after_a_map_that_looks_complete_the_worker_stays_free_for_finish():
    n = iter(range(8, 10_000, 6))
    _, calls, timed = run_worker([json.dumps({"map": "/r/a"}), (0.3, json.dumps({"build": "/r/a"})), (0.4, None)],
                                 map_result=True, photos=lambda f: next(n), rest=0.0, rest_done=5.0)
    assert calls == [("map", "/r/a"), ("build", "/r/a")]
    assert timed[1][2] < 0.35  # the build started as soon as it was asked for
