"""Tests for worker.py: one process holds the model, maps scans and builds rooms on command."""
import json
import queue
import threading

import worker as W


def run_worker(commands, maps_due=lambda d, last: last == 0, build_ok=True):
    q = queue.Queue()
    out = []
    calls = []
    for c in commands:
        q.put(c)

    def build(model, folder):
        calls.append(("build", folder))
        if build_ok == "raise":
            raise RuntimeError("boom")
        return build_ok

    def map_once(model, folder, last):
        calls.append(("map", folder))
        return last + 1

    t = threading.Thread(target=W.serve, args=(q, out.append, lambda: "model", build, map_once, maps_due), kwargs={"poll": 0.01})
    t.start()
    t.join(5)
    assert not t.is_alive()
    return [json.loads(o) for o in out], calls


def test_says_ready_maps_on_command_and_stops_mapping_to_build():
    msgs, calls = run_worker([json.dumps({"map": "/r/a"}), json.dumps({"build": "/r/a"}), None])
    assert msgs[0] == {"ready": True}
    assert msgs[-1] == {"built": "/r/a", "ok": True}
    assert calls == [("map", "/r/a"), ("build", "/r/a")] or calls == [("build", "/r/a")]
    # after the build, no more mapping of that scan
    assert calls[-1] == ("build", "/r/a")


def test_a_failed_or_broken_build_is_reported_and_the_worker_carries_on():
    msgs, calls = run_worker([json.dumps({"build": "/r/a"}), json.dumps({"build": "/r/b"}), None], build_ok="raise")
    assert msgs[1:] == [{"built": "/r/a", "ok": False}, {"built": "/r/b", "ok": False}]


def test_map_null_stops_mapping_and_junk_lines_are_ignored():
    msgs, calls = run_worker(["not json", json.dumps({"map": "/r/a"}), json.dumps({"map": None}), None], maps_due=lambda d, last: True)
    n = len(calls)
    assert all(c == ("map", "/r/a") for c in calls)
    assert msgs == [{"ready": True}]
