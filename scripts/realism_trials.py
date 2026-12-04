#!/usr/bin/env python3
"""
How much do real-world imperfections hurt, and how much does looking again
from close up help? Picks the red block N times in each setting and measures
how far from the block's true centre the fingers really closed.

    python3 scripts/realism_trials.py [N]       (Yoru Arm must be running)
"""
import json
import math
import statistics
import sys
import time
import urllib.request

APP = "http://localhost:8080"


def call(path, body=None):
    req = urllib.request.Request(APP + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=60).read())


def wait_task():
    time.sleep(1.0)
    while (call("/api/state").get("task") or {}).get("running"):
        time.sleep(0.5)
    return call("/api/state")


def trial():
    call("/api/reset_blocks", {})
    time.sleep(4)
    truth = next(o for o in call("/api/state")["objects"] if o["name"] == "red_block")
    call("/api/task", {"name": "trial", "steps": [{"do": "pick", "target": "red block", "grip": "touch"}]})
    st = wait_task()
    ok = bool(st.get("holding"))
    g = st["realism"]["last_grasp_true"]
    off = math.hypot(g[0] - truth["x"], g[1] - truth["y"]) * 1000 if g else float("nan")
    call("/api/task", {"name": "put down", "steps": [{"do": "put_back"}]} if ok else {"name": "open", "steps": [{"do": "open"}]})
    wait_task()
    return ok, off


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    results = {}
    for level, coping, calibrate in (("perfect", False, False), ("rough", False, False), ("rough", True, False),
                                     ("rough", True, True)):
        call("/api/realism", {"level": level, "coping": coping})
        if calibrate:  # hand-eye calibration first (once)
            call("/api/reset_blocks", {})
            time.sleep(4)
            call("/api/task", {"name": "calibrate", "steps": [{"do": "calibrate", "target": "red block"}]})
            wait_task()
            print("  camera correction:", call("/api/state")["realism"]["correction_mm"], "mm", flush=True)
        runs = [trial() for _ in range(n)]
        offs = [o for _, o in runs if not math.isnan(o)]
        key = f"{level}{' + close look' if coping else ''}{' + calibrated' if calibrate else ''}"
        results[key] = {"picked": sum(ok for ok, _ in runs), "of": n,
                        "offset_mm_mean": round(statistics.mean(offs), 1) if offs else None,
                        "offset_mm_max": round(max(offs), 1) if offs else None}
        print(f"{key:22s} picked {results[key]['picked']}/{n}   fingers off-centre by {results[key]['offset_mm_mean']} mm"
              f" on average (worst {results[key]['offset_mm_max']} mm)", flush=True)
    call("/api/realism", {"level": "perfect", "coping": True})
    print(json.dumps(results))


if __name__ == "__main__":
    main()
