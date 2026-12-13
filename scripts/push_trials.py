#!/usr/bin/env python3
"""
The trained brain vs the hand-written push, in the real simulator (Gazebo):
same block, same goals. The brain learned in a simple practice world; this
shows how much of it carries over (the "sim-to-real gap", here sim-to-sim).

    python3 scripts/push_trials.py [N] [push,evolution,evolution_random,ppo]   (Yoru Arm must be running)
"""
import json
import math
import random
import sys
import time
import urllib.request

APP = "http://localhost:8080"
START = (0.33, -0.05)


def call(path, body=None):
    req = urllib.request.Request(APP + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(req, timeout=120).read())


def wait_task():
    time.sleep(1.0)
    while (call("/api/state").get("task") or {}).get("running"):
        time.sleep(0.5)


def red_block():
    return next(o for o in call("/api/state")["objects"] if o["name"] == "red_block")


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    rng = random.Random(4)
    goals = []
    for _ in range(n):
        a, d = rng.uniform(-math.pi, math.pi), rng.uniform(0.07, 0.11)
        goals.append((START[0] + d * math.cos(a), START[1] + d * math.sin(a)))
    call("/api/reset_blocks", {})
    time.sleep(4)
    for name in ("egg", "glass", "sponge", "can", "green_block", "blue_block"):  # a clear table
        call("/api/scene/remove", {"name": name})
    summary = {}
    methods = sys.argv[2].split(",") if len(sys.argv) > 2 else ["push", "evolution", "evolution_random", "ppo"]
    for method in methods:
        errs = []
        for gx, gy in goals:
            call("/api/scene/place", {"name": "red_block", "x": START[0], "y": START[1]})
            time.sleep(1.5)
            step = {"do": "push"} if method == "push" else {"do": "learned_push", "brain": method}
            call("/api/task", {"name": method, "steps": [dict(step, target="red block", x=gx, y=gy)]})
            wait_task()
            b = red_block()
            errs.append(math.hypot(b["x"] - gx, b["y"] - gy) * 1000)
        ok = sum(e < 15 for e in errs)
        summary[method] = {"on_goal": ok, "of": n, "mean_mm": round(sum(errs) / n, 1), "errors_mm": [round(e) for e in errs]}
        print(f"{method:17s} on the goal (within 15 mm) {ok}/{n}, average {summary[method]['mean_mm']} mm off: {summary[method]['errors_mm']}", flush=True)
    call("/api/reset_blocks", {})
    print(json.dumps(summary))


if __name__ == "__main__":
    main()
