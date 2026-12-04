"""
What the arm has done, kept between runs (~/.config/yoru_arm/stats.json),
for the Stats page.

    stats = Stats()
    stats.record("picked", label="egg", force_n=1.95, slips=1)
    stats.record("pick_failed", label="can")
    stats.record("broken", label="glass")
    stats.record("task", name="Tidy up", ok=True, seconds=74.2)
    stats.summary(memory)   -> totals, picks per day, per object, recent tasks

Only the newest MAX_EVENTS events are kept.
"""

import json
import os
import threading
import time
from collections import defaultdict
from datetime import date, datetime, timedelta
from typing import Optional

STATS_FILE = os.path.expanduser("~/.config/yoru_arm/stats.json")
MAX_EVENTS = 5000
KINDS = ("picked", "pick_failed", "broken", "placed", "task", "estop", "handed_over")


class Stats:
    def __init__(self, path: Optional[str] = STATS_FILE):
        self.path = path
        self.lock = threading.Lock()
        self.events = []
        if path and os.path.exists(path):
            try:
                with open(path) as f:
                    self.events = [e for e in json.load(f).get("events", []) if e.get("kind") in KINDS]
            except (OSError, ValueError):
                self.events = []

    def record(self, kind: str, t: Optional[float] = None, **data):
        if kind not in KINDS:
            return
        e = {"kind": kind, "t": round(t if t is not None else time.time(), 1)}
        e.update({k: v for k, v in data.items() if v is not None})
        with self.lock:
            self.events.append(e)
            del self.events[:-MAX_EVENTS]
            self._save()

    def clear(self):
        with self.lock:
            self.events = []
            self._save()

    def _save(self):
        if not self.path:
            return
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"events": self.events}, f)
            os.replace(tmp, self.path)
        except OSError:
            pass  # stats are nice to have; never stop the arm over them

    def summary(self, memory: Optional[dict] = None, days: int = 14, today: Optional[date] = None) -> dict:
        """Everything the Stats page shows. memory: learned grips per object (skills.memory)."""
        with self.lock:
            events = list(self.events)
        memory = memory or {}
        today = today or date.today()
        day = lambda e: datetime.fromtimestamp(e["t"]).date()  # noqa: E731

        picks = [e for e in events if e["kind"] == "picked"]
        failed = [e for e in events if e["kind"] == "pick_failed"]
        broken = [e for e in events if e["kind"] == "broken"]
        tasks = [e for e in events if e["kind"] == "task"]
        tries = len(picks) + len(failed)

        per_day = []
        for i in range(days - 1, -1, -1):
            d = today - timedelta(days=i)
            per_day.append({
                "date": d.isoformat(),
                "picked": sum(1 for e in picks if day(e) == d),
                "failed": sum(1 for e in failed if day(e) == d),
            })

        objects = defaultdict(lambda: {"picks": 0, "failed": 0, "slips": 0, "broken": 0, "force_sum": 0.0})
        for e in picks:
            o = objects[e.get("label") or "unknown object"]
            o["picks"] += 1
            o["slips"] += int(e.get("slips", 0))
            o["force_sum"] += float(e.get("force_n", 0.0))
        for e in failed:
            objects[e.get("label") or "unknown object"]["failed"] += 1
        for e in broken:
            objects[e.get("label") or "unknown object"]["broken"] += 1
        rows = []
        for label, o in objects.items():
            m = memory.get(label, {})
            rows.append({
                "label": label, "picks": o["picks"], "failed": o["failed"], "slips": o["slips"],
                "broken": o["broken"],
                "avg_grip_n": round(o["force_sum"] / o["picks"], 2) if o["picks"] else None,
                "learned_grip_n": m.get("hold_force_n"),
                "weight_g": m.get("weight_g"), "weight_note": m.get("weight_note"),
            })
        rows.sort(key=lambda r: (-r["picks"], r["label"]))

        return {
            "totals": {
                "picks": len(picks),
                "failed": len(failed),
                "success_rate": round(len(picks) / tries, 3) if tries else None,
                "slips": sum(int(e.get("slips", 0)) for e in picks),
                "broken": len(broken),
                "tasks": sum(1 for e in tasks if e.get("ok")),
                "tasks_stopped": sum(1 for e in tasks if not e.get("ok")),
                "estops": sum(1 for e in events if e["kind"] == "estop"),
                "handovers": sum(1 for e in events if e["kind"] == "handed_over"),
                "since": events[0]["t"] if events else None,
            },
            "per_day": per_day,
            "objects": rows,
            "recent_tasks": [{"name": e.get("name"), "ok": bool(e.get("ok")), "seconds": e.get("seconds"),
                              "t": e["t"]} for e in tasks[-12:]][::-1],
        }
