"""Stats store and summary (arm_control/stats.py)."""
import json
from datetime import date, datetime, time as dtime

from arm_control.stats import Stats


def at(d, hour=12):
    return datetime.combine(d, dtime(hour)).timestamp()


def test_summary_counts_and_days(tmp_path):
    s = Stats(str(tmp_path / "stats.json"))
    today = date(2026, 12, 4)
    yesterday = date(2026, 12, 3)
    s.record("picked", t=at(yesterday), label="egg", force_n=1.95, slips=1)
    s.record("picked", t=at(today), label="egg", force_n=2.25, slips=0)
    s.record("picked", t=at(today), label="soda can", force_n=2.93, slips=2)
    s.record("pick_failed", t=at(today), label="soda can")
    s.record("broken", t=at(today), label="egg")
    s.record("task", t=at(today), name="Tidy up", ok=True, seconds=80.0)
    s.record("task", t=at(today), name="Sort", ok=False, seconds=12.0)
    s.record("looked", t=at(today))  # not a stats event: ignored

    out = s.summary({"egg": {"hold_force_n": 1.95, "weight_g": 60, "weight_note": "about"}}, days=7, today=today)
    t = out["totals"]
    assert (t["picks"], t["failed"], t["slips"], t["broken"], t["tasks"], t["tasks_stopped"]) == (3, 1, 3, 1, 1, 1)
    assert t["success_rate"] == 0.75
    assert len(out["per_day"]) == 7 and out["per_day"][-1]["date"] == "2026-12-04"
    assert out["per_day"][-1] == {"date": "2026-12-04", "picked": 2, "failed": 1}
    assert out["per_day"][-2]["picked"] == 1
    egg = next(r for r in out["objects"] if r["label"] == "egg")
    assert egg["picks"] == 2 and egg["broken"] == 1 and egg["avg_grip_n"] == 2.1
    assert egg["learned_grip_n"] == 1.95 and egg["weight_g"] == 60
    assert out["recent_tasks"][0]["name"] == "Sort"  # newest first


def test_kept_between_runs(tmp_path):
    path = str(tmp_path / "stats.json")
    Stats(path).record("picked", label="egg", force_n=2.0)
    again = Stats(path)
    assert again.summary()["totals"]["picks"] == 1
    again.clear()
    assert json.load(open(path)) == {"events": []}


def test_empty():
    out = Stats(None).summary()
    assert out["totals"]["picks"] == 0 and out["totals"]["success_rate"] is None
    assert all(d["picked"] == 0 for d in out["per_day"])
