"""
web/kin.js (the browser's kinematics, used by the online demo and the
lessons) must agree with arm_control/kinematics.py. Needs Node.js; skipped
without it.
"""
import json
import os
import shutil
import subprocess

import numpy as np
import pytest

from arm_control.kinematics import LIMITS, forward_kinematics, home_joints, solve_pose, tool_pose

HERE = os.path.dirname(os.path.abspath(__file__))
KIN_JS = os.path.join(HERE, "..", "web", "kin.js")
NODE = shutil.which("node") or shutil.which("nodejs")


def run_js(script: str):
    src = open(KIN_JS).read()
    out = subprocess.run([NODE, "-e", src + "\n" + script], check=True, capture_output=True, text=True).stdout
    return json.loads(out)


@pytest.mark.skipif(NODE is None, reason="Node.js not installed")
def test_fk_matches_python():
    rng = np.random.default_rng(3)
    qs = [list(rng.uniform([lo for lo, _ in LIMITS], [hi for _, hi in LIMITS])) for _ in range(200)]
    js = run_js(f"console.log(JSON.stringify({json.dumps(qs)}.map((q) => Kin.fk(q))))")
    for q, F in zip(qs, js):
        assert np.allclose(np.array(F), forward_kinematics(q), atol=1e-9)
    tp = run_js(f"console.log(JSON.stringify(Kin.toolPose({json.dumps(home_joints())})))")
    assert np.allclose([tp[k] for k in ("x", "y", "z", "roll", "pitch", "yaw")], tool_pose(home_joints()), atol=1e-6)


@pytest.mark.skipif(NODE is None, reason="Node.js not installed")
def test_ik_agrees_with_python():
    rng = np.random.default_rng(5)
    targets = [[float(rng.uniform(0.22, 0.48)), float(rng.uniform(-0.25, 0.25)), float(rng.uniform(0.04, 0.25)),
                0.0, 0.0, float(rng.uniform(-1.5, 1.5))] for _ in range(50)]
    js = run_js(f"console.log(JSON.stringify({json.dumps(targets)}.map((t) => Kin.solve(...t))))")
    for t, r in zip(targets, js):
        assert r["ok"] == solve_pose(*t).success, t  # reachable in one <=> reachable in the other
        if r["ok"]:
            assert np.allclose(tool_pose(r["q"])[:3], t[:3], atol=1e-3)
