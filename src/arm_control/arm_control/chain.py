"""
Kinematics for any arm, read from its URDF: the same maths as kinematics.py
(transforms down the chain, damped least squares), but for whatever robot
the URDF describes. Used for the SO-101 twin, which has only 5 arm joints.

    chain = Chain(urdf_xml, base="base_link", tip="gripper_frame_link")
    T = chain.fk(q)                                     # 4x4 tip pose
    q, ok, err = chain.ik([x, y, z], point=[0, 0, -1])  # reach (x, y, z), approach pointing down

With 5 joints the hand can't take any pose: it can reach a point AND point
its fingers a given way (5 numbers), but the twist then follows from those.
That's why ik() takes a position and an optional pointing direction.
"""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np


W_DIR = 0.1  # pointing errors (unitless, up to 2) count like 10 cm of position error, not 2 m


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(a, t):
    a = np.asarray(a, float) / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


@dataclass
class Joint:
    name: str
    kind: str  # revolute / continuous / prismatic / fixed
    origin: np.ndarray  # 4x4 from the parent link
    axis: np.ndarray
    lower: float
    upper: float


class Chain:
    def __init__(self, urdf_xml: str, base: str, tip: str):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        for j in root.findall("joint"):  # (not the <joint> inside <transmission>)
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            ax = j.find("axis")
            lim = j.find("limit")
            by_child[j.find("child").get("link")] = (j.find("parent").get("link"), Joint(
                j.get("name"), j.get("type"), T,
                np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]),
                float(lim.get("lower", -math.pi)) if lim is not None else -math.pi,
                float(lim.get("upper", math.pi)) if lim is not None else math.pi))
        chain, link = [], tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"no joint chain from {base} to {tip}")
            link, j = by_child[link]
            chain.append(j)
        self.joints: List[Joint] = chain[::-1]
        self.moving = [j for j in self.joints if j.kind != "fixed"]
        self.names = [j.name for j in self.moving]
        self.limits = [(j.lower, j.upper) for j in self.moving]

    def frames(self, q: Sequence[float]):
        """(tip pose, [(position, world axis) of each moving joint])."""
        T, axes, k = np.eye(4), [], 0
        for j in self.joints:
            T = T @ j.origin
            if j.kind != "fixed":
                axes.append((T[:3, 3].copy(), T[:3, :3] @ j.axis))
                M = np.eye(4)
                M[:3, :3] = _axis_angle(j.axis, q[k])
                T = T @ M
                k += 1
        return T, axes

    def fk(self, q) -> np.ndarray:
        return self.frames(q)[0]

    def clamp(self, q):
        return [min(max(v, lo), hi) for v, (lo, hi) in zip(q, self.limits)]

    def ik(self, pos, point=None, axis=(0, 0, 1), seed=None, iters=200, tol=1e-4) -> Tuple[List[float], bool, float]:
        """
        Joint angles putting the tip at pos (and, if given, the tip's `axis`
        pointing along `point`). Returns (q, ok, position error in metres).
        """
        pos = np.asarray(pos, float)
        want = None if point is None else np.asarray(point, float) / np.linalg.norm(point)
        seeds = [list(seed)] if seed is not None else []
        rng = np.random.default_rng(3)
        seeds += [[0.0] * len(self.moving)] + [list(rng.uniform(*zip(*self.limits))) for _ in range(20)]
        best = None
        for s in seeds:
            q = np.array(self.clamp(s))
            for _ in range(iters):
                T, axes = self.frames(q)
                ep = pos - T[:3, 3]
                err = [ep]
                if want is not None:  # how the pointing direction must change (its derivative is in J below)
                    err.append(W_DIR * (want - T[:3, :3] @ np.asarray(axis, float)))
                e = np.concatenate(err)
                if np.linalg.norm(ep) < tol and (want is None or np.linalg.norm(e[3:]) < 2e-3 * W_DIR):
                    break
                J = np.zeros((len(e), len(self.moving)))
                for k, (p, w) in enumerate(axes):
                    J[:3, k] = np.cross(w, T[:3, 3] - p)
                    if want is not None:
                        J[3:, k] = W_DIR * np.cross(w, T[:3, :3] @ np.asarray(axis, float))
                dq = J.T @ np.linalg.solve(J @ J.T + 0.03 ** 2 * np.eye(len(e)), e)
                big = np.max(np.abs(dq))
                if big > 0.3:
                    dq *= 0.3 / big
                q = np.array(self.clamp(q + dq))
            T = self.fk(q)
            pe = float(np.linalg.norm(pos - T[:3, 3]))
            de = 0.0 if want is None else float(np.linalg.norm(np.cross(T[:3, :3] @ np.asarray(axis, float), want)))
            if best is None or pe + 0.05 * de < best[1] + 0.05 * best[2]:
                best = (list(map(float, q)), pe, de)
            if pe < 1e-3 and de < 1e-2:
                break
        q, pe, de = best
        return q, pe < 1e-3 and de < 1e-2, pe
