"""
Make the simulation as messy as the real world, on purpose.

A simulator is perfect: the camera knows exactly where it is, depth has no
noise, joint angles are exact. Real robots are none of those. This module
adds the usual imperfections, so you can see what they do and how a robot
copes:

  depth noise         each depth pixel off by a few mm, some pixels missing
  camera calibration  the software thinks the camera sits a few mm and about
                      a degree away from where it really is
  joint calibration   every joint's zero mark is off by a fraction of a
                      degree: the hand ends up millimetres away from where
                      the maths says (the arm thinks it's right)
  finger sensors      noisy force readings

Coping (see skills.py): the camera rides on the hand, so a close look right
before gripping sees the object *relative to the fingers*, and the joint
errors cancel out ("eye-in-hand visual servoing").
"""

import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np


@dataclass(frozen=True)
class Level:
    name: str
    depth_noise_m: float  # standard deviation
    depth_dropout: float  # fraction of pixels missing
    camera_offset_m: Tuple[float, float, float]  # where the camera really is vs where the software thinks
    camera_tilt_deg: float
    joint_bias_deg: float  # each joint's zero mark is off by up to this
    flex_noise_n: float


LEVELS = {
    "perfect": Level("perfect", 0.0, 0.0, (0.0, 0.0, 0.0), 0.0, 0.0, 0.0),
    "realistic": Level("realistic", 0.0015, 0.005, (0.003, -0.002, 0.002), 0.8, 0.25, 0.05),
    "rough": Level("rough", 0.004, 0.02, (0.007, -0.005, 0.004), 2.0, 0.8, 0.15),
}


class Realism:
    def __init__(self, level: str = "perfect", seed: int = 1):
        self.rng = np.random.default_rng(seed)
        self.seed = seed
        self.set(level)

    def set(self, level: str):
        self.level = LEVELS[level]
        # fixed for the session, like a real robot's calibration (the same errors every time)
        r = np.random.default_rng(self.seed)
        self.joint_bias: List[float] = [math.radians(self.level.joint_bias_deg) * float(v)
                                        for v in r.uniform(-1, 1, 6)]
        t = self.level.camera_tilt_deg
        self._cam_err = _transform(self.level.camera_offset_m, math.radians(t), math.radians(-t * 0.6))

    @property
    def active(self) -> bool:
        return self.level.name != "perfect"

    def depth(self, depth: np.ndarray) -> np.ndarray:
        """What a real depth camera would give: noise, and a few pixels missing."""
        if not self.active:
            return depth
        d = depth + self.rng.normal(0.0, self.level.depth_noise_m, depth.shape).astype(np.float32)
        d[self.rng.random(depth.shape) < self.level.depth_dropout] = np.nan
        return d

    def camera_pose(self, T_true_belief: np.ndarray) -> np.ndarray:
        """
        The camera pose the software *believes* (from the arm's kinematics) ->
        where it really is: the mounting is a little off.
        """
        return T_true_belief @ self._cam_err if self.active else T_true_belief

    def summary(self) -> dict:
        lv = self.level
        return {"level": lv.name, "depth_noise_mm": lv.depth_noise_m * 1000, "depth_dropout_pct": lv.depth_dropout * 100,
                "camera_offset_mm": [v * 1000 for v in lv.camera_offset_m], "camera_tilt_deg": lv.camera_tilt_deg,
                "joint_bias_deg": [round(math.degrees(b), 2) for b in self.joint_bias], "flex_noise_n": lv.flex_noise_n}


def _transform(offset, tilt_x, tilt_y) -> np.ndarray:
    cx, sx, cy, sy = math.cos(tilt_x), math.sin(tilt_x), math.cos(tilt_y), math.sin(tilt_y)
    R = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, offset
    return T
