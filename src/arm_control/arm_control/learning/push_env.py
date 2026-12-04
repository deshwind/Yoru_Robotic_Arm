"""
A fast, simple practice world for learning to push (top view, metres):

  the hand: a closed gripper, seen from above as a disc (radius 1.5 cm) that
            moves where the policy says, up to 10 cm/s
  the block: a 5 x 5 cm block that slides with friction when pushed
  the goal: a spot on the table; done when the block's centre is within 1.5 cm

Thousands of tries a second, instead of the real simulator's one every few
seconds: that's why robots usually learn in simple worlds first, then try
it in the real one (and discover what the simple world got wrong).

The policy sees 6 numbers, all relative and in centimetres-ish units:
  block - hand (2), goal - block (2), the hand's velocity (2)
and answers with a hand velocity (2), each between -1 and 1 (x 10 cm/s).
"""
import math
from typing import Tuple

import numpy as np

DT = 0.1  # s per step
HAND_R, BLOCK_HALF = 0.015, 0.025
MAX_SPEED = 0.10  # m/s
FRICTION = 0.55  # the block's speed is kept this much each step after a push (it slows down)
AREA_X, AREA_Y = (0.22, 0.46), (-0.20, 0.20)  # where things can be (in reach, on the table)


class PushEnv:
    def __init__(self, seed: int = 0, steps: int = 120):
        self.rng = np.random.default_rng(seed)
        self.max_steps = steps

    def reset(self, block=None, goal=None, hand=None) -> np.ndarray:
        r = self.rng
        self.block = np.array(block if block is not None else [r.uniform(0.28, 0.40), r.uniform(-0.10, 0.10)], float)
        while True:  # a goal 6-14 cm away from the block
            a, d = r.uniform(0, 2 * math.pi), r.uniform(0.06, 0.14)
            g = self.block + d * np.array([math.cos(a), math.sin(a)])
            if AREA_X[0] + 0.03 < g[0] < AREA_X[1] - 0.03 and AREA_Y[0] + 0.03 < g[1] < AREA_Y[1] - 0.03:
                break
        self.goal = np.array(goal if goal is not None else g, float)
        self.hand = np.array(hand if hand is not None else self.block + r.uniform(-0.10, 0.10, 2), float)
        if np.max(np.abs(self.hand - self.block)) < BLOCK_HALF + HAND_R:  # not starting inside the block
            self.hand = self.block + np.array([-(BLOCK_HALF + HAND_R + 0.03), 0.0])
        self.hand_v = np.zeros(2)
        self.block_v = np.zeros(2)
        self.t = 0
        return self.obs()

    def obs(self) -> np.ndarray:
        return np.concatenate([(self.block - self.hand) * 10, (self.goal - self.block) * 10, self.hand_v / MAX_SPEED])

    def step(self, action) -> Tuple[np.ndarray, float, bool]:
        a = np.clip(np.asarray(action, float), -1, 1)
        self.hand_v = a * MAX_SPEED
        self.hand = np.clip(self.hand + self.hand_v * DT, [AREA_X[0], AREA_Y[0]], [AREA_X[1], AREA_Y[1]])
        # contact: the hand (a disc) overlapping the block (a square) pushes it out of the way
        d = self.block - self.hand
        push_dir, overlap = _disc_square_overlap(d)
        if overlap > 0:
            self.block = self.block + push_dir * overlap
            self.block_v = self.block_v + push_dir * overlap / DT * 0.5
        self.block = np.clip(self.block + self.block_v * DT, [AREA_X[0], AREA_Y[0]], [AREA_X[1], AREA_Y[1]])
        self.block_v *= FRICTION
        self.t += 1
        dist = float(np.linalg.norm(self.goal - self.block))
        done = dist < 0.015 or self.t >= self.max_steps
        # reward: getting the block closer to the goal, a bonus for arriving, and a
        # small cost for wandering far from the block (so it learns to go and push it)
        reward = -dist * 10 - 0.2 * max(0.0, float(np.linalg.norm(d)) - 0.06) + (20.0 if dist < 0.015 else 0.0)
        return self.obs(), reward, done

    def success(self) -> bool:
        return float(np.linalg.norm(self.goal - self.block)) < 0.015


def _disc_square_overlap(d: np.ndarray):
    """Hand at the origin, block centre at d: direction to push the block, and by how much."""
    nearest = np.clip(-d, -BLOCK_HALF, BLOCK_HALF)  # the block's closest point to the hand (in block coords)
    away = -d - nearest
    dist = float(np.linalg.norm(away))
    if dist == 0.0:  # the hand's centre inside the block: push along the bigger offset
        axis = int(np.argmax(np.abs(d)))
        v = np.zeros(2)
        v[axis] = math.copysign(1.0, d[axis])
        return v, HAND_R
    return -away / dist, max(0.0, HAND_R - dist)
