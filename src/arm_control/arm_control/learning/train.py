"""
Learning to push by neuroevolution (the cross-entropy method):

  1. the "brain" is a small neural network: 6 numbers in (where the block
     and goal are), 16 hidden neurons, 2 numbers out (which way to move the hand)
  2. make 128 brains: the current best guess plus random changes
  3. let each one try 16 pushes in the practice world, score them
  4. keep the 16 best; the next guess is their average, and the spread
     shrinks towards what worked
  5. repeat: after a few dozen generations it pushes the block onto the goal

    python3 -m arm_control.learning.train      # ~1 min: push_policy.json + docs/images/learning_curve.png
"""
import json
import math
import os
import time

import numpy as np

from arm_control.learning import push_env as E

HIDDEN = 16
SIZES = [(6, HIDDEN), (HIDDEN,), (HIDDEN, 2), (2,)]
N_PARAMS = sum(int(np.prod(s)) for s in SIZES)
POLICY_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "push_policy.json")


def unpack(theta):
    out, i = [], 0
    for s in SIZES:
        n = int(np.prod(s))
        out.append(theta[..., i:i + n].reshape(theta.shape[:-1] + s))
        i += n
    return out


def act(theta, obs):
    """theta: (P, N_PARAMS), obs: (P, B, 6) -> actions (P, B, 2) in -1..1."""
    W1, b1, W2, b2 = unpack(theta)
    h = np.tanh(np.einsum("pbi,pih->pbh", obs, W1) + b1[:, None, :])
    return np.tanh(np.einsum("pbh,pho->pbo", h, W2) + b2[:, None, :])


class VecPush:
    """Many practice worlds at once (P brains x B tries), same physics as push_env.PushEnv."""

    def __init__(self, P, B, rng, steps=120):
        self.P, self.B, self.steps, self.rng = P, B, steps, rng

    def reset(self, layouts):
        """layouts: B (block, goal, hand) triples, shared by every brain so they're scored fairly."""
        blk = np.array([l[0] for l in layouts]); goal = np.array([l[1] for l in layouts]); hand = np.array([l[2] for l in layouts])
        rep = lambda a: np.repeat(a[None], self.P, axis=0).astype(float)  # noqa: E731
        self.block, self.goal, self.hand = rep(blk), rep(goal), rep(hand)
        self.hand_v = np.zeros_like(self.hand); self.block_v = np.zeros_like(self.block)
        self.done = np.zeros((self.P, self.B), bool)
        return self.obs()

    def obs(self):
        return np.concatenate([(self.block - self.hand) * 10, (self.goal - self.block) * 10, self.hand_v / E.MAX_SPEED], axis=-1)

    def step(self, a):
        live = ~self.done[..., None]
        self.hand_v = np.where(live, np.clip(a, -1, 1) * E.MAX_SPEED, 0.0)
        lo, hi = np.array([E.AREA_X[0], E.AREA_Y[0]]), np.array([E.AREA_X[1], E.AREA_Y[1]])
        self.hand = np.clip(self.hand + self.hand_v * E.DT, lo, hi)
        d = self.block - self.hand
        nearest = np.clip(-d, -E.BLOCK_HALF, E.BLOCK_HALF)
        away = -d - nearest
        dist = np.linalg.norm(away, axis=-1, keepdims=True)
        inside = dist[..., 0] == 0
        n = np.where(dist > 0, -away / np.maximum(dist, 1e-9), 0.0)
        ax = np.argmax(np.abs(d), axis=-1)
        n_in = np.zeros_like(d)
        np.put_along_axis(n_in, ax[..., None], np.sign(np.take_along_axis(d, ax[..., None], -1)), -1)
        n = np.where(inside[..., None], n_in, n)
        overlap = np.where(inside, E.HAND_R, np.maximum(0.0, E.HAND_R - dist[..., 0]))[..., None] * live
        self.block = self.block + n * overlap
        self.block_v = self.block_v + n * overlap / E.DT * 0.5
        self.block = np.clip(self.block + self.block_v * E.DT, lo, hi)
        self.block_v *= E.FRICTION
        gd = np.linalg.norm(self.goal - self.block, axis=-1)
        reward = (-gd * 10 - 0.2 * np.maximum(0.0, np.linalg.norm(d, axis=-1) - 0.06) + np.where(gd < 0.015, 20.0, 0.0)) * ~self.done
        self.done |= gd < 0.015
        return self.obs(), reward


def layouts(rng, n):
    env = E.PushEnv(int(rng.integers(1 << 30)))
    out = []
    for _ in range(n):
        env.reset()
        out.append((env.block.copy(), env.goal.copy(), env.hand.copy()))
    return out


def evaluate(theta, lay, rng, steps=120):
    P = theta.shape[0]
    env = VecPush(P, len(lay), rng, steps)
    obs = env.reset(lay)
    total = np.zeros((P, len(lay)))
    for _ in range(steps):
        obs, r = env.step(act(theta, obs))
        total += r
    return total.mean(axis=1), env.done.mean(axis=1)


def train(generations=150, pop=128, elite=16, episodes=16, seed=0, log=print):
    rng = np.random.default_rng(seed)
    mean, std = np.zeros(N_PARAMS), np.full(N_PARAMS, 0.5)
    history = []
    t0 = time.time()
    for g in range(generations):
        theta = mean + std * rng.standard_normal((pop, N_PARAMS))
        theta[0] = mean  # keep the current best guess in the running
        score, succ = evaluate(theta, layouts(rng, episodes), rng)
        best = np.argsort(score)[::-1][:elite]
        mean, std = theta[best].mean(axis=0), theta[best].std(axis=0) + 0.02 * (1 - g / generations)
        test_score, test_succ = evaluate(mean[None], layouts(rng, 32), rng)
        history.append({"generation": g + 1, "score": round(float(test_score[0]), 2), "success": round(float(test_succ[0]), 3)})
        log(f"generation {g + 1:3d}: pushed onto the goal in {100 * test_succ[0]:4.0f}% of 32 new tries ({time.time() - t0:.0f} s)")
    return mean, history


def save(theta, history, path=POLICY_FILE):
    with open(path, "w") as f:
        json.dump({"sizes": SIZES, "theta": [round(float(v), 5) for v in theta], "history": history}, f)


def load(path=POLICY_FILE):
    with open(path) as f:
        return np.array(json.load(f)["theta"])


def policy(theta):
    """A plain function: obs (6,) -> action (2,), for running the learned brain one step at a time."""
    return lambda obs: act(theta[None], np.asarray(obs, float)[None, None])[0, 0]


def plot(history, path):
    """The learning curve (one series: success on new tries after each generation)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    g = [e["generation"] for e in history]
    s = [e["success"] * 100 for e in history]
    fig, ax = plt.subplots(figsize=(8, 4), dpi=150)
    ax.plot(g, s, color="#257de0", linewidth=2, solid_capstyle="round", solid_joinstyle="round")
    ax.plot(g[-1], s[-1], "o", color="#257de0", markersize=6, markeredgecolor="#ffffff", markeredgewidth=2)
    ax.annotate(f"{s[-1]:.0f}%", (g[-1], s[-1]), textcoords="offset points", xytext=(-6, 8), ha="right", color="#191919", fontsize=10)
    ax.axhline(18, color="#c2c2c2", linewidth=1)
    ax.annotate("hand-written rule: 18%", (g[-1], 18), textcoords="offset points", xytext=(0, 5), ha="right", color="#666666", fontsize=9)
    ax.set_ylim(0, 105); ax.set_xlim(1, g[-1] + 2)
    ax.set_xlabel("generation (128 brains tried, the best 16 kept)", color="#666666", fontsize=9)
    ax.set_ylabel("pushes onto the goal (%)", color="#666666", fontsize=9)
    ax.set_title("Learning to push: success on 32 new tries after each generation", color="#191919", fontsize=11, loc="left")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color("#c2c2c2")
    ax.tick_params(colors="#666666", labelsize=9)
    ax.grid(axis="y", color="#e7e7e7", linewidth=1); ax.set_axisbelow(True)
    fig.tight_layout(); fig.savefig(path)


if __name__ == "__main__":
    th, hist = train()
    save(th, hist)
    plot(hist, os.path.join(os.path.dirname(POLICY_FILE), "..", "..", "..", "..", "docs", "images", "learning_curve.png"))
    print(f"saved {POLICY_FILE}: success {100 * hist[-1]['success']:.0f}% on new tries")
