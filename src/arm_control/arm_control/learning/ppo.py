"""
Learning to push by reinforcement learning (PPO, proximal policy optimization).

Evolution (train.py) only looks at each try's final score. PPO learns from
every single step: after each move it asks "did that go better or worse than
I expected from here?" and nudges the brain towards the moves that went
better. That's why it needs far fewer practice pushes.

  - the actor: the very same small network as evolution's brain (6 -> 16 -> 2),
    so learned_push can run either; while learning it adds random wobble to
    its moves (exploration), and the wobble shrinks as it gets sure
  - the critic: a second network that guesses how well things will go from
    here; "better than expected" = what happened minus the critic's guess
  - "proximal": each update may only change the brain a little, which keeps
    learning stable

Trained with domain randomization (every try a slightly different world),
like train.py --random.

    python3 -m arm_control.learning.ppo     # ~2 min: push_policy_ppo.json
"""
import json
import os
import time

import numpy as np
import torch
from torch import nn

from arm_control.learning import train as T

POLICY_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "push_policy_ppo.json")
ENVS, STEPS = 64, 120          # 64 practice tries at once, 120 steps (12 s) each
GAMMA, LAM, CLIP = 0.98, 0.95, 0.2
EPOCHS, MINIBATCH, LR = 6, 1024, 1e-3


class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.l1, self.l2 = nn.Linear(6, T.HIDDEN), nn.Linear(T.HIDDEN, 2)
        self.log_std = nn.Parameter(torch.full((2,), -0.5))

    def forward(self, x):
        return torch.tanh(self.l2(torch.tanh(self.l1(x))))

    def theta(self) -> np.ndarray:
        """The weights in train.py's layout (W1 (6,H), b1, W2 (H,2), b2), so train.act runs them."""
        parts = [self.l1.weight.T, self.l1.bias, self.l2.weight.T, self.l2.bias]
        return np.concatenate([p.detach().numpy().ravel() for p in parts]).astype(float)


def critic():
    return nn.Sequential(nn.Linear(6, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, 1))


def train(iterations=250, seed=0, rand=True, log=print):
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    actor, value = Actor(), critic()
    opt = torch.optim.Adam(list(actor.parameters()) + list(value.parameters()), lr=LR)
    history, tries, t0 = [], 0, time.time()
    for it in range(iterations):
        # 1. practise: 64 pushes at once, wobbling the moves a little
        env = T.VecPush(1, ENVS, rng, STEPS, rand)
        o = env.reset(T.layouts(rng, ENVS))[0]
        obs, acts, logps, rews, alive, vals = [], [], [], [], [], []
        with torch.no_grad():
            for _ in range(STEPS):
                x = torch.as_tensor(o, dtype=torch.float32)
                dist = torch.distributions.Normal(actor(x), actor.log_std.exp())
                a = dist.sample()
                live = ~env.done[0]
                o2, r = env.step(a.numpy()[None])
                obs.append(x); acts.append(a); logps.append(dist.log_prob(a).sum(-1))
                vals.append(value(x)[:, 0]); rews.append(torch.as_tensor(r[0] * 0.1, dtype=torch.float32))
                alive.append(torch.as_tensor(live))
                o = o2[0]
            last_v = value(torch.as_tensor(o, dtype=torch.float32))[:, 0]
        tries += ENVS
        # 2. how much better than expected was each move? (GAE)
        adv = torch.zeros(STEPS, ENVS)
        gae, nxt = torch.zeros(ENVS), last_v
        for t in reversed(range(STEPS)):
            cont = alive[t + 1].float() if t + 1 < STEPS else (~torch.as_tensor(env.done[0])).float()
            delta = rews[t] + GAMMA * nxt * cont - vals[t]
            gae = delta + GAMMA * LAM * cont * gae
            adv[t], nxt = gae, vals[t]
        V = torch.stack(vals)
        ret = adv + V
        m = torch.stack(alive).reshape(-1)  # only the steps before the block arrived
        X, A, LP = torch.stack(obs).reshape(-1, 6)[m], torch.stack(acts).reshape(-1, 2)[m], torch.stack(logps).reshape(-1)[m]
        ADV, RET = adv.reshape(-1)[m], ret.reshape(-1)[m]
        ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
        # 3. nudge the brain towards the better moves, but only a little
        for _ in range(EPOCHS):
            for idx in torch.randperm(len(X)).split(MINIBATCH):
                d = torch.distributions.Normal(actor(X[idx]), actor.log_std.exp())
                ratio = (d.log_prob(A[idx]).sum(-1) - LP[idx]).exp()
                pl = -torch.min(ratio * ADV[idx], ratio.clamp(1 - CLIP, 1 + CLIP) * ADV[idx]).mean()
                vl = (value(X[idx])[:, 0] - RET[idx]).pow(2).mean()
                loss = pl + 0.5 * vl - 0.002 * d.entropy().sum(-1).mean()
                opt.zero_grad(); loss.backward()
                nn.utils.clip_grad_norm_(list(actor.parameters()) + list(value.parameters()), 0.5)
                opt.step()
        # 4. test without wobble on 64 new tries
        _, succ = T.evaluate(actor.theta()[None], T.layouts(rng, 64), rng, rand=rand)
        history.append({"iteration": it + 1, "tries": tries, "success": round(float(succ[0]), 3)})
        if (it + 1) % 10 == 0:
            log(f"iteration {it + 1:3d} ({tries:6d} practice pushes): onto the goal in {100 * succ[0]:4.0f}% of new tries ({time.time() - t0:.0f} s)")
    return actor.theta(), history


def save(theta, history, path=POLICY_FILE):
    with open(path, "w") as f:
        json.dump({"sizes": T.SIZES, "theta": [round(float(v), 5) for v in theta], "history": history, "method": "ppo"}, f)


if __name__ == "__main__":
    th, hist = train()
    save(th, hist)
    print(f"saved {POLICY_FILE}: success {100 * hist[-1]['success']:.0f}% on new tries")
