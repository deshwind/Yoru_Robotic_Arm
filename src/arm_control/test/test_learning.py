"""The practice world, the saved brains, and PPO's weights fitting evolution's network."""
import numpy as np
import pytest

from arm_control.learning import train as T


def test_saved_brains_push_in_the_practice_world():
    rng = np.random.default_rng(7)
    lay = T.layouts(rng, 128)
    for name, path in T.BRAINS.items():
        _, succ = T.evaluate(T.load(path)[None], lay, np.random.default_rng(1))
        assert succ[0] > 0.85, name


def test_randomized_worlds_differ_and_are_shared_by_every_brain():
    env = T.VecPush(3, 16, np.random.default_rng(0), rand=True)
    env.reset(T.layouts(np.random.default_rng(1), 16))
    for k, (lo, hi) in T.RANDOM.items():
        w = env.w[k]
        assert w.shape == (1, 16, 1)
        assert lo <= w.min() and w.max() <= hi
    assert np.ptp(env.w["friction"]) > 0


def test_plain_world_matches_the_single_env():
    """VecPush without randomization is the same physics as push_env.PushEnv."""
    from arm_control.learning import push_env as E

    env1 = E.PushEnv(3)
    o1 = env1.reset()
    vec = T.VecPush(1, 1, np.random.default_rng(0))
    ov = vec.reset([(env1.block.copy(), env1.goal.copy(), env1.hand.copy())])
    rng = np.random.default_rng(2)
    for _ in range(40):
        a = rng.uniform(-1, 1, 2)
        o1, _, done = env1.step(a)
        ov, _ = vec.step(a[None, None])
        if done:
            break
        assert np.allclose(o1, ov[0, 0], atol=1e-9)


def test_ppo_actor_uses_the_same_network_as_evolution():
    torch = pytest.importorskip("torch")
    from arm_control.learning import ppo

    actor = ppo.Actor()
    obs = np.random.default_rng(0).uniform(-1, 1, (5, 6))
    with torch.no_grad():
        want = actor(torch.as_tensor(obs, dtype=torch.float32)).numpy()
    got = T.act(actor.theta()[None], obs[None])[0]
    assert np.allclose(want, got, atol=1e-5)
    assert actor.theta().size == T.N_PARAMS
