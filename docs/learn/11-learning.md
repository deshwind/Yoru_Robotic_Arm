# 11. Learning by trial and error

Every skill so far was written by hand: "go behind the block, then push".
Robot learning flips that around: you say what *good* looks like (a score)
and let the robot find out how, by trying.

## The task

Push a block onto a goal spot with the closed hand. It sounds easy, but a
round fist pushing a square block makes it twist and slide off course, so you
have to keep correcting. A simple hand-written rule ("get behind it, push
towards the goal") gets it onto the goal only about 18 % of the time.

## Step 1: a practice world

Learning needs thousands of tries. Gazebo manages one push every few
seconds, so robots usually practise in a **simple, fast world** first:
`arm_control/learning/push_env.py` is a top-down 2D model (the hand is a disc,
the block a square that slides with friction when pushed). It runs thousands
of pushes a second.

## Step 2: a brain

The **policy** is a small neural network: 6 numbers in (where the block is
relative to the hand, where the goal is relative to the block, how the hand
is moving), 16 hidden neurons, 2 numbers out (which way to move the hand).
That's 146 adjustable numbers (*weights*). Random weights do random things.

## Step 3: a score

Each try earns points: the closer the block ends up to the goal, the better,
plus a bonus for getting there, and a small penalty for wandering away from
the block. This **reward** is the only thing that tells the robot what you
want.

## Step 4: evolution

`arm_control/learning/train.py` uses **neuroevolution** (the cross-entropy
method), the easiest learning method to explain:

1. Make 128 brains: the current best guess, plus random changes.
2. Let each one try 16 pushes; add up its score.
3. Keep the best 16. The new best guess is their average, and the random
   changes get smaller where they agree.
4. Repeat.

<!-- widget:learning -->

![Learning curve](../images/learning_curve.png)

Around generation 20 something clicks, and soon it gets the block onto the
goal in about 95 % of brand-new tries, far better than the hand-written rule.
Nobody told it *how*: only what counted as good.

## Step 5: try it in the real simulator

The `learned_push` skill runs the trained brain in Gazebo: about ten times a
second it gets the same six numbers (from the simulator's exact object
positions) and moves the hand where the brain says. Gazebo's physics isn't the
practice world's physics (the real fist isn't a disc, the block is 4 cm, not
5, friction behaves differently), so how well the brain carries over is
something to measure, not assume (`scripts/push_trials.py` does it). Any
difference is the famous **sim-to-real gap**.

Here is what we measured (5 pushes each, the same block and the same goals
7 to 11 cm away; "on the goal" means within 15 mm):

| | on the goal | average distance off |
|---|---|---|
| hand-written push | 2 of 5 | 28 mm |
| trained brain (95 % in its practice world) | **1 of 5** | 96 mm |

(An earlier run gave 0 of 5.) The brain that scored 95 % in practice failed
almost every time in Gazebo. Following one push step by step shows why:

1. It went behind the block and pushed it straight towards the goal, as it
   had learned. The block got to **22 mm** from the goal.
2. It didn't slow down. In the practice world a pushed block stops almost
   at once; in Gazebo the block slides on, and the fist keeps contact
   longer. So the block overshot the goal.
3. To go round and push the block back, the hand would have had to leave
   the practice area (x up to 46 cm), which it never did in training. It
   pushed sideways instead, and the block ended 22 cm away.

Nothing was broken: the brain only knows the world it practised in. That's
why closing the gap is a big part of real robot learning.

## Step 6: practise in many slightly different worlds

The fix used here is **domain randomization**. Instead of making the
practice world exactly like Gazebo (hard, and impossible for a real robot),
every practice push happens in a slightly different world (`RANDOM` in
`train.py`):

| what varies | range |
|---|---|
| how wide the fist is | 2 to 6 cm |
| the block's size | 3.6 to 5.4 cm |
| how long a pushed block keeps sliding | short to long |
| how much speed a push gives the block | 0.3 to 0.9 |
| how fast the hand really goes | 70 to 100 % of what it asked for |
| the hand being a step late with a new command | 0 to 40 % of steps |
| error in the positions it's told | up to 3 mm |

A brain that only works in one exact world can't score well any more, so
evolution finds one that copes with all of them. Gazebo is then just one
more world it has, in effect, already seen. The same pushes again:

| | on the goal | average distance off |
|---|---|---|
| hand-written push | 2 of 5 | 28 mm |
| evolution, one practice world | 1 of 5 | 96 mm |
| evolution, randomized worlds | **4 of 5** | 28 mm |
| PPO, randomized worlds (step 7) | **4 of 5** | 20 mm |

Five pushes each is a small test, so treat the exact numbers loosely. The
big jump, from 1 in 5 to 4 in 5, comes from the randomized practice, with
no change to Gazebo, the robot or the network.

## Step 7: reinforcement learning (PPO)

Evolution is simple, but wasteful: it only looks at each try's final score,
and throws away everything that happened during the try. **Reinforcement
learning** learns from every step. `ppo.py` uses PPO (proximal policy
optimization), the method behind many robot-learning results:

- the **actor** is the same small network as evolution's brain, so
  `learned_push` can run either. While practising it adds a little random
  wobble to its moves (exploration), and the wobble shrinks as it gets sure.
- the **critic** is a second network that guesses how well things will go
  from here. After each move: did it go *better or worse than the critic
  expected*? Moves that went better are made more likely.
- "**proximal**": each update may change the brain only a little, which
  keeps learning stable. (With too big a learning rate, 0.003 instead of
  0.001, it never learned at all: that's tuning, the unglamorous half of RL.)

![PPO reaches 80 % after about 7,000 practice pushes, evolution after about 68,000](../images/ppo_vs_evolution.png)

Both end up around 90 % in the randomized practice worlds, but PPO gets to
80 % with about **10 times fewer practice pushes**. In a fast practice world
that hardly matters (both take a couple of minutes). On a real robot, where
every push takes seconds and someone has to reset the block, it decides
whether learning is possible at all.

## Try it

```bash
cd ~/robotic_arm/src/arm_control
python3 -m arm_control.learning.train            # evolution, one world (~1 minute) + the learning curve
python3 -m arm_control.learning.train --random   # evolution, randomized worlds (~1 minute)
python3 -m arm_control.learning.ppo              # PPO, randomized worlds (~4 minutes)
```

Then, with Yoru Arm running, compare them all with the hand-written push in
Gazebo (or name just some: `push,ppo`):

```bash
python3 scripts/push_trials.py 5
```

A task step `{"do": "learned_push", "brain": "ppo", "target": "red block", "x": 0.4, "y": 0}`
picks the brain: `ppo` (the default), `evolution_random` or `evolution`.

- Change the reward in `push_env.py` (say, drop the bonus for arriving) and
  train again. What happens? Reward design is half the work in robot learning.
- Make `HIDDEN = 4` in `train.py`: can a tiny brain still learn it?
- Narrow the ranges in `RANDOM` one at a time: which variation matters most
  for Gazebo?

## Going further

- **More RL**: SAC and other methods reuse old experience and need even
  fewer tries. Libraries such as Stable-Baselines3 make them a few lines.
- **Imitation learning**: instead of a score, show the robot what to do
  (teleoperate it a few dozen times) and train a network to copy you. That's
  how many of today's household-robot demos are made.
