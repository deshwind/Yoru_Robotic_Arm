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
| trained brain (95 % in its practice world) | **0 of 5** | 100 mm |

The brain that scored 95 % in practice failed every time in Gazebo.
Following one push step by step shows why:

1. It went behind the block and pushed it straight towards the goal, as it
   had learned. The block got to **22 mm** from the goal.
2. It didn't slow down. In the practice world a pushed block stops almost
   at once; in Gazebo the block slides on, and the fist keeps contact
   longer. So the block overshot the goal.
3. To go round and push the block back, the hand would have had to leave
   the practice area (x up to 46 cm), which it never did in training. It
   pushed sideways instead, and the block ended 22 cm away.

Nothing was broken: the brain only knows the world it practised in. That's
why closing the gap is a big part of real robot learning. You can make the
practice world more realistic, add random variations (friction, hand size,
delays) so the brain copes with anything ("domain randomization"), or keep
learning on the real robot.

## Try it

```bash
cd ~/robotic_arm/src/arm_control
python3 -m arm_control.learning.train      # ~1 minute: a new brain + the learning curve
```

Then, with Yoru Arm running, compare it with the hand-written push in Gazebo:

```bash
python3 scripts/push_trials.py 5
```

- Change the reward in `push_env.py` (say, drop the bonus for arriving) and
  train again. What happens? Reward design is half the work in robot learning.
- Make `HIDDEN = 4` in `train.py`: can a tiny brain still learn it?

## Going further

- **Reinforcement learning** (PPO, SAC…) learns the same kind of brain more
  efficiently, from every step rather than whole tries. Libraries such as
  Stable-Baselines3 make it a few lines.
- **Imitation learning**: instead of a score, show the robot what to do
  (teleoperate it a few dozen times) and train a network to copy you. That's
  how many of today's household-robot demos are made.
