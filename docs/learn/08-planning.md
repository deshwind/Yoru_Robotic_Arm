# 8. Not crashing: collision checking and path planning

Going from pose A to pose B "straight" in joint space (every joint turning
at once) moves the hand along a curve, and the elbow and wrist sweep through
space on the way. If a glass is in that space, it gets knocked over. So
before every move, Yoru Arm checks, and if needed **plans a way round**.

## Step 1: a simple model of the arm

Checking the real 3D meshes would be slow. Instead the arm is a chain of
**capsules** (a line segment with a radius, like a sausage), placed with
forward kinematics (chapter 3):

```
shoulder drum ─ upper arm ─ elbow drum ─ forearm ─ wrist drums ─ gripper body
                                                         └ camera, fingers, held object
```

The fingers move with the gripper's opening, and whatever the hand holds
hangs below it (as tall as it is). The world is the **table top** (a plane),
the **tray**, the robot's own **base**, and every object on the table (a box
around it).

A configuration q is **in collision** if any capsule comes closer than its
radius + 12 mm to a box, or dips below the table. One check takes about
0.4 ms (`planning.py` → `Planner.in_collision()`).

## Step 2: check the whole move

`segment_free(qa, qb)` checks points along the move every 0.04 rad (about
2°). If they're all clear, the arm just goes. That's most moves.

## Step 3: if it's blocked, search for a way round (RRT-Connect)

**RRT-Connect** (Rapidly-exploring Random Trees) grows two trees of
collision-free poses, one from the start and one from the goal:

1. Pick a random pose (six random joint angles).
2. Find the closest pose in one tree and take a small step (0.25 rad)
   towards the random one. If that step is clear, add it to the tree.
3. Then try to grow the *other* tree straight towards the new pose, step by
   step, until it's blocked or the two trees touch.
4. Repeat, swapping trees, until they meet (or 2 seconds pass).

The path through the two trees is valid but zig-zaggy, so it's
**shortcut**: pick two waypoints at random, and if the direct move between
them is clear, drop everything in between. Do that 60 times.

Random search sounds sloppy, but in 6 dimensions it's far better than trying
every combination (a grid of only 20 steps per joint would be 64 million
poses).

<!-- widget:rrt -->

## Step 4: use it everywhere

- **Joint moves** (Home, Look): straight if clear, planned if not, refused if
  there's no way ("no safe way there: it would hit the can").
- **Straight-line moves** (down onto an object, up from it): each step is
  checked, except against the object being picked or put down on. Touching
  that one is the point.
- **Picking**: the camera sits on one side of the hand. If it would scrape a
  neighbour, the arm turns its hand 90° or 180° and grips the same object
  from the other side.
- **Teleop** (sliders, game controller): refuses poses where the arm or hand
  would hit something (the fingers may still go round an object).

## Try it

```python
from arm_control.planning import Planner, Obstacle, path_length
from arm_control.kinematics import solve_pose

p = Planner()
qa = solve_pose(0.35, -0.20, 0.08).joints        # hand low on the right
qb = solve_pose(0.35, 0.20, 0.08).joints         # hand low on the left
p.set_world([Obstacle("wall", (0.35, 0.0), 0.06, 0.03, 0.20)])  # 20 cm tall wall between
print(p.segment_free(qa, qb))                    # 'wall': the direct move hits it
path = p.plan(qa, qb, seed=1)
print(len(path), "waypoints, length", round(path_length(path), 2), "rad")
print(p.in_collision(solve_pose(0.35, 0, 0.0).joints))   # 'table'
```

In the app (Pro mode): set x 0.42, y 0.06, z 0.05 with the sliders and press
Move: "that would hit the can".

Read `test/test_planning.py`: each test is a small scenario (a wall, a
pillar, a block just put down, an object hanging from the hand).

## Going further

- **MoveIt 2** is the standard ROS motion-planning framework: the same ideas
  (collision model, sampling planners like RRT, smoothing) with many planners
  and a real 3D collision library (FCL). This project builds a small version
  from scratch so every line can be read.
- **Optimisation-based planners** (CHOMP, TrajOpt) start from a straight path
  and push it away from obstacles, often giving smoother paths than RRT.
