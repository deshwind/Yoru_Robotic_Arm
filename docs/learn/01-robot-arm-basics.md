# 1. Robot arm basics

## Links and joints

A robot arm is a chain of rigid pieces (**links**) connected by **joints**.
Each joint here is *revolute*: it turns around one axis, like your elbow.
Yoru Arm (the model is called `learn_arm` in the code) has six of them:

| Joint | Turns around | Like your... |
|---|---|---|
| joint1 | vertical axis | turning at the waist |
| joint2 | horizontal axis | shoulder lifting the arm |
| joint3 | horizontal axis | elbow |
| joint4 | horizontal axis | wrist bending |
| joint5 | axis across the wrist | wrist tilting sideways |
| joint6 | axis along the hand | turning a key |

Then comes a **parallel gripper**: two fingers that slide towards each other.

## Degrees of freedom

A hand in space has six **degrees of freedom (DOF)**: three for *where* it is
(x, y, z) and three for *which way it points* (roll, pitch, yaw). To choose
all six freely you need (at least) six joints. With fewer, some poses are
impossible: a 5-joint arm can reach a point, but not from every angle.

That's why cobots (collaborative robots, the kind that work next to people)
almost all have 6 or 7 joints.

## Frames: "where" always means "relative to something"

A **frame** is a coordinate system: an origin and three axes. Every link has
one. The two that matter most:

- `base_link`: the robot's base, on the table top. **x** points forward
  (away from the robot), **y** to the left, **z** up. All positions in this
  project (objects, targets) are in this frame, in metres.
- `tool0`: the middle of the finger pads. "Move the hand to (0.35, 0, 0.10)"
  means "put `tool0` 35 cm in front of the base and 10 cm above the table".

Orientation convention used everywhere here: roll = pitch = yaw = 0 means
the gripper **points straight down**, which is how you pick things up from a
table. Yaw turns the hand like a key, which lines the fingers up with an object.

## The robot description (URDF)

The arm's shape is written down in a **URDF** file (Unified Robot
Description Format): every link (its shape, mass, what it looks like) and
every joint (where it sits on the previous link, its axis, its limits).

- `src/arm_description/urdf/arm.urdf.xacro`: the arm. *Xacro* is URDF with
  variables, so the lengths are written once at the top:
  `L1 = 0.28` (shoulder to elbow), `L2 = 0.24` (elbow to wrist) and so on.
- `src/arm_description/scripts/make_meshes.py` generates the 3D shapes
  (white housings, orange rings) from simple boxes and cylinders.

## Try it

1. Turn the xacro into plain URDF and look at one joint:

   ```bash
   cd ~/robotic_arm/src/arm_description
   xacro urdf/arm.urdf.xacro | grep -A6 '<joint name="joint3"'
   ```

   `origin xyz` says where the joint is on the previous link, `axis` which way
   it turns, `limit` how far.

2. In Yoru Arm switch to **Pro** and drag the joint sliders one at a time.
   Watch which part of the arm each one moves. Then try the x/y/z sliders:
   those move the *hand*, and the computer works out the joints for you.
   That's [inverse kinematics](04-inverse-kinematics.md).

3. Change `L2` in the xacro to `0.30`, rebuild, and restart. The forearm is
   longer, and the arm can reach further. (Change it back afterwards: the
   kinematics code has the same numbers in `CHAIN`, see chapter 3.)

## Going further

- Why do most industrial arms have their last three joint axes crossing at
  one point (a "spherical wrist")? It makes inverse kinematics solvable with
  a formula instead of a search.
- Look up "redundant manipulator": with 7 joints there are infinitely many
  ways to put the hand in the same pose, and the arm can use the spare one to
  move its elbow out of the way.
