# 3. Forward kinematics: where is the hand?

**Forward kinematics (FK)** answers: *given the six joint angles, where is
the gripper and which way does it point?* It's the easy direction, and
everything else builds on it.

## The idea: multiply transforms down the chain

Each joint does two things to the frame after it:

1. a fixed **offset** (where the joint sits on the previous link), and
2. a **rotation** by the joint angle around its axis.

Both can be written as one 4×4 matrix, a **homogeneous transform**: the top
left 3×3 block is the rotation, the right column is the offset.

```
    ┌ R  R  R  x ┐
T = │ R  R  R  y │      point_in_parent = T · point_in_child
    │ R  R  R  z │
    └ 0  0  0  1 ┘
```

The hand's pose is just the product of all of them, base to tip:

```
T_tool = T(offset1)·R(axis1, q1) · T(offset2)·R(axis2, q2) · … · T(tool offset)
```

That's the whole trick. No trigonometry puzzles, just matrix
multiplication, the same for any arm.

## In this project

`src/arm_control/arm_control/kinematics.py`:

- `CHAIN`: the six joints, each with its `origin` (offset from the previous
  joint), `axis` and limits. These match the URDF.
- `joint_frames(q)`: multiplies down the chain and returns the frame of every
  link plus `tool0`. The planner (chapter 8) uses all of them to know where
  the forearm and wrist are, not just the hand.
- `forward_kinematics(q)` → the 4×4 pose of `tool0`.
- `tool_pose(q)` → `(x, y, z, roll, pitch, yaw)`, friendlier numbers.

<!-- widget:fk -->

## Try it

```python
from arm_control.kinematics import tool_pose, joint_frames, home_joints
import math

q = [0, 0, 0, 0, 0, 0]          # every joint at zero: the arm stands straight up
print(tool_pose(q))              # x=0, y=0, z=0.977: 10+10+28+24+7.5+7.5+10.7 cm of arm

q[0] = math.radians(90)          # turn the base 90 degrees...
print(tool_pose(q))              # same place, still straight up: only the yaw changed

q = home_joints()                # the "home" pose: hand 35 cm forward, 25 cm up, pointing down
print([round(math.degrees(a)) for a in q])
print([round(v, 3) for v in tool_pose(q)])

for i, F in enumerate(joint_frames(q)):     # where is every joint?
    print(f"frame {i + 1}: {F[:3, 3].round(3)}")
```

Then experiment: bend only the elbow (`q[2]`) in steps of 10 degrees and
print `z` each time. Why does the hand go *down* and *forward* together?

## Check yourself

- Why is the result of FK always unique, when (as you'll see next chapter)
  the reverse isn't?
- `test/test_kinematics.py` checks this code against the URDF itself
  (`test_geometry_matches_urdf`): if someone changes a length in one place but not
  the other, the test fails. Read it: it's a nice example of testing a robot
  without a robot.

## Going further

- **Denavit–Hartenberg (DH) parameters** are the classic textbook way to
  write the same chain with four numbers per joint. This project uses the
  URDF style (an origin and an axis per joint) because it matches the robot
  description directly.
- The **Jacobian** (`jacobian()` in the same file) says how fast the hand
  moves when each joint turns a little. It's the key to the next chapter.
