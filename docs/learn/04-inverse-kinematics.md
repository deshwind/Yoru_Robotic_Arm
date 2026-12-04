# 4. Inverse kinematics: which joint angles put the hand there?

**Inverse kinematics (IK)** is the reverse of chapter 3: *I want the gripper
at (x, y, z), pointing this way: what should the six joints be?* It's what
happens every time you click an object, drag a slider in Pro mode, or the arm
moves above something to pick it up.

## Why it's harder

- **There may be no answer.** The point is too far away, or the arm can't
  point that way *there*.
- **There may be several answers.** Your own arm can touch your nose with the
  elbow up or down. Yoru Arm can reach the same pose facing forward, or
  turned round and leaning back over itself.
- **There's no neat formula** for this arm, so the computer *searches*.

## The idea: walk downhill on the error

Start from a guess (normally the arm's current angles) and repeat:

1. Use FK to see where the hand is now.
2. **Error** = where it should be − where it is (3 numbers for position, 3 for
   rotation).
3. The **Jacobian** J (6×6) says how the hand moves for a small turn of each
   joint. Solve "which small joint turns would remove the error?"
4. Take that step, then go back to 1, until the error is under 0.1 mm.

Step 3 uses **damped least squares**:

```
dq = Jᵀ (J Jᵀ + λ² I)⁻¹ · error
```

Without the damping λ, a stretched-out arm (where some directions are
impossible, a *singularity*) would produce enormous steps. The damping trades
a little accuracy for sane behaviour. The code also caps each step at ~23°.

## In this project

`kinematics.py`:

- `_solve_from(seed, ...)`: the loop above, from one starting guess. It gives
  up early if the error stops shrinking (a joint is stuck at its limit, or the
  target is out of reach).
- `inverse_kinematics(...)`: tries the **current pose first** (so the answer
  is the one closest to where the arm already is, with no flailing), then a few
  typical arm shapes, then random ones. The first one that converges wins.
  If none does, it tells you why: "out of reach: the gripper gets within
  34.2 cm of that point" or "can't reach that orientation here".
- `solve_pose(x, y, z, roll, pitch, yaw, seed=None)`: the friendly version.

<!-- widget:ik -->

## Try it

```python
import math
from arm_control.kinematics import solve_pose, tool_pose

r = solve_pose(0.35, 0.10, 0.05)          # above the table, 10 cm to the left
print(r.success, [round(math.degrees(a)) for a in r.joints])   # [16, 34, 87, 59, 0, 16]
print(tool_pose(r.joints))                 # check with FK: it's really there

# the same hand pose, the other way round: start the search turned backwards
r2 = solve_pose(0.35, 0.10, 0.05, seed=[math.radians(-160), -0.6, -1.5, -1.0, 0, math.radians(-160)])
print([round(math.degrees(a)) for a in r2.joints])             # [-164, -34, -87, -59, 0, -164]

print(solve_pose(0.9, 0, 0.1).message)                          # too far
print(solve_pose(0.35, 0, 0.10, pitch=math.radians(90)).message)  # pointing forward, too low
```

In the app (Pro mode): drag the **x** slider outwards until the 3D "ghost"
arm turns red: that's IK failing. Read the message underneath.

## Check yourself

- Why does starting from the *current* angles matter so much? (Think about
  what would happen if the arm picked the turned-round answer halfway through
  a pick.)
- `test_fk_ik_round_trip_random` in `test/test_kinematics.py` picks random
  joint angles, runs FK, then IK, then FK again, and checks the hand ends up
  in the same place. Why test it that way rather than comparing the angles?

## Going further

- **Analytic IK**: arms with a spherical wrist (chapter 1) can be solved with
  geometry in microseconds. Libraries like IKFast generate that code for you.
- With 7 joints, the "spare" freedom can be used for a second goal, like
  keeping away from joint limits or obstacles, while the hand stays put
  ("null-space" motion).
