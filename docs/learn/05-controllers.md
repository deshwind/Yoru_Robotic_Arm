# 5. Moving smoothly: controllers

IK gives joint angles. But a motor can't jump to an angle: it has to speed
up, travel and slow down, and something has to keep correcting it on the way.
That's a **controller**: a small program running in a tight loop (here 200
times a second) that compares *where the joint should be* with *where it is*
and decides what to tell the motor.

## Position control vs force control

There are two ways to command a joint, and this arm uses both:

| | Position control | Force (effort) control |
|---|---|---|
| You say | "be at 37°" | "push with 3 N" |
| The joint | goes there, whatever it takes | pushes that hard, wherever it ends up |
| Good for | the arm: precise, repeatable paths | the fingers: squeezing without crushing |
| Hits something | pushes harder and harder | just stops, still pushing gently |

A gripper in position control told "close to 0 mm" would crush an egg. Told
"push with 2 N", it stops when it meets the egg and holds it gently.

## The arm: a trajectory controller

`ros2_control` runs the controllers inside the simulator (on a real robot,
inside the motor driver program). The arm's is a **JointTrajectoryController**
(`src/arm_bringup/config/controllers.yaml`):

- You send a **trajectory**: a list of points, each "these six angles at this
  time" (`trajectory_msgs/JointTrajectory`).
- It interpolates smoothly between them (splines) and drives the joints
  along the way.

`arm_client.py` builds those trajectories:

- `move_joints(q)`: one point; the time is chosen so the fastest joint
  moves at `max_speed` (1 rad/s normally, 0.5 in *Slow & careful* mode).
- `move_pose(..., straight=True)`: a straight line for the hand, solved with
  IK every centimetre, so the gripper goes straight down onto an object
  instead of swinging in on an arc.
- With a planner, a path round obstacles (chapter 8): several points in one
  trajectory.

## The fingers: a force controller you can read

`src/arm_control/arm_control/grip_controller.py` drives the fingers with
**effort** (force) and reads the finger-pad sensors. Each finger, 200 times a
second:

1. **Not touching yet**: close gently (2 N), and not too fast.
2. **Touching** (pad force over 0.3 N): hold the target force. The pad sensor
   reads the real force, and an **integral term** adds a little effort when
   the reading is low, and takes some away when it's high. That cancels
   friction in the finger joint, so "3 N" really means 3 N on the object.
3. **Closed all the way on nothing** for 0.3 s: report `missed`.

That's **feed-forward** (push with the force you want) plus an **integral**
correction from the sensor: two of the basic building blocks of control
engineering (add a proportional term and you have the famous PID).

## Try it

- In Pro mode, click an object in the 3D view and choose **Gently** (2.5 N),
  then put it back and try **Firmly** (12 N). Watch the finger-force plot:
  the line settles at the target.
- Change `approach_force` and watch the fingers close faster or slower:

  ```bash
  ros2 param set /grip_controller approach_force 6.0
  ```

  Then grip the egg "gently" again. What happens to it at the moment of contact?
- Look at `single_point_trajectory()` in `ros_utils.py`: it's the whole message
  the arm controller needs.

## Going further

- **PID tuning**: on a real motor the position controller is a PID loop, and
  tuning it matters: too little gain and the joint lags, too much and it
  oscillates. In this simulation the arm joints are position-controlled
  "perfectly" (Gazebo sets them exactly), so there's nothing to tune, which
  is one of the things that will change on real hardware. The fingers are the
  exception: they're force-controlled, so they show real dynamics.
- **Impedance control**: a mix of the two, "be at 37°, but behave like a
  spring if pushed". It's how cobots can be safely shoved by a person.
