# Learning robotics with Yoru Arm

A short course on how a robot arm works, using this project as the example.
Every chapter explains one idea in plain words, shows where it lives in the
code, and ends with things to try. No robotics background needed: if you
know a little Python you can follow along.

| # | Chapter | The question it answers |
|---|---|---|
| 1 | [Robot arm basics](01-robot-arm-basics.md) | What are joints, links and frames? What does "6 degrees of freedom" mean? |
| 2 | [ROS 2 in 10 minutes](02-ros2-basics.md) | How do the programs that run a robot talk to each other? |
| 3 | [Forward kinematics](03-forward-kinematics.md) | Given the joint angles, where is the hand? |
| 4 | [Inverse kinematics](04-inverse-kinematics.md) | I want the hand *there*: which joint angles? |
| 5 | [Moving smoothly: controllers](05-controllers.md) | How does "go to these angles" become motor commands? |
| 6 | [Touch: force sensing and grip by touch](06-touch.md) | How hard should it squeeze an egg? |
| 7 | [Seeing: the depth camera](07-seeing.md) | How does it find objects without machine learning? |
| 8 | [Not crashing: collision checking and planning](08-planning.md) | How does it get round things instead of hitting them? |
| 9 | [Safety](09-safety.md) | What makes a robot safe to be near? |

## Before you start

Build and run the project once (see the main [README](../../README.md)), then
in a second terminal:

```bash
cd ~/robotic_arm && source install/setup.bash
```

Most chapters have Python snippets. Run them from the `arm_control` package
folder so the imports work:

```bash
cd ~/robotic_arm/src/arm_control
python3
```

Chapters 3, 4 and 8 need nothing running at all: kinematics and planning are
plain Python + numpy. The others are more fun with the simulator up
(`scripts/yoru_start.sh`, then open http://localhost:8080).

## The project in one picture

```
            you (browser: cards, routines, voice, game controller)
                                  │ HTTP
                                  ▼
  ┌──────────────────────── web_control (ROS node) ─────────────────────────┐
  │  skills.py  look · pick (grip by touch) · place · stack · hand over       │
  │  perception.py  depth image → objects     planning.py  collision checks   │
  │  kinematics.py  joint angles ↔ hand pose  arm_client.py  "move there"     │
  └───────────┬──────────────────────────────┬────────────────────────────────┘
              │ /arm_controller/joint_trajectory      │ /gripper/command
              ▼                                        ▼
       arm_controller (ros2_control)            grip_controller ── /gripper/flex
              │                                        │            ▲
              ▼                                        ▼            │
  ┌──────────────────────────────── Gazebo ───────────────────────────────────┐
  │  the arm, the table, objects that can break, a wrist depth camera,        │
  │  finger-pad force sensors (gripper_sim plugin)                            │
  └───────────────────────────────────────────────────────────────────────────┘
```

On a real robot, Gazebo is replaced by motors and sensors that publish the
same topics. That's why the project was built simulation-first: the code
above the line doesn't change (see [hardware.md](../hardware.md)).
