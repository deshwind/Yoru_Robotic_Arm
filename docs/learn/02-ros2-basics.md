# 2. ROS 2 in 10 minutes

**ROS** (Robot Operating System) isn't really an operating system: it's a
set of tools that lets many small programs run a robot together. This project
uses **ROS 2 Humble**.

## Nodes, topics, services

- A **node** is one program with one job. Here: `grip_controller` (runs the
  fingers), `web_control` (the browser app and the skills), Gazebo's plugins
  (the simulated hardware), `robot_state_publisher` (where every link is).
- A **topic** is a named stream of messages. Anyone can publish, anyone can
  listen; they don't need to know about each other.
  `/gripper/flex` carries the finger-pad forces ~100 times a second;
  `/joint_states` carries every joint angle.
- A **message** has a fixed type, like `sensor_msgs/JointState` or
  `std_msgs/Float64MultiArray`, so everybody agrees on what's inside.
- A **service** is a question with one answer (request → response), e.g.
  `/gazebo/get_entity_state`: "where is the egg?"

This loose coupling is why a real Arduino can replace the simulated sensors:
it just publishes `/gripper/flex` too (see `flex_serial_bridge.py`).

## The topics that run Yoru Arm

| Topic | Type | Who publishes → who listens |
|---|---|---|
| `/joint_states` | JointState | Gazebo (ros2_control) → everyone |
| `/arm_controller/joint_trajectory` | JointTrajectory | web_control → arm controller |
| `/gripper/command` | String (JSON) | web_control → grip_controller |
| `/gripper/flex` | Float64MultiArray | finger sensors (gripper_sim or Arduino) → grip_controller |
| `/gripper/state` | String (JSON) | grip_controller → web_control |
| `/gripper/grasped`, `/gripper/slipped` | String | gripper_sim → skills (simulator only) |
| `/wrist_camera/image_raw`, `/wrist_camera/depth/image_raw` | Image | camera → perception |
| `/estop` | Bool | web_control → grip_controller |

## Launch files

Starting a dozen nodes by hand would be painful, so a **launch file** starts
them together with the right settings: `src/arm_bringup/launch/gazebo.launch.py`
starts Gazebo, spawns the arm, starts the controllers, the grip controller
and the web app. `scripts/yoru_start.sh` runs it for you.

## Try it

With the simulator running (`scripts/yoru_start.sh`), in another terminal:

```bash
cd ~/robotic_arm && source install/setup.bash
ros2 node list                      # every program that's running
ros2 topic list                     # every stream
ros2 topic hz /gripper/flex         # how often the finger sensors report
ros2 topic echo /gripper/flex       # press "Pick up" on a card and watch the numbers
ros2 topic echo --once /joint_states
```

Command the gripper yourself, bypassing the app:

```bash
ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: '{\"action\": \"grip\", \"force_n\": 3}'}"
ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: '{\"action\": \"open\"}'}"
```

`rqt_graph` draws every node and topic as a diagram, if you have it installed
(`sudo apt install ros-humble-rqt-graph`).

## Going further

- **QoS** (quality of service): camera topics use "best effort" (a lost frame
  doesn't matter, a late one does); commands use "reliable". A subscriber
  with the wrong QoS silently receives nothing, a classic ROS puzzle.
- **Simulated time**: Gazebo has its own clock. Nodes that should follow it
  use `use_sim_time`; `grip_controller` deliberately uses the wall clock so
  it keeps running smoothly even if the simulation slows down.
