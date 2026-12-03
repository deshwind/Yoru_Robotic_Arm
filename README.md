# Yoru Robotic Arm

A 5-joint robotic arm simulated in ROS 2 Humble + Gazebo Classic, built as a learning project.

| Package | What it does |
|---|---|
| `arm_description` | URDF/xacro model, ros2_control and Gazebo config, RViz layout |
| `arm_bringup` | Launch files and controller config |
| `arm_control` | Kinematics (FK/IK), IK marker node, joint sliders, scripts, web controller |

## Build

```bash
cd ~/robotic_arm
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch arm_bringup display.launch.py               # RViz only, joint sliders
ros2 launch arm_bringup gazebo.launch.py sliders:=true  # Gazebo physics + RViz + IK marker + sliders
ros2 launch arm_bringup gazebo.launch.py gui:=false     # headless Gazebo
ros2 launch arm_bringup gazebo.launch.py web:=false     # without the web UI
```

## Web control: Arm Studio (roll / pitch / yaw)

`gazebo.launch.py` also starts the `web_control` node (turn it off with `web:=false`).
Open **http://localhost:8080** for Arm Studio, a dark panel-based dashboard:

- **3D**: live arm, dashed ghost of the target pose, drag to orbit, scroll to zoom
- **Plot**: tool roll / pitch / yaw over the last 10-60 s, dashed lines show the target
- **Raw Messages**: `/joint_states`, computed tool pose, last command result
- **Teleop**: sliders for roll / pitch / yaw / reach / height / speed
- **Publish**: send a JSON command to `/api/pose` or `/api/joints`
- **Topics** (sidebar): live ROS topic list with types and publisher/subscriber counts
- Panels resize by dragging the gaps between them (layout is remembered; sidebar button resets it)

Keyboard: `Q/E` roll, `W/S` pitch, `A/D` yaw, `R/F` height, `T/G` reach, `Shift` for fine steps, `Esc` to stop.

To run the server on its own: `ros2 run arm_control web_control` (`--ros-args -p port:=9000` to change port).

The arm has 5 joints, so the gripper can't yaw in place: **yaw** is the base heading,
**pitch** is the gripper's approach angle, **roll** is the wrist spin, and
**reach/height** set where the gripper is.

HTTP API (degrees and metres):

```bash
curl localhost:8080/api/state
curl localhost:8080/api/topics
curl -X POST localhost:8080/api/pose -d '{"roll":45,"pitch":-90,"yaw":30,"reach":0.25,"height":0.12}'
curl -X POST localhost:8080/api/joints -d '{"positions":[0,20,60,40,0]}'
curl -X POST localhost:8080/api/stop
```

## Tests

```bash
colcon test --packages-select arm_control && colcon test-result --all
```
