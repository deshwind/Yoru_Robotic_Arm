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
```

## Web control (roll / pitch / yaw)

With the Gazebo launch running:

```bash
ros2 run arm_control web_control     # then open http://localhost:8080
```

Two UIs are included: **Dials** (`/dials.html`) and **Studio** (`/studio.html`).

The arm has 5 joints, so the gripper can't yaw in place: **yaw** is the base heading,
**pitch** is the gripper's approach angle, **roll** is the wrist spin, and
**reach/height** set where the gripper is.

HTTP API (degrees and metres):

```bash
curl localhost:8080/api/state
curl -X POST localhost:8080/api/pose -d '{"roll":45,"pitch":-90,"yaw":30,"reach":0.25,"height":0.12}'
curl -X POST localhost:8080/api/joints -d '{"positions":[0,20,60,40,0]}'
curl -X POST localhost:8080/api/stop
```

## Tests

```bash
colcon test --packages-select arm_control && colcon test-result --all
```
