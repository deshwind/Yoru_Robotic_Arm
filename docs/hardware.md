# Building the real thing: sensors and camera

The simulation was built so real parts can take over the same ROS topics. This
guide covers the two "smart" parts: the finger force sensors and the wrist
camera. The arm itself (motors, drivers) is a bigger project; the
`ros2_control` hardware plugin in `arm.ros2_control.xacro` is where real motors
would plug in.

> Status: the Arduino sketch and the serial bridge are written and the bridge
> was tested against a simulated serial port, but **not yet on real hardware**.
> Expect to calibrate and adjust.

## 1. Finger force ("flex") sensors

### Parts

| Part | Qty | Notes |
|---|---|---|
| FSR 402 force-sensitive resistor (round, 13 mm) | 2 | One per finger pad. A thin flex sensor also works but measures bending, not squeeze, so FSRs are the better fit |
| 10 kΩ resistor | 2 | Voltage divider for each sensor |
| Arduino Nano or Uno (or any board with 2 analog inputs) | 1 | USB serial to the PC |
| Thin rubber pad (1-2 mm) | 2 | Glue over each FSR so the force spreads evenly and objects don't slip |
| Hook-up wire, small breadboard or perfboard | | |

### Wiring

```
5V ──[ FSR left ]──┬── A0        5V ──[ FSR right ]──┬── A1
                   │                                  │
                 [10k]                              [10k]
                   │                                  │
                  GND                                GND
```

More force → lower FSR resistance → higher voltage on the pin.

### Firmware

Open `hardware/arduino/yoru_flex/yoru_flex.ino` in the Arduino IDE and upload it.
It prints `F <left_N> <right_N>` about 100 times a second at 115200 baud.

### Calibrate

1. In the Arduino serial monitor send `r`: it prints raw readings (`R 312 298`).
2. Put known weights on each pad (100 g ≈ 0.98 N, 200 g ≈ 1.96 N, 500 g ≈ 4.9 N, 1 kg ≈ 9.8 N)
   and write down the raw values.
3. Put them in the `RAW[]` / `NEWTONS[]` tables in the sketch, upload again, send `f`.

### Connect to ROS

On WSL the USB port first has to be passed through from Windows with
[usbipd-win](https://github.com/dorssel/usbipd-win) (PowerShell as admin):

```powershell
usbipd list                      # find the Arduino's BUSID
usbipd bind --busid 1-4
usbipd attach --wsl --busid 1-4
```

Then in WSL:

```bash
ls /dev/ttyUSB* /dev/ttyACM*     # the Arduino shows up as one of these
ros2 run arm_control flex_serial_bridge --ros-args -p port:=/dev/ttyACM0
ros2 topic echo /gripper/flex    # press the pads: the numbers should follow
```

`flex_serial_bridge` publishes `/gripper/flex` exactly like the simulator does,
so `grip_controller`, grip by touch, the flex bars and the plots in Yoru Arm
work unchanged. (Don't run it at the same time as the Gazebo simulation: both
would publish `/gripper/flex`.)

## 2. Wrist camera

Object finding (`perception.py`) needs **depth** as well as colour, because it
measures heights and finds things sticking up from the table.

| Option | Notes |
|---|---|
| Intel RealSense D405 | Short range (7-50 cm), small: ideal on a wrist. ROS driver: `ros-humble-realsense2-camera` |
| Intel RealSense D435 / D435i | Longer range, bigger; fine if mounted a bit further back |
| Plain USB webcam | Colour only: you could still show it in Yoru Arm, but object finding needs depth |

Mount it on the gripper like the simulated one (55 mm in front of the
gripper's centre, so the fingertips stay out of the picture, looking the same way as the fingers), or change
`CAMERA_MOUNT` in `kinematics.py` and `camera_mount` in the URDF to match where
it really is. Then remap the driver's topics to the names Yoru Arm uses:

```bash
ros2 launch realsense2_camera rs_launch.py \
  depth_module.profile:=640x480x15 rgb_camera.profile:=640x480x15 align_depth.enable:=true
# then remap (or relay) to:
#   /wrist_camera/image_raw          colour image (rgb8)
#   /wrist_camera/depth/image_raw    depth aligned to colour (32FC1 metres; convert from 16UC1 mm if needed)
#   /wrist_camera/camera_info
```

## 3. What changes between simulation and real

| | Simulation | Real |
|---|---|---|
| Finger forces | `gripper_sim` plugin | Arduino + `flex_serial_bridge` |
| "What's held" (`/gripper/grasped`) | from the simulator | not available: grip by touch then trusts the flex sensors alone (it already does this when the topic has no publisher) |
| Breakable objects | `fragile` plugin | real life, unfortunately |
| Camera | Gazebo depth camera | RealSense, remapped |
| Object names (egg, glass...) | matched against the simulator's scene | unknown: cards show colour and size instead |
