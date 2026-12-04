# 7. Seeing: finding objects with a depth camera

Yoru Arm finds objects with **no machine learning at all**, just geometry.
That makes every step something you can follow and check.

## A depth camera

On the wrist, 55 mm in front of the gripper, sits a **depth camera**
(simulated in Gazebo; a RealSense on real hardware). For every pixel it gives
the colour *and* the distance to whatever that pixel sees. Here: 640×480
pixels, a 74° wide view, 15 pictures a second.

## Step 1: pixels → 3D points (the pinhole model)

A camera is mathematically a **pinhole**: every pixel (u, v) looks along one
ray. With the depth z along the camera's axis, the point is

```
x = (u − cx) · z / fx        y = (v − cy) · z / fy        z = z
```

where (cx, cy) is the middle of the image and fx, fy is the focal length in
pixels (420.9 here, from `/wrist_camera/camera_info`). That's `depth_to_points()`.

<!-- widget:pinhole -->

## Step 2: camera frame → robot frame

Those points are relative to the camera, which moves with the arm. Using
**forward kinematics** (chapter 3) for where the camera is at that moment,
`camera_pose(q)`, every point is moved into `base_link`. Now "z" means
height above the table.

## Step 3: what sticks up?

Keep the points that are **more than 6 mm above the table** (lower is the
table itself), on the table, not in the tray, and not the robot's own base.
What's left is a black-and-white mask: object pixels and everything else.

## Step 4: blobs

Neighbouring object pixels are grouped into **blobs** (OpenCV's
`connectedComponentsWithStats`). Each blob with at least 120 pixels is one
object.

## Step 5: measure each one

- **Height**: the highest points (97th percentile, so one noisy pixel doesn't
  count).
- **Centre, length, width, twist**: the smallest rectangle around the *top*
  of the object (`minAreaRect`). The top is used because the camera sees tall
  things partly from the side, which would drag the centre outwards.
- **Shape**: compare the top face with the smallest *circle* around it. A
  round top fills ~100 % of its circle, a square only 64 % (2/π). Above 80 %:
  round. That's how stacking knows not to put a block on an egg.
- **Colour**: the most vivid pixels, named by hue (red, green, blue…).

Then `grasp_plan()` decides how to pick it up: tool height from the object's
height, and the hand turned so the fingers close **across the narrow side**.

## A closer look

An object at the edge of the picture is cut off, so its size and centre come
out wrong: a round can looked like a 48 mm box, and the fingers came down on
its rim. So now, before picking anything marked "partly in view", the arm
moves the camera right above it and measures again (`_closer_look()` in
`skills.py`). Real perception is full of these lessons.

## Try it

- In the app, press **Look**, then switch the camera view to **Last look**:
  that's `annotate()`'s picture, every object numbered.
- Run the perception tests: they *ray-trace* a made-up camera picture of a
  box, a block and a can, then check the detector finds them in the right
  place, with the right size, colour and shape:

  ```bash
  cd ~/robotic_arm/src/arm_control
  python3 -m pytest test/test_perception.py -v
  ```

  Open `test/test_perception.py`: change the can's radius to 0.02 or twist the
  box, and see which numbers change.
- Pick up the egg and watch: before the pick, does it take a closer look? Why
  not? (Hint: is the egg near the edge of the picture?)

## Going further

- **What** an object is (egg? glass?) isn't known from geometry. In the
  simulator the name comes from Gazebo's list of objects; on real hardware
  the cards show colour and size instead. Object *recognition* is where
  machine learning comes in (and the optional AI assistant can look at the
  annotated picture and tell you).
- **Calibration**: on a real robot, the camera's exact position on the wrist
  must be measured ("hand–eye calibration"). A few millimetres off and every
  grasp is a few millimetres off.
