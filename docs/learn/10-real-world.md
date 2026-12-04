# 10. The real world is messy

A simulator is perfect: the camera knows exactly where it is, every depth
pixel is right, every joint angle is exact. Real robots have none of that,
and a lot of robotics is about coping. Yoru Arm can make its world messy on
purpose (**Settings → Realism**), so you can see what each imperfection does.

## What "realistic" adds (`arm_control/realism.py`)

| Imperfection | Realistic | Rough |
|---|---|---|
| Depth noise (each pixel off by…) | 1.5 mm | 4 mm |
| Missing depth pixels | 0.5 % | 2 % |
| Camera mounted off from where the software thinks | 3, −2, 2 mm, tilted 0.8° | 7, −5, 4 mm, tilted 2° |
| Each joint's zero mark off by up to | 0.25° | 0.8° |
| Finger sensor noise | 0.05 N | 0.15 N |

Joint errors are sneaky: the robot *thinks* it's right. 0.5° at the
shoulder, with 0.6 m of arm after it, moves the hand about 5 mm.

## What it does to picking

Picking the red block five times in each setting, measuring where the
fingers *really* closed (from the true joint angles) against the block's
true centre:

| Setting | Picked | Fingers off-centre |
|---|---|---|
| Perfect | 5 / 5 | 1.1 mm |
| Rough | 5 / 5 | 16.6 mm |
| Rough + a close look before gripping | 5 / 5 | 16.9 mm |

All picks still worked: wide-open fingers give about 18 mm of slack around a
4 cm block. But that slack is nearly used up.

## Coping 1: look again from close up

The camera rides on the hand. Seen from right above, just before gripping,
the object is measured *relative to the hand*, so errors in the joints move
the camera and the fingers alike, and mostly cancel. That's
**eye-in-hand visual servoing**. But the close look above didn't help. Why?
Splitting the error into its causes (with the kinematics, no robot needed):

| Error source | Looking from 33 cm | Looking from 19 cm (close look) |
|---|---|---|
| Joint errors only | 3.8 mm | **1.8 mm** |
| Camera mounting only | 16.6 mm | 12.7 mm |

The close look does halve the joint errors. But the camera's own mounting
error dominates: 2° of tilt seen from 30-40 cm is about 15 mm, and looking
again doesn't fix a camera that's mounted wrong.

## Coping 2: calibrate the camera

**Hand–eye calibration** measures the camera's error with something the hand
knows for sure: Yoru Arm picks a block up, puts it back, and **centres it by
touch** (a pinch, then a second pinch with the hand turned 90 degrees, so
the block ends up exactly under the hand, whatever the camera thinks). Then
it steps back and looks: where the camera says the block is, minus where the
hand put it, is the camera's error, and it's taken off every detection from
then on (`calibrate_camera()` in `skills.py`).

What it measured, in the Rough world:

| Where | Error |
|---|---|
| The camera's reading from the normal look pose | about 19 mm |
| Where the fingers closed, after the close look | about 11 mm |
| The camera's error at the calibration pose | 3 mm (now corrected) |

So one calibration fixed the pose it was made at, but the error is different
at other poses: the joints' errors and the camera's tilt both depend on how
the arm is bent. That's why real hand–eye calibration takes **many** views
from many poses (usually of a printed checkerboard or ArUco markers) and
solves for the camera's exact mounting, instead of one correction.

## Try it

- **Settings → Realism: Rough**, then pick something up and watch where the
  fingers land. Turn **Look again up close** on and off.
- Run the experiment yourself (Yoru Arm running):

  ```bash
  python3 scripts/realism_trials.py 5
  ```

## Going further

- Real calibration also fixes the joints: touch known points with the
  gripper and solve for every joint's offset at once (kinematic calibration).
- Some errors change over time (motors warm up, belts stretch), so robots
  re-check now and then.
