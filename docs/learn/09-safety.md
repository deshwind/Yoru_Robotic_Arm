# 9. Safety

A robot arm is a machine that moves fast and doesn't feel pain, so safety
isn't a feature added at the end: it shapes the design. Here's what Yoru Arm
does, and what a real robot would need on top.

## The emergency stop is latching

**STOP** (the red button, or `Esc`, or **B** on a game controller, or saying
"stop") doesn't just pause:

1. `web_control` **swaps controllers**: `arm_controller` (which follows
   trajectories) is switched off and `arm_brake` (which only holds the joints
   where they are) is switched on. Even a program still sending trajectories
   can't move the arm now: nothing is listening to it.
2. `/estop` tells `grip_controller` to **keep its current grip** and ignore
   commands, so the arm never drops what it's holding (a dropped object is a
   hazard too).
3. Every endpoint that moves anything refuses with "Emergency stop is on".
4. It stays like that until a person presses **Release** and confirms the
   area is clear. "Latching" means it never un-stops by itself.

See `api_stop()` and `api_estop_release()` in `web_control.py`.

## Layers that keep it out of trouble

| Layer | What it does |
|---|---|
| Joint limits | every target is clamped to each joint's range (`clamp_to_limits`) |
| Speed limits | no joint faster than 1 rad/s (1.2 for teleop); **Slow & careful** halves it |
| Collision checks | moves that would hit the table, tray, base or an object are re-planned or refused (chapter 8) |
| Gentle grip | grip by touch never squeezes harder than needed (chapter 6) |
| Hand-over | the arm only lets go when it *feels* the object being taken; nobody comes within 30 s, it puts it back |
| Clear messages | it says *why* it won't do something ("that would hit the can") |

## What a real robot needs on top

This is a simulation; real hardware needs more, and it's worth knowing what:

- **A hardware emergency stop** that cuts motor power through a safety relay,
  independent of any software. A software stop like the one above is a
  convenience, never the only protection.
- **Power and force limiting**: cobots measure joint torques and stop when
  they hit something unexpected. The standards behind this are ISO 10218
  (industrial robots) and ISO/TS 15066 (working next to people).
- **Brakes** that hold the arm when power is cut, so it doesn't sag onto
  whoever is under it.
- **A risk assessment** before it runs: what could go wrong, how badly, and
  what stops it.

## Try it

- Start **Tidy up**, press **STOP** mid-move, and try the cards: everything
  refuses. Watch the 3D view: the arm doesn't drift. Then **Release**.
- Turn on **Settings → Slow & careful** and run a routine: same path, half
  the speed.
- In Pro mode, try to drive the gripper into the soda can with the sliders.

## Going further

- **Fail-safe vs fail-operational**: what should happen when a sensor dies?
  For a gripper holding a glass, "freeze and keep holding" is safer than
  "open". That's why the E-stop keeps the grip.
- Think through Yoru Arm's weak spots: what happens if the web page loses
  its connection mid-move? (The arm finishes the current move, because the
  controller already has the trajectory. Is that what you'd want?)
