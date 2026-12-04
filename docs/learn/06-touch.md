# 6. Touch: force sensing and grip by touch

How hard should a robot squeeze? Too gently and things slip out; too hard and
the egg breaks. People solve this without thinking: we pick things up lightly
and tighten our grip the moment we feel them start to slide. Yoru Arm does
the same.

## The sensors

Each finger pad has a force sensor ("flex sensor" in the code). In the
simulator, the `gripper_sim` Gazebo plugin adds up the contact forces on each
pad and publishes them on `/gripper/flex` as `[left, right]` in newtons,
about 100 times a second. On real hardware it would be an FSR (force-sensing
resistor) under a rubber pad, read by an Arduino: see [hardware.md](../hardware.md).

## The physics: friction holds things up

A gripper doesn't hold an object by its edges: **friction** does. Each pad
pressing with force F can resist sliding with up to μ·F, where μ is the
friction coefficient. With two pads:

```
can hold up to   μ · (F_left + F_right)   newtons
needs to hold    m · g                     (the object's weight)
```

So an object of mass m needs at least F = m·g / (2μ) per finger. In the
simulator μ = 1, so a 50 g block (0.49 N) needs about 0.25 N per finger.
With a margin for the jolts of moving, that's still far below what breaks an
egg (3.5 N here).

`gripper_sim` simulates exactly this: while the squeeze can't carry the load
(weight, plus anyone pulling on it), the object slides out and
`/gripper/slipped` is published. That's also how **hand-over** works: when you
pull, the load goes up, the object slips, and the arm feels it go and lets go.

<!-- widget:friction -->

## Grip by touch

`skills.py` → `_touch()`:

1. Close until both pads feel the object, squeezing lightly (1.5 N per finger,
   or what worked last time, see below).
2. **Lift 1.5 cm** and wait half a second.
3. Still held? Done: carry it with 30 % extra for the bumps.
4. Slipped? Put it down, squeeze **1.5× harder** (1.5 → 2.25 → 3.4 … up to
   15 N) and try again.

The result: the egg never gets more than it needs, and the soda can, which is
heavier, ends up at 2.25 N because it slipped once at 1.5 N.

## Learning from experience

After each pick, `_remember()` stores the lightest grip that held for that
kind of object (`~/.config/yoru_arm/objects.json`), and the next pick starts
there. It also **estimates the weight**:

- it held at F → weight < 2μF  (friction could carry at least that much)
- it slipped at F′ → weight > 2μF′

The answer is somewhere in between. That's why the cards say "~380 g" for the
can (it slipped once, so there's a lower and an upper bound) but "<310 g" for
a block (it never slipped, so only an upper bound). It's a genuine
measurement made by touch alone, the way you'd guess a weight by lifting
something.

## Try it

- Open **Stats** and look at "Lightest grip that held" and the weights.
- **Settings → Forget learned grips**, then pick up the can and watch the
  history: "Picked up the soda can with 2.93 N", and the slip is counted
  under "Slips caught".
- Watch the raw numbers while a pick happens:

  ```bash
  ros2 topic echo /gripper/flex
  ros2 topic echo /gripper/slipped
  ```

- In `src/arm_description/urdf/arm.gazebo.xacro`, set `<grip_friction>` to
  `0.5` (slipperier pads), rebuild, restart, forget learned grips and pick
  things up again. How do the learned grips change? By how much should they?

## Going further

- Real fingertips feel more than force: humans sense the tiny vibrations of
  an object *starting* to slip, and tighten before it falls. Robot "tactile
  skins" with many sensing points try to do the same.
- Soft objects make it harder: the sponge squeezes, so "how hard" and "how
  far" both matter. `grip_controller` reports `object_width_mm` when both pads
  touch: compare it with the width at the end of a firm grip.
