"""
Forward and inverse kinematics for learn_arm.

This file is pure Python + math (no ROS), so you can play with it directly:

    cd ~/robotic_arm/src/arm_control
    python3 -c "from arm_control.kinematics import *; print(inverse_kinematics(0.3, 0.0, 0.2))"

------------------------------------------------------------------------------
THE BIG IDEA
------------------------------------------------------------------------------
Forward kinematics (FK):  joint angles  ->  where is the gripper?   (easy, unique)
Inverse kinematics (IK):  gripper goal  ->  which joint angles?     (harder; 0, 1 or many answers)

Our arm has a trick that makes IK solvable with plain trigonometry:
joints 2, 3 and 4 all pitch about parallel axes, so after joint1 turns the arm
to face the target, the rest of the problem is FLAT (2D), like this:

        side view, looking along the arm's plane
                                                     z (up)
                     elbow                           ^
                     o                               |
               L1  /   \\  L2                          +--> r (horizontal distance
                  /     \\                                    from the base axis)
       shoulder  o       o  wrist (pitch joint)
                 |        \\  L3  (wrist + gripper)
       turret  h |         *  tool0  <- the point we want to place
                 |
              ===+===  base

Steps (see inverse_kinematics() below):
  1. joint1 (yaw)    = atan2(y, x)            -> point the arm at the target
  2. Choose the gripper's approach pitch phi (e.g. -90 deg = pointing straight down)
  3. Back off from the target by L3 along phi -> that's where the WRIST must be
  4. Solve the classic 2-link "shoulder + elbow" triangle to reach the wrist
     (law of cosines)
  5. joint4 = whatever is left over so the gripper ends at angle phi
  6. joint5 (roll) is free: it spins the gripper without moving tool0
------------------------------------------------------------------------------

Angle conventions (match the URDF):
  * all joints 0  -> arm points straight up
  * joint2/3/4 positive -> tilt FORWARD (towards the target, +r)
  * phi (approach pitch) is measured from HORIZONTAL: 0 = pointing forward,
    -90 deg = pointing down, +90 deg = pointing up
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5"]


@dataclass
class ArmGeometry:
    """Link lengths in metres. MUST match arm_description/urdf/arm.urdf.xacro."""

    base_height: float = 0.05  # ground -> joint1
    turret_height: float = 0.10  # joint1 -> joint2 (shoulder)
    L1: float = 0.25  # shoulder -> elbow       (upper_len)
    L2: float = 0.20  # elbow -> wrist pitch     (fore_len)
    wrist_len: float = 0.05  # wrist pitch -> wrist roll
    gripper_len: float = 0.05  # wrist roll -> tool0

    # (lower, upper) limits in radians, same order as JOINT_NAMES
    limits: List[Tuple[float, float]] = field(
        default_factory=lambda: [
            (-math.pi, math.pi),
            (-1.7, 1.7),
            (-2.4, 2.4),
            (-2.0, 2.0),
            (-math.pi, math.pi),
        ]
    )

    @property
    def shoulder_height(self) -> float:
        """Height of the shoulder joint above base_link's origin (the 'h' in the diagram)."""
        return self.base_height + self.turret_height

    @property
    def L3(self) -> float:
        """Wrist pitch joint -> tool0 (the gripper tip)."""
        return self.wrist_len + self.gripper_len


DEFAULT_GEOMETRY = ArmGeometry()


@dataclass
class IKResult:
    success: bool
    joints: Optional[List[float]] = None  # radians, JOINT_NAMES order
    pitch: Optional[float] = None  # approach pitch actually used (radians)
    message: str = ""


# ---------------------------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------------------------
def forward_kinematics(
    q: Sequence[float], geom: ArmGeometry = DEFAULT_GEOMETRY
) -> Tuple[float, float, float, float]:
    """
    Joint angles -> tool0 position.

    Returns (x, y, z, pitch): tool0's position in base_link and the gripper's
    pitch angle from horizontal (radians).
    """
    q1, q2, q3, q4 = q[0], q[1], q[2], q[3]

    # Work in the 2D (r, z) plane. Each link's ABSOLUTE angle from vertical is
    # the sum of the pitch joints before it: that's why angles "add up".
    a2 = q2  # upper arm angle from vertical
    a3 = q2 + q3  # forearm
    a4 = q2 + q3 + q4  # wrist + gripper

    # sin(angle from vertical) gives horizontal reach, cos gives height
    r = geom.L1 * math.sin(a2) + geom.L2 * math.sin(a3) + geom.L3 * math.sin(a4)
    z = (
        geom.shoulder_height
        + geom.L1 * math.cos(a2)
        + geom.L2 * math.cos(a3)
        + geom.L3 * math.cos(a4)
    )

    # Rotate the plane around the vertical axis by the base yaw
    x = r * math.cos(q1)
    y = r * math.sin(q1)

    pitch = math.pi / 2 - a4  # convert "from vertical, forward +" to "from horizontal, up +"
    return x, y, z, _wrap(pitch)


# ---------------------------------------------------------------------------
# Inverse kinematics
# ---------------------------------------------------------------------------
def inverse_kinematics(
    x: float,
    y: float,
    z: float,
    pitch: Optional[float] = None,
    roll: float = 0.0,
    elbow_up: bool = True,
    geom: ArmGeometry = DEFAULT_GEOMETRY,
) -> IKResult:
    """
    tool0 target (x, y, z in base_link, metres) -> joint angles.

    pitch: approach angle of the gripper from horizontal (radians).
           None = "auto": try pointing down first, then progressively more
           horizontal/upward until something reachable is found.
    roll:  wrist roll (radians); doesn't change tool0's position.
    elbow_up: there are usually two triangle solutions, elbow above or below
           the shoulder-wrist line. Elbow-up is the natural "arm" look.
    """
    if pitch is None:
        return _ik_auto_pitch(x, y, z, roll, elbow_up, geom)

    # --- Step 1: base yaw --------------------------------------------------
    r = math.hypot(x, y)  # horizontal distance from the base axis
    if r < 1e-6:
        # Target directly above the base: any yaw works, keep it at 0.
        q1 = 0.0
    else:
        q1 = math.atan2(y, x)

    # --- Step 2/3: where must the wrist be? -------------------------------
    # Work relative to the shoulder joint.
    zs = z - geom.shoulder_height
    rw = r - geom.L3 * math.cos(pitch)
    zw = zs - geom.L3 * math.sin(pitch)

    # --- Step 4: shoulder-elbow-wrist triangle (law of cosines) -----------
    d2 = rw * rw + zw * zw  # squared distance shoulder -> wrist
    cos_elbow = (d2 - geom.L1**2 - geom.L2**2) / (2 * geom.L1 * geom.L2)
    if cos_elbow > 1.0 or cos_elbow < -1.0:
        reach = math.sqrt(d2)
        return IKResult(
            False,
            message=(
                f"unreachable: wrist would need to be {reach:.3f} m from the shoulder, "
                f"but L1+L2={geom.L1 + geom.L2:.3f} and |L1-L2|={abs(geom.L1 - geom.L2):.3f}"
            ),
        )

    # elbow angle in the usual math (counter-clockwise) sense; elbow-up = negative
    elbow = math.acos(cos_elbow)
    if elbow_up:
        elbow = -elbow

    # angle of the upper arm measured from horizontal (counter-clockwise)
    alpha = math.atan2(zw, rw) - math.atan2(
        geom.L2 * math.sin(elbow), geom.L1 + geom.L2 * math.cos(elbow)
    )

    # --- Convert to OUR joint conventions (from vertical, forward = +) -----
    q2 = math.pi / 2 - alpha
    q3 = -elbow
    # --- Step 5: the wrist takes up the remainder -------------------------
    q4 = (math.pi / 2 - pitch) - q2 - q3
    # --- Step 6: roll is free ----------------------------------------------
    q5 = roll

    q = [_wrap(a) for a in (q1, q2, q3, q4, q5)]

    bad = _limit_violations(q, geom)
    if bad:
        return IKResult(False, joints=q, pitch=pitch, message="joint limits exceeded: " + ", ".join(bad))
    return IKResult(True, joints=q, pitch=pitch, message="ok")


def _ik_auto_pitch(x, y, z, roll, elbow_up, geom) -> IKResult:
    """Search pitch from -90 deg (down) towards +90 deg (up) and both elbow modes."""
    last = IKResult(False, message="no pitch tried")
    for deg in range(-90, 91, 5):
        for eu in (elbow_up, not elbow_up):
            res = inverse_kinematics(x, y, z, math.radians(deg), roll, eu, geom)
            if res.success:
                return res
            last = res
    return IKResult(False, message=f"no reachable approach angle found ({last.message})")


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def _wrap(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def _limit_violations(q: Sequence[float], geom: ArmGeometry) -> List[str]:
    out = []
    for name, val, (lo, hi) in zip(JOINT_NAMES, q, geom.limits):
        if val < lo - 1e-9 or val > hi + 1e-9:
            out.append(f"{name}={math.degrees(val):.1f}deg not in [{math.degrees(lo):.0f}, {math.degrees(hi):.0f}]")
    return out


def clamp_to_limits(q: Sequence[float], geom: ArmGeometry = DEFAULT_GEOMETRY) -> List[float]:
    return [min(max(v, lo), hi) for v, (lo, hi) in zip(q, geom.limits)]


# ---------------------------------------------------------------------------
# Roll / pitch / yaw view of the arm (used by the web controller)
# ---------------------------------------------------------------------------
# A 5-joint arm can't choose all six of x, y, z, roll, pitch, yaw. With this
# layout the gripper's YAW is always the base heading (joint1), so we describe a
# goal in cylindrical terms instead:
#   yaw    -> which way the arm faces         (joint1)
#   reach  -> horizontal distance of tool0 from the base axis
#   height -> z of tool0
#   pitch  -> gripper approach angle from horizontal (joints 2-4 share it)
#   roll   -> wrist spin                        (joint5)
def solve_orientation(
    yaw: float,
    pitch: float,
    roll: float,
    reach: float,
    height: float,
    elbow_up: bool = True,
    geom: ArmGeometry = DEFAULT_GEOMETRY,
) -> IKResult:
    """(yaw, pitch, roll) in radians + (reach, height) in metres -> joint angles."""
    reach = max(reach, 1e-3)  # keep the heading defined
    x, y = reach * math.cos(yaw), reach * math.sin(yaw)
    res = inverse_kinematics(x, y, height, pitch, roll, elbow_up, geom)
    if not res.success:
        other = inverse_kinematics(x, y, height, pitch, roll, not elbow_up, geom)
        if other.success:
            return other
    return res


def tool_orientation(
    q: Sequence[float], geom: ArmGeometry = DEFAULT_GEOMETRY
) -> Tuple[float, float, float, float, float]:
    """Joint angles -> (roll, pitch, yaw, reach, height), the inverse of solve_orientation()."""
    x, y, z, pitch = forward_kinematics(q, geom)
    a = q[1] + q[2] + q[3]
    reach = math.hypot(x, y)
    yaw = q[0]
    # If the arm leans BACKWARDS past the base axis, tool0 sits on the far side.
    if geom.L1 * math.sin(q[1]) + geom.L2 * math.sin(q[1] + q[2]) + geom.L3 * math.sin(a) < 0:
        yaw = _wrap(yaw + math.pi)
        pitch = _wrap(math.pi - pitch)
    return _wrap(q[4]), pitch, _wrap(yaw), reach, z
