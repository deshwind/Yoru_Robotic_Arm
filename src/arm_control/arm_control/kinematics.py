"""
Forward and inverse kinematics for learn_arm (6 joints + parallel gripper).

Pure Python + numpy (no ROS), so you can play with it directly:

    cd ~/robotic_arm/src/arm_control
    python3 -c "from arm_control.kinematics import *; print(solve_pose(0.35, 0, 0.15, 0, 0, 0))"

------------------------------------------------------------------------------
THE BIG IDEA
------------------------------------------------------------------------------
Forward kinematics (FK):  joint angles -> where is the gripper, and which way does it face?
Inverse kinematics (IK):  wanted gripper pose -> which joint angles?

FK is just multiplying 4x4 transforms down the chain:

    T_tool = T(origin1) R(axis1, q1) T(origin2) R(axis2, q2) ... T(tool offset)

With 6 joints we can choose all SIX numbers of the gripper pose: x, y, z
(position) and roll, pitch, yaw (orientation). There is no neat triangle
trick for that like the old 5-joint arm had, so IK is solved NUMERICALLY:

    repeat:
        error  = (target pose) - (current pose)            6 numbers
        J      = Jacobian: how each joint moves the tool   6x6 matrix
        dq     = J^T (J J^T + lambda^2 I)^-1 error         "damped least squares"
        q     += dq
    until the error is tiny

The damping (lambda) keeps steps sane near singular poses, e.g. when the
arm is stretched out straight and can't move any further outward.
------------------------------------------------------------------------------

Orientation convention used everywhere (web UI, goto, ik_node):
  roll = pitch = yaw = 0  ->  gripper points STRAIGHT DOWN, fingers open along Y.
  yaw   + : twist the gripper counter-clockwise (seen from above)
  pitch + : tilt the fingertips FORWARD (+X); 90 = pointing straight ahead
  roll  + : tilt the fingertips LEFT (+Y)
  i.e.  R_tool = Rz(yaw) . Ry(-pitch) . Rx(roll) . R_down
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Robot description (MUST match arm_description/urdf/arm.urdf.xacro; a unit
# test checks it)
# ---------------------------------------------------------------------------
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
GRIPPER_JOINTS = ["left_finger_joint", "right_finger_joint"]
GRIPPER_OPEN = 0.04  # metres per finger (8 cm between the pads)
GRIPPER_CLOSED = 0.0


@dataclass(frozen=True)
class JointSpec:
    name: str
    origin: Tuple[float, float, float]  # from the parent joint, at q = 0
    axis: Tuple[float, float, float]
    lower: float
    upper: float


CHAIN: List[JointSpec] = [
    JointSpec("joint1", (0, 0, 0.10), (0, 0, 1), -3.1, 3.1),  # base yaw
    JointSpec("joint2", (0, 0, 0.10), (0, 1, 0), -2.1, 2.1),  # shoulder
    JointSpec("joint3", (0, 0, 0.28), (0, 1, 0), -2.6, 2.6),  # elbow
    JointSpec("joint4", (0, 0, 0.24), (0, 1, 0), -2.6, 2.6),  # wrist 1
    JointSpec("joint5", (0, 0, 0.075), (1, 0, 0), -2.6, 2.6),  # wrist 2
    JointSpec("joint6", (0, 0, 0.075), (0, 0, 1), -3.1, 3.1),  # wrist 3
]
FLANGE = 0.020  # joint6 -> gripper mount
TCP = 0.087  # gripper mount -> tool0
TOOL_OFFSET = (0.0, 0.0, FLANGE + TCP)  # joint6 frame -> tool0
LIMITS = [(j.lower, j.upper) for j in CHAIN]

# "Pointing straight down" orientation: tool Z = -world Z (the arm bent forward by 180 deg).
R_DOWN = np.diag([-1.0, 1.0, -1.0])

# A comfortable starting pose: gripper pointing down, 35 cm in front, 25 cm up.
HOME_POSE = (0.35, 0.0, 0.25, 0.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# Small rotation helpers
# ---------------------------------------------------------------------------
def rot_axis(axis: Sequence[float], angle: float) -> np.ndarray:
    """Rotation matrix for `angle` radians about a unit axis (Rodrigues' formula)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def rot_x(a):
    return rot_axis((1, 0, 0), a)


def rot_y(a):
    return rot_axis((0, 1, 0), a)


def rot_z(a):
    return rot_axis((0, 0, 1), a)


def rot_log(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> rotation vector (axis * angle). Inverse of rot_axis."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    angle = math.acos(c)
    vee = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if angle < 1e-6:
        return 0.5 * vee
    if math.pi - angle < 1e-4:  # ~180 deg: sin(angle) ~ 0, get the axis from the diagonal
        k = int(np.argmax(np.diag(R)))
        axis = np.zeros(3)
        axis[k] = math.sqrt(max((R[k, k] + 1) / 2, 0.0))
        for j in range(3):
            if j != k:
                axis[j] = (R[k, j] + R[j, k]) / (4 * axis[k])
        return angle * axis / np.linalg.norm(axis)
    return angle / (2 * math.sin(angle)) * vee


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Gripper orientation (see module docstring) -> rotation matrix."""
    return rot_z(yaw) @ rot_y(-pitch) @ rot_x(roll) @ R_DOWN


def matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """Rotation matrix -> (roll, pitch, yaw), the inverse of rpy_to_matrix()."""
    M = R @ R_DOWN.T  # = Rz(yaw) Ry(-pitch) Rx(roll)
    pitch = math.asin(max(-1.0, min(1.0, M[2, 0])))
    if abs(M[2, 0]) > 1 - 1e-9:
        # Gimbal lock (gripper pointing straight forward/back): roll and yaw
        # turn about the same axis, so report it all as yaw.
        return 0.0, pitch, math.atan2(-M[0, 1], M[1, 1])
    return math.atan2(M[2, 1], M[2, 2]), pitch, math.atan2(M[1, 0], M[0, 0])


def pose_to_matrix(x, y, z, roll, pitch, yaw) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_matrix(roll, pitch, yaw)
    T[:3, 3] = (x, y, z)
    return T


# ---------------------------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------------------------
def joint_frames(q: Sequence[float]) -> List[np.ndarray]:
    """
    4x4 pose of every link frame (link1..link6) and finally tool0, in base_link.
    frames[i][:3, 3] is where joint i+1 sits; frames[i][:3, :3] @ axis is its axis.
    """
    T = np.eye(4)
    frames = []
    for spec, angle in zip(CHAIN, q):
        step = np.eye(4)
        step[:3, :3] = rot_axis(spec.axis, angle)
        step[:3, 3] = spec.origin
        T = T @ step
        frames.append(T)
    tool = np.eye(4)
    tool[:3, 3] = TOOL_OFFSET
    frames.append(T @ tool)
    return frames


def forward_kinematics(q: Sequence[float]) -> np.ndarray:
    """Joint angles -> 4x4 pose of tool0 in base_link."""
    return joint_frames(q)[-1]


def tool_pose(q: Sequence[float]) -> Tuple[float, float, float, float, float, float]:
    """Joint angles -> (x, y, z, roll, pitch, yaw) of tool0."""
    T = forward_kinematics(q)
    return (*T[:3, 3], *matrix_to_rpy(T[:3, :3]))


def jacobian(q: Sequence[float], frames: Optional[List[np.ndarray]] = None) -> np.ndarray:
    """
    6x6 geometric Jacobian at tool0: column i = how the tool moves (linear,
    angular) per rad/s of joint i. For a revolute joint with world axis z_i at
    point p_i:   linear = z_i x (p_tool - p_i),   angular = z_i.
    """
    if frames is None:
        frames = joint_frames(q)
    p_tool = frames[-1][:3, 3]
    J = np.zeros((6, len(CHAIN)))
    for i, spec in enumerate(CHAIN):
        z = frames[i][:3, :3] @ np.asarray(spec.axis, float)
        J[:3, i] = np.cross(z, p_tool - frames[i][:3, 3])
        J[3:, i] = z
    return J


# ---------------------------------------------------------------------------
# Inverse kinematics
# ---------------------------------------------------------------------------
@dataclass
class IKResult:
    success: bool
    joints: Optional[List[float]] = None  # radians, JOINT_NAMES order
    message: str = ""
    position_error: float = float("inf")  # metres
    rotation_error: float = float("inf")  # radians


def _pose_error(T_now, T_goal, position_only):
    dp = T_goal[:3, 3] - T_now[:3, 3]
    if position_only:
        return dp, np.zeros(3)
    return dp, rot_log(T_goal[:3, :3] @ T_now[:3, :3].T)


def _solve_from(seed, T_goal, position_only, max_iter, tol_pos, tol_rot):
    q = np.asarray(clamp_to_limits(seed))
    damping = 0.03
    best_err, stalled = float("inf"), 0
    for _ in range(max_iter):
        frames = joint_frames(q)
        dp, dr = _pose_error(frames[-1], T_goal, position_only)
        ep, er = np.linalg.norm(dp), np.linalg.norm(dr)
        if ep < tol_pos and er < tol_rot:
            break
        # give up on this seed if it stopped improving (stuck at a joint limit
        # or the target is out of reach)
        err_now = ep + 0.1 * er
        if err_now < best_err * 0.995:
            best_err, stalled = err_now, 0
        else:
            stalled += 1
            if stalled > 12:
                break
        J = jacobian(q, frames)
        if position_only:
            J, err = J[:3], dp
        else:
            err = np.concatenate([dp, dr])
        dq = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(len(err)), err)
        biggest = np.max(np.abs(dq))
        if biggest > 0.4:  # don't jump more than ~23 deg per iteration
            dq *= 0.4 / biggest
        q = np.asarray(clamp_to_limits(q + dq))
    dp, dr = _pose_error(forward_kinematics(q), T_goal, position_only)
    return list(map(float, q)), float(np.linalg.norm(dp)), float(np.linalg.norm(dr))


def inverse_kinematics(
    T_goal: np.ndarray,
    seed: Optional[Sequence[float]] = None,
    position_only: bool = False,
    max_iter: int = 100,
    tol_pos: float = 1e-4,
    tol_rot: float = 1e-3,
) -> IKResult:
    """
    4x4 tool0 goal (in base_link) -> joint angles.

    seed: where to start searching, normally the CURRENT joint angles. IK has
          many answers (elbow up/down, wrist flipped...); starting from the
          current pose finds the one closest to it, so the arm doesn't flail.
    position_only: ignore orientation (only x, y, z matter).
    """
    x, y, _ = T_goal[:3, 3]
    heading = math.atan2(y, x) if math.hypot(x, y) > 1e-3 else 0.0
    seeds = []
    if seed is not None:
        seeds.append(list(seed))
    # a few typical arm shapes, facing the target
    for elbow in (1.0, -1.0):
        seeds.append([heading, 0.3 * elbow, 1.4 * elbow, 1.3 * elbow, 0.0, 0.0])
    seeds.append([heading, 0.8, 0.9, 0.5, 0.0, 0.0])
    rng = np.random.default_rng(7)
    seeds += [list(rng.uniform([lo for lo, _ in LIMITS], [hi for _, hi in LIMITS])) for _ in range(5)]

    best = None
    for s in seeds:
        q, ep, er = _solve_from(s, T_goal, position_only, max_iter, tol_pos, tol_rot)
        ok = ep < tol_pos * 10 and (position_only or er < tol_rot * 10)
        if ok:
            return IKResult(True, q, "ok", ep, er)
        score = ep + 0.1 * er
        if best is None or score < best[0]:
            best = (score, q, ep, er)

    _, q, ep, er = best
    if ep > tol_pos * 10:
        msg = f"out of reach: the gripper gets within {ep * 100:.1f} cm of that point"
    else:
        msg = f"can't reach that orientation here (off by {math.degrees(er):.0f} deg)"
    return IKResult(False, q, msg, ep, er)


def solve_pose(x, y, z, roll=0.0, pitch=0.0, yaw=0.0, seed=None) -> IKResult:
    """Convenience: IK for a position + (roll, pitch, yaw) in radians."""
    return inverse_kinematics(pose_to_matrix(x, y, z, roll, pitch, yaw), seed=seed)


def home_joints() -> List[float]:
    """Joint angles of HOME_POSE (gripper down, in front of the robot)."""
    res = solve_pose(*HOME_POSE, seed=[0.0, 0.3, 1.4, 1.44, 0.0, 0.0])
    assert res.success, res.message
    return res.joints


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def wrap(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def limit_violations(q: Sequence[float]) -> List[str]:
    out = []
    for name, val, (lo, hi) in zip(JOINT_NAMES, q, LIMITS):
        if val < lo - 1e-9 or val > hi + 1e-9:
            out.append(f"{name}={math.degrees(val):.1f}deg not in [{math.degrees(lo):.0f}, {math.degrees(hi):.0f}]")
    return out


def clamp_to_limits(q: Sequence[float]) -> List[float]:
    return [min(max(float(v), lo), hi) for v, (lo, hi) in zip(q, LIMITS)]


# ---------------------------------------------------------------------------
# Wrist camera (must match camera_mount / camera_optical_joint in the URDF)
# ---------------------------------------------------------------------------
CAMERA_MOUNT = (0.055, 0.0, 0.022)  # gripper mount -> camera_link (fingertips out of view)
CAMERA_LENS = 0.012  # camera_link -> optical frame, along +Z
SCAN_POSE = (0.336, 0.0, 0.33, 0.0, 0.0, 0.0)  # camera ~40 cm above (0.28, 0): sees x 0.06-0.50, y +-0.29 (further out: out of reach)


def camera_pose(q: Sequence[float]) -> np.ndarray:
    """
    4x4 pose of camera_optical_frame in base_link (ROS camera convention:
    x = image right, y = image down, z = straight out of the lens).
    """
    T = joint_frames(q)[len(CHAIN) - 1]  # link6
    mount = np.eye(4)
    mount[:3, 3] = (CAMERA_MOUNT[0], CAMERA_MOUNT[1], FLANGE + CAMERA_MOUNT[2] + CAMERA_LENS)
    optical = np.eye(4)
    optical[:3, :3] = rot_z(-math.pi / 2)
    return T @ mount @ optical
