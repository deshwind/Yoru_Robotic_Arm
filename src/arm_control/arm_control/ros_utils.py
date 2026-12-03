"""Small ROS helpers shared by the arm_control nodes."""

import json
from typing import Optional, Sequence

from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_control.kinematics import GRIPPER_OPEN, JOINT_NAMES

# The arm's JointTrajectoryController (arm_bringup/config/controllers.yaml)
# listens here. Publishing a JointTrajectory makes the arm move.
TRAJECTORY_TOPIC = "/arm_controller/joint_trajectory"
# The grip_controller node listens here (JSON commands) and reports on GRIPPER_STATE_TOPIC.
GRIPPER_COMMAND_TOPIC = "/gripper/command"
GRIPPER_STATE_TOPIC = "/gripper/state"


def to_duration(seconds: float) -> Duration:
    sec = int(seconds)
    return Duration(sec=sec, nanosec=int((seconds - sec) * 1e9))


def single_point_trajectory(q: Sequence[float], seconds: float, names: Optional[Sequence[str]] = None) -> JointTrajectory:
    """
    "Go to joint angles q, arriving `seconds` from now."
    The controller interpolates smoothly from the current position.
    """
    traj = JointTrajectory()
    traj.joint_names = list(names or JOINT_NAMES)
    pt = JointTrajectoryPoint()
    pt.positions = [float(v) for v in q]
    pt.velocities = [0.0] * len(q)
    pt.time_from_start = to_duration(seconds)
    traj.points.append(pt)
    return traj


def gripper_open_cmd(width_mm: float = 2000 * GRIPPER_OPEN) -> String:
    """Open the fingers to `width_mm` between the pads (0 .. 80)."""
    return String(data=json.dumps({"action": "open", "width_mm": float(width_mm)}))


def gripper_grip_cmd(force_n: float) -> String:
    """Close until both pads touch, then hold `force_n` newtons per finger."""
    return String(data=json.dumps({"action": "grip", "force_n": float(force_n)}))


def travel_time(q_from: Sequence[float], q_to: Sequence[float], max_speed: float, min_time: float = 0.3) -> float:
    """Time so that no joint has to move faster than max_speed (rad/s)."""
    if q_from is None:
        return max(min_time, 2.0)
    biggest = max(abs(a - b) for a, b in zip(q_from, q_to))
    return max(min_time, biggest / max_speed)
