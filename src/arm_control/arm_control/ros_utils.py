"""Small ROS helpers shared by the arm_control nodes."""

from typing import Sequence

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_control.kinematics import JOINT_NAMES

# The JointTrajectoryController (configured in arm_bringup/config/controllers.yaml)
# listens on this topic. Publishing a JointTrajectory here makes the arm move.
TRAJECTORY_TOPIC = "/arm_controller/joint_trajectory"


def to_duration(seconds: float) -> Duration:
    sec = int(seconds)
    return Duration(sec=sec, nanosec=int((seconds - sec) * 1e9))


def single_point_trajectory(q: Sequence[float], seconds: float) -> JointTrajectory:
    """
    "Go to joint angles q, arriving `seconds` from now."
    The controller interpolates smoothly from the current position.
    """
    traj = JointTrajectory()
    traj.joint_names = list(JOINT_NAMES)
    pt = JointTrajectoryPoint()
    pt.positions = [float(v) for v in q]
    pt.velocities = [0.0] * len(q)
    pt.time_from_start = to_duration(seconds)
    traj.points.append(pt)
    return traj


def travel_time(q_from: Sequence[float], q_to: Sequence[float], max_speed: float, min_time: float = 0.3) -> float:
    """Time so that no joint has to move faster than max_speed (rad/s)."""
    if q_from is None:
        return max(min_time, 2.0)
    biggest = max(abs(a - b) for a, b in zip(q_from, q_to))
    return max(min_time, biggest / max_speed)
