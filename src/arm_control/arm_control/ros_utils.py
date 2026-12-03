"""Small ROS helpers shared by the arm_control nodes."""

from typing import Optional, Sequence

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_control.kinematics import GRIPPER_JOINTS, GRIPPER_OPEN, JOINT_NAMES

# The JointTrajectoryControllers (configured in arm_bringup/config/controllers.yaml)
# listen on these topics. Publishing a JointTrajectory here makes things move.
TRAJECTORY_TOPIC = "/arm_controller/joint_trajectory"
GRIPPER_TOPIC = "/gripper_controller/joint_trajectory"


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


def gripper_trajectory(width: float, seconds: float = 0.6) -> JointTrajectory:
    """
    Open the gripper so each finger is `width` metres from the centre
    (0 = closed, GRIPPER_OPEN = fully open). Closing on an object leaves the
    fingers short of their target, and the controller keeps squeezing.
    """
    w = min(max(float(width), 0.0), GRIPPER_OPEN)
    return single_point_trajectory([w, w], seconds, GRIPPER_JOINTS)


def travel_time(q_from: Sequence[float], q_to: Sequence[float], max_speed: float, min_time: float = 0.3) -> float:
    """Time so that no joint has to move faster than max_speed (rad/s)."""
    if q_from is None:
        return max(min_time, 2.0)
    biggest = max(abs(a - b) for a, b in zip(q_from, q_to))
    return max(min_time, biggest / max_speed)
