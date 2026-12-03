"""
ArmClient: a small, blocking "move the robot" API for scripts.

    import rclpy
    from rclpy.node import Node
    from arm_control.arm_client import ArmClient

    rclpy.init()
    arm = ArmClient(Node("my_script"))
    arm.wait_until_ready()
    arm.gripper_open()
    arm.move_pose(0.35, 0.0, 0.10)                 # gripper pointing down
    arm.move_pose(0.35, 0.0, 0.03, straight=True)  # straight down
    arm.gripper_close()

Every call waits until the motion is finished (just sleeps for the planned
time and then checks /joint_states), which keeps scripts easy to read.
Units: metres and radians.
"""

import math
import time
from typing import Optional, Sequence, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_control.kinematics import (
    GRIPPER_CLOSED,
    GRIPPER_JOINTS,
    GRIPPER_OPEN,
    JOINT_NAMES,
    IKResult,
    forward_kinematics,
    home_joints,
    matrix_to_rpy,
    solve_pose,
)
from arm_control.ros_utils import (
    GRIPPER_TOPIC,
    TRAJECTORY_TOPIC,
    gripper_trajectory,
    single_point_trajectory,
    to_duration,
    travel_time,
)

TABLE_HEIGHT = 0.75  # world z of base_link (the table top); see arm.urdf.xacro


class ArmClient:
    def __init__(self, node: Node, max_speed: float = 1.0):
        self.node = node
        self.max_speed = max_speed  # rad/s for the fastest joint
        self.q: Optional[list] = None
        self.finger: Optional[float] = None
        self._arm_pub = node.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self._grip_pub = node.create_publisher(JointTrajectory, GRIPPER_TOPIC, 10)
        node.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self._state_client = None

    # ------------------------------------------------------------- plumbing
    def _on_js(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.q = [pos[n] for n in JOINT_NAMES]
        if GRIPPER_JOINTS[0] in pos:
            self.finger = pos[GRIPPER_JOINTS[0]]

    def sleep(self, seconds: float):
        """Sleep while still processing incoming messages."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def wait_until_ready(self, timeout: float = 30.0) -> bool:
        """Wait for /joint_states and both trajectory controllers."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (self.q is not None and self._arm_pub.get_subscription_count() > 0
                    and self._grip_pub.get_subscription_count() > 0):
                return True
            self.sleep(0.1)
        return False

    # ---------------------------------------------------------------- arm
    def move_joints(self, q: Sequence[float], seconds: Optional[float] = None, wait: bool = True):
        seconds = seconds or travel_time(self.q, q, self.max_speed, min_time=0.5)
        self._arm_pub.publish(single_point_trajectory(q, seconds))
        if wait:
            self._wait_for(q, seconds)

    def home(self, seconds: Optional[float] = None):
        self.move_joints(home_joints(), seconds)

    def move_pose(self, x, y, z, roll=0.0, pitch=0.0, yaw=0.0,
                  seconds: Optional[float] = None, straight: bool = False, wait: bool = True) -> IKResult:
        """
        Move tool0 to a pose (orientation: 0, 0, 0 = gripper pointing down).
        straight=True moves the gripper along a straight line (good for going
        down onto / up away from an object) by solving IK every centimetre.
        """
        if not straight or self.q is None:
            res = solve_pose(x, y, z, roll, pitch, yaw, seed=self.q)
            if not res.success:
                self.node.get_logger().error(f"move_pose({x:.3f}, {y:.3f}, {z:.3f}) failed: {res.message}")
                return res
            self.move_joints(res.joints, seconds, wait)
            return res

        start = forward_kinematics(self.q)
        p0, p1 = start[:3, 3], np.array([x, y, z])
        r0 = np.array(matrix_to_rpy(start[:3, :3]))
        r1 = np.array([roll, pitch, yaw])
        dr = (r1 - r0 + math.pi) % (2 * math.pi) - math.pi  # shortest way round
        steps = max(2, int(np.linalg.norm(p1 - p0) / 0.01))
        seconds = seconds or max(0.6, np.linalg.norm(p1 - p0) / 0.08)  # ~8 cm/s
        traj = JointTrajectory()
        traj.joint_names = list(JOINT_NAMES)
        q, res = self.q, None
        for k in range(1, steps + 1):
            a = k / steps
            p = p0 + a * (p1 - p0)
            res = solve_pose(*p, *(r0 + a * dr), seed=q)
            if not res.success:
                self.node.get_logger().error(f"straight move blocked at step {k}/{steps}: {res.message}")
                return res
            q = res.joints
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start = to_duration(seconds * a)
            traj.points.append(pt)
        self._arm_pub.publish(traj)
        if wait:
            self._wait_for(q, seconds)
        return res

    def tool_pose(self) -> Tuple[float, ...]:
        T = forward_kinematics(self.q)
        return (*T[:3, 3], *matrix_to_rpy(T[:3, :3]))

    def _wait_for(self, q, seconds, tol=0.02, extra=1.5):
        self.sleep(seconds)
        end = time.monotonic() + extra
        while time.monotonic() < end:
            if self.q and max(abs(a - b) for a, b in zip(self.q, q)) < tol:
                return True
            self.sleep(0.05)
        return False

    # ------------------------------------------------------------ gripper
    def gripper(self, width: float, seconds: float = 0.6, wait: bool = True):
        """width = distance of EACH finger from the centre (0 .. 0.04 m)."""
        self._grip_pub.publish(gripper_trajectory(width, seconds))
        if wait:
            self.sleep(seconds + 0.4)

    def gripper_open(self):
        self.gripper(GRIPPER_OPEN)

    def gripper_close(self):
        self.gripper(GRIPPER_CLOSED, seconds=0.8)

    def holding_something(self) -> bool:
        """Fingers stopped well short of closed -> something is between them."""
        return self.finger is not None and self.finger > 0.005

    # ------------------------------------------------- Gazebo object poses
    def object_pose(self, name: str, timeout: float = 3.0):
        """(x, y, z, yaw) of a Gazebo model in base_link, or None. Needs the gazebo_ros_state plugin."""
        from gazebo_msgs.srv import GetEntityState

        if self._state_client is None:
            self._state_client = self.node.create_client(GetEntityState, "/gazebo/get_entity_state")
        if not self._state_client.wait_for_service(timeout_sec=timeout):
            self.node.get_logger().error("/gazebo/get_entity_state not available (is Gazebo running?)")
            return None
        fut = self._state_client.call_async(GetEntityState.Request(name=name, reference_frame="world"))
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        res = fut.result()
        if res is None or not res.success:
            return None
        p, o = res.state.pose.position, res.state.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        return p.x, p.y, p.z - TABLE_HEIGHT, yaw
