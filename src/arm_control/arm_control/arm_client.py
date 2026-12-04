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
    state = arm.grip(force_n=4.0)                  # close gently, hold 4 N
    print(state["force_n"], state["object_width_mm"])

Collision checking (optional): give it a planning.Planner and a function that
updates the planner's world (objects, what's held) before each move:

    arm.planner = Planner()
    arm.world_update = lambda: arm.planner.set_world(obstacles, held)

Joint moves then go round things (or refuse if there's no safe way), and
straight-line moves stop before the arm would hit something.

Every call waits until the motion is finished (sleeps for the planned time,
then checks /joint_states), which keeps scripts easy to read.
Units: metres, radians, newtons, millimetres for the gripper opening.

spin=False: use this when the node is already being spun by an executor in
another thread (like inside web_control); ArmClient then just waits.
"""

import json
import math
import time
from typing import Callable, Optional, Sequence, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_control.kinematics import (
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
    GRIPPER_COMMAND_TOPIC,
    GRIPPER_STATE_TOPIC,
    TRAJECTORY_TOPIC,
    gripper_grip_cmd,
    gripper_open_cmd,
    single_point_trajectory,
    to_duration,
    travel_time,
)

TABLE_HEIGHT = 0.75  # world z of base_link (the table top); see arm.urdf.xacro


class Cancelled(Exception):
    """Raised inside a motion when cancel() was called (e.g. the Stop button)."""


class ArmClient:
    def __init__(self, node: Node, max_speed: float = 1.0, spin: bool = True):
        self.node = node
        self.max_speed = max_speed  # rad/s for the fastest joint
        self.linear_speed = 0.08  # m/s for straight-line moves
        self.spin = spin
        self.q: Optional[list] = None
        self.finger: Optional[float] = None
        self.grip_state: dict = {}
        self._cancelled = False
        self._arm_pub = node.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self._grip_pub = node.create_publisher(String, GRIPPER_COMMAND_TOPIC, 10)
        node.create_subscription(JointState, "/joint_states", self._on_js, 10)
        node.create_subscription(String, GRIPPER_STATE_TOPIC, self._on_grip_state, 10)
        self._state_client = None
        self.planner = None  # planning.Planner: collision checking + paths round things
        self.world_update: Optional[Callable[[], None]] = None
        self.last_error = ""
        self.last_path_points = 0
        self.joint_bias = [0.0] * len(JOINT_NAMES)  # calibration errors (realism.py): 0 = perfect  # waypoints of the last planned joint move (2 = straight there)

    # ------------------------------------------------------------- plumbing
    def _publish(self, traj: JointTrajectory):
        """Send a trajectory. With joint calibration errors (realism.py) the real joints get them added."""
        if any(self.joint_bias):
            for pt in traj.points:
                pt.positions = [float(v + b) for v, b in zip(pt.positions, self.joint_bias)]
        self._arm_pub.publish(traj)

    def _on_js(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            # what the robot believes: the encoders' zero marks are off by joint_bias (realism.py)
            self.q = [pos[n] - b for n, b in zip(JOINT_NAMES, self.joint_bias)]
        if GRIPPER_JOINTS[0] in pos:
            self.finger = pos[GRIPPER_JOINTS[0]]

    def _on_grip_state(self, msg: String):
        try:
            self.grip_state = json.loads(msg.data)
        except ValueError:
            pass

    def cancel(self):
        """Stop: hold the current pose and make the running motion raise Cancelled."""
        self._cancelled = True
        if self.q is not None:
            self._publish(single_point_trajectory(self.q, 0.2))

    def reset_cancel(self):
        self._cancelled = False

    def _check(self):
        if self._cancelled:
            raise Cancelled()

    def sleep(self, seconds: float):
        """Sleep while still processing incoming messages."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._check()
            if self.spin:
                rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))
            else:
                time.sleep(min(0.05, max(0.0, end - time.monotonic())))

    def wait_until_ready(self, timeout: float = 30.0) -> bool:
        """Wait for /joint_states, the arm controller and the grip controller."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (self.q is not None and self._arm_pub.get_subscription_count() > 0
                    and self._grip_pub.get_subscription_count() > 0):
                return True
            self.sleep(0.1)
        return False

    # ---------------------------------------------------------------- arm
    def move_joints(self, q: Sequence[float], seconds: Optional[float] = None, wait: bool = True) -> bool:
        """
        Move to joint angles q. With a planner: straight there if that's clear,
        otherwise along a path round whatever is in the way. Returns False
        (and sets last_error) if there's no safe way.
        """
        self._check()
        path = None
        if self.planner is not None and self.q is not None:
            if self.world_update:
                self.world_update()
            path = self.planner.plan(self.q, q)
            if path is None:
                self.last_error = f"no safe way there: it would hit the {self.planner.last_hit}"
                self.node.get_logger().warn(self.last_error)
                return False
            self.last_path_points = len(path)
        if path is None or len(path) <= 2:
            seconds = seconds or travel_time(self.q, q, self.max_speed, min_time=0.5)
            self._publish(single_point_trajectory(q, seconds))
        else:
            seconds = self._send_path(path)
        if wait:
            self._wait_for(q, seconds)
        return True

    def _send_path(self, path) -> float:
        """Send a path of joint configurations as one trajectory; returns its duration."""
        traj = JointTrajectory()
        traj.joint_names = list(JOINT_NAMES)
        t = 0.0
        for a, b in zip(path, path[1:]):
            t += max(0.4, max(abs(x - y) for x, y in zip(a, b)) / self.max_speed)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in b]
            pt.time_from_start = to_duration(t)
            traj.points.append(pt)
        self._publish(traj)
        return t

    def home(self, seconds: Optional[float] = None):
        self.move_joints(home_joints(), seconds)

    def move_pose(self, x, y, z, roll=0.0, pitch=0.0, yaw=0.0,
                  seconds: Optional[float] = None, straight: bool = False, wait: bool = True,
                  touching=(), allow=()) -> IKResult:
        """
        Move tool0 to a pose (orientation: 0, 0, 0 = gripper pointing down).
        straight=True moves the gripper along a straight line (good for going
        down onto / up away from an object) by solving IK every centimetre.
        touching: extra (x, y) spots where the hand may touch an object on the
        way (e.g. the object it's pushing).
        """
        self._check()
        if not straight or self.q is None:
            res = solve_pose(x, y, z, roll, pitch, yaw, seed=self.q)
            if not res.success:
                self.node.get_logger().error(f"move_pose({x:.3f}, {y:.3f}, {z:.3f}) failed: {res.message}")
                return res
            if not self.move_joints(res.joints, seconds, wait):
                return IKResult(False, res.joints, self.last_error)
            return res

        start = forward_kinematics(self.q)
        p0, p1 = start[:3, 3], np.array([x, y, z])
        r0 = np.array(matrix_to_rpy(start[:3, :3]))
        r1 = np.array([roll, pitch, yaw])
        dr = (r1 - r0 + math.pi) % (2 * math.pi) - math.pi  # shortest way round
        # a step every centimetre, and every 3 degrees of turning (pouring is all turning)
        steps = max(2, int(np.linalg.norm(p1 - p0) / 0.01), int(np.max(np.abs(dr)) / 0.05))
        seconds = seconds or max(0.6, np.linalg.norm(p1 - p0) / self.linear_speed, np.max(np.abs(dr)) / 0.8)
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
        if self.planner is not None:
            if self.world_update:
                self.world_update()
            hit = self.planner.straight_line_blocked([pt.positions for pt in traj.points],
                                                     [tuple(p0[:2]), (x, y), *touching], allow)
            if hit:
                self.last_error = f"the straight path would hit the {hit}"
                self.node.get_logger().warn(self.last_error)
                return IKResult(False, None, self.last_error)
        self._publish(traj)
        if wait:
            self._wait_for(q, seconds)
        return res

    def move_path(self, points, yaw: float = 0.0, speed: float = 0.04, allow=(), wait: bool = True) -> IKResult:
        """
        Follow a path of (x, y, z) points with the gripper pointing down, at
        `speed` m/s, as ONE smooth trajectory (IK every 5 mm along it). For
        drawing. allow: things the hand may touch on the way (e.g. "table").
        """
        self._check()
        if self.q is None or not points:
            return IKResult(False, None, "no joint states yet")
        dense = []
        prev = np.array(forward_kinematics(self.q)[:3, 3])
        for p in points:
            p = np.array(p, float)
            n = max(1, int(np.linalg.norm(p - prev) / 0.005))
            dense += [prev + (p - prev) * k / n for k in range(1, n + 1)]
            prev = p
        traj = JointTrajectory()
        traj.joint_names = list(JOINT_NAMES)
        q, t, last = self.q, 0.0, np.array(forward_kinematics(self.q)[:3, 3])
        qs = []
        for p in dense:
            res = solve_pose(*p, 0.0, 0.0, yaw, seed=q)
            if not res.success:
                return IKResult(False, None, f"can't follow the path there: {res.message}")
            q = res.joints
            qs.append(q)
            t += max(np.linalg.norm(p - last) / speed, 0.02)
            last = p
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start = to_duration(t)
            traj.points.append(pt)
        if self.planner is not None:
            if self.world_update:
                self.world_update()
            for qq in qs:
                hit = self.planner.in_collision(qq, parts_vs_objects=("arm", "forearm", "gripper"), allow=set(allow))
                if hit and hit != "joint limits":
                    self.last_error = f"the path would hit the {hit}"
                    return IKResult(False, None, self.last_error)
        self._publish(traj)
        if wait:
            self._wait_for(q, t)
        return IKResult(True, q, "ok")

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
    def gripper_open(self, width_mm: float = 2000 * GRIPPER_OPEN, wait: bool = True):
        """Open the fingers to width_mm between the pads (0 .. 80)."""
        self._check()
        self._grip_pub.publish(gripper_open_cmd(width_mm))
        if wait:
            self.sleep(0.8)

    def grip(self, force_n: float, timeout: float = 3.0) -> dict:
        """
        Close until both flex sensors feel the object, then hold force_n per finger.
        Returns the gripper state: force_n [left, right], object_width_mm,
        holding (True when both pads press on something), missed (closed on nothing).
        """
        self._check()
        self._grip_pub.publish(gripper_grip_cmd(force_n))
        self.sleep(0.15)
        end = time.monotonic() + timeout
        settled = 0
        while time.monotonic() < end:
            s = self.grip_state
            if s.get("missed"):
                break
            forces = s.get("force_n") or [0, 0]
            if s.get("holding") and min(forces) > 0.7 * force_n:
                settled += 1
                if settled >= 4:  # stable for ~0.2 s
                    break
            else:
                settled = 0
            self.sleep(0.05)
        return dict(self.grip_state)

    def gripper_close(self, force_n: float = 10.0) -> dict:
        return self.grip(force_n)

    def holding_something(self) -> bool:
        return bool(self.grip_state.get("holding"))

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
        if self.spin:
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        else:
            end = time.monotonic() + timeout
            while not fut.done() and time.monotonic() < end:
                time.sleep(0.02)
        res = fut.result() if fut.done() else None
        if res is None or not res.success:
            return None
        p, o = res.state.pose.position, res.state.pose.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        return p.x, p.y, p.z - TABLE_HEIGHT, yaw
