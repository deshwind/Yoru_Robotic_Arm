"""
ik_node: move the arm by telling it WHERE the gripper should be and which way it should face.

Ways to give it a target:
  1. Drag the 3D marker in RViz: arrows move it, rings rotate it.
     Green marker = reachable, red = unreachable.
  2. Publish a full pose (position + orientation) in base_link:
       ros2 topic pub --once /ik_target_pose geometry_msgs/msg/PoseStamped \
         "{header: {frame_id: base_link}, pose: {position: {x: 0.35, y: 0.0, z: 0.15},
           orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}"
  3. Publish just a point; the gripper then points straight down:
       ros2 topic pub --once /ik_target geometry_msgs/msg/PointStamped \
         "{header: {frame_id: base_link}, point: {x: 0.3, y: 0.0, z: 0.15}}"

For each target it runs inverse_kinematics() (see kinematics.py), starting
from the current joint angles, and sends the result to the arm controller.

Parameters:
  max_joint_speed (float, rad/s, default 1.0)
  follow_while_dragging (bool, default true)
"""

import math
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Pose, PoseStamped
from interactive_markers import InteractiveMarkerServer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import (
    InteractiveMarker,
    InteractiveMarkerControl,
    InteractiveMarkerFeedback,
    Marker,
)

from arm_control.kinematics import (
    HOME_POSE,
    JOINT_NAMES,
    R_DOWN,
    inverse_kinematics,
    matrix_to_rpy,
    pose_to_matrix,
)
from arm_control.ros_utils import TRAJECTORY_TOPIC, single_point_trajectory, travel_time

MARKER_NAME = "ik_target"
WORLD_FRAMES = ("", "base_link", "table")


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R: np.ndarray):
    """Rotation matrix -> (x, y, z, w)."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = math.copysign(x, R[2, 1] - R[1, 2])
    y = math.copysign(y, R[0, 2] - R[2, 0])
    z = math.copysign(z, R[1, 0] - R[0, 1])
    return x, y, z, w


def pose_msg_to_matrix(p: Pose) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_matrix(p.orientation)
    T[:3, 3] = (p.position.x, p.position.y, p.position.z)
    return T


class IKNode(Node):
    def __init__(self):
        super().__init__("ik_node")
        self.declare_parameter("max_joint_speed", 1.0)
        self.declare_parameter("follow_while_dragging", True)

        self.current_q = None  # latest joint angles from /joint_states
        self._last_drag_solve = 0.0
        self._last_reachable = None

        self.traj_pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(PointStamped, "/ik_target", self._on_point_topic, 10)
        self.create_subscription(PoseStamped, "/ik_target_pose", self._on_pose_topic, 10)

        self.server = InteractiveMarkerServer(self, "ik_marker")
        self._make_marker(pose_to_matrix(*HOME_POSE))

        self.get_logger().info(
            "IK node ready. Drag/rotate the marker in RViz, or publish on /ik_target_pose (PoseStamped) "
            "or /ik_target (PointStamped, gripper pointing down)."
        )

    # ------------------------------------------------------------------ inputs
    def _on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.current_q = [pos[n] for n in JOINT_NAMES]

    def _check_frame(self, frame_id):
        if frame_id not in WORLD_FRAMES:
            self.get_logger().warn(f"target frame '{frame_id}' ignored; treating the target as base_link coordinates")

    def _on_point_topic(self, msg: PointStamped):
        self._check_frame(msg.header.frame_id)
        T = np.eye(4)
        T[:3, :3] = R_DOWN
        T[:3, 3] = (msg.point.x, msg.point.y, msg.point.z)
        self._goto_and_show(T)

    def _on_pose_topic(self, msg: PoseStamped):
        self._check_frame(msg.header.frame_id)
        self._goto_and_show(pose_msg_to_matrix(msg.pose))

    def _goto_and_show(self, T):
        ok = self.solve_and_move(T)
        self.server.setPose(MARKER_NAME, self._pose_msg(T))
        self._set_marker_color(ok)
        self.server.applyChanges()

    def _on_marker_feedback(self, fb: InteractiveMarkerFeedback):
        T = pose_msg_to_matrix(fb.pose)
        if fb.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            # While dragging: follow live, but at most ~7 times/second
            if not self.get_parameter("follow_while_dragging").value:
                return
            now = time.monotonic()
            if now - self._last_drag_solve < 0.15:
                return
            self._last_drag_solve = now
            self.solve_and_move(T, quiet=True)
        elif fb.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            ok = self.solve_and_move(T)
            self._set_marker_color(ok)
            self.server.applyChanges()

    # ------------------------------------------------------------------ core
    def solve_and_move(self, T, quiet=False) -> bool:
        res = inverse_kinematics(T, seed=self.current_q)
        x, y, z = T[:3, 3]
        rpy = ", ".join(f"{math.degrees(a):.0f}" for a in matrix_to_rpy(T[:3, :3]))
        if not res.success:
            if not quiet or self._last_reachable is not False:
                self.get_logger().warn(f"target ({x:.3f}, {y:.3f}, {z:.3f}) rpy=({rpy}) -> {res.message}")
            self._last_reachable = False
            return False

        self._last_reachable = True
        seconds = travel_time(self.current_q, res.joints, self.get_parameter("max_joint_speed").value)
        if quiet:
            seconds = min(seconds, 0.4)  # keep up with the mouse
        self.traj_pub.publish(single_point_trajectory(res.joints, seconds))

        if not quiet:
            degs = ", ".join(f"{math.degrees(a):6.1f}" for a in res.joints)
            self.get_logger().info(f"target ({x:.3f}, {y:.3f}, {z:.3f}) rpy=({rpy}) -> [{degs}] in {seconds:.1f}s")
        return True

    # ------------------------------------------------------------------ marker
    @staticmethod
    def _pose_msg(T) -> Pose:
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(v) for v in T[:3, 3])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = matrix_to_quat(T[:3, :3])
        return p

    def _make_marker(self, T):
        im = InteractiveMarker()
        im.header.frame_id = "base_link"
        im.name = MARKER_NAME
        im.description = "IK target (drag / rotate me)"
        im.scale = 0.15
        im.pose = self._pose_msg(T)

        # A small gripper-direction arrow you can also drag freely in 3D
        arrow = Marker()
        arrow.type = Marker.ARROW
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.06, 0.012, 0.012
        # the arrow points along marker X; turn it to show the gripper's approach (+Z)
        arrow.pose.orientation.y, arrow.pose.orientation.w = -math.sqrt(0.5), math.sqrt(0.5)
        arrow.pose.position.z = -0.06
        self._color(arrow, True)
        ball = InteractiveMarkerControl()
        ball.always_visible = True
        ball.interaction_mode = InteractiveMarkerControl.MOVE_3D
        ball.markers.append(arrow)
        im.controls.append(ball)

        # One arrow (move) and one ring (rotate) per axis
        for name, (w, ax, ay, az) in {
            "x": (1.0, 1.0, 0.0, 0.0),
            "y": (1.0, 0.0, 0.0, 1.0),  # quaternion that rotates X onto Y
            "z": (1.0, 0.0, 1.0, 0.0),  # quaternion that rotates X onto Z
        }.items():
            for mode, prefix in ((InteractiveMarkerControl.MOVE_AXIS, "move_"),
                                 (InteractiveMarkerControl.ROTATE_AXIS, "rotate_")):
                c = InteractiveMarkerControl()
                c.name = prefix + name
                c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = w, ax, ay, az
                c.interaction_mode = mode
                im.controls.append(c)

        self.server.insert(im, feedback_callback=self._on_marker_feedback)
        self.server.applyChanges()

    def _set_marker_color(self, reachable: bool):
        current = self.server.get(MARKER_NAME)
        if current is None:
            return
        self._color(current.controls[0].markers[0], reachable)
        self.server.insert(current, feedback_callback=self._on_marker_feedback)

    @staticmethod
    def _color(marker: Marker, reachable: bool):
        marker.color.a = 0.9
        marker.color.r, marker.color.g, marker.color.b = (0.1, 0.9, 0.2) if reachable else (0.95, 0.1, 0.1)


def main():
    rclpy.init()
    node = IKNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # `ros2 launch` forwards Ctrl+C on top of the terminal's own SIGINT;
        # ignore the second one so cleanup can't be interrupted halfway.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
