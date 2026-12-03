"""
ik_node: move the arm by telling it WHERE the gripper should go.

Two ways to give it a target:
  1. Drag the 3D marker in RViz (the arrows/sphere at the gripper tip).
     Green marker = reachable, red = unreachable.
  2. Publish a point:
       ros2 topic pub --once /ik_target geometry_msgs/msg/PointStamped \
         "{header: {frame_id: base_link}, point: {x: 0.3, y: 0.0, z: 0.15}}"

For each target it runs inverse_kinematics() (see kinematics.py) and sends
the resulting joint angles to the arm controller.

Parameters:
  auto_pitch (bool, default true)   pick the gripper angle automatically
  pitch_deg  (float, default -90)   gripper angle when auto_pitch is false
                                    (-90 = pointing down, 0 = horizontal)
  elbow_up   (bool, default true)
  max_joint_speed (float, rad/s, default 1.0)
  follow_while_dragging (bool, default true)
"""

import math
import signal
import time

import rclpy
from geometry_msgs.msg import Point, PointStamped, Pose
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

from arm_control.kinematics import JOINT_NAMES, inverse_kinematics
from arm_control.ros_utils import TRAJECTORY_TOPIC, single_point_trajectory, travel_time

MARKER_NAME = "ik_target"
START_POINT = (0.30, 0.0, 0.20)


class IKNode(Node):
    def __init__(self):
        super().__init__("ik_node")
        self.declare_parameter("auto_pitch", True)
        self.declare_parameter("pitch_deg", -90.0)
        self.declare_parameter("elbow_up", True)
        self.declare_parameter("max_joint_speed", 1.0)
        self.declare_parameter("follow_while_dragging", True)

        self.current_q = None  # latest joint angles from /joint_states
        self._last_drag_solve = 0.0
        self._last_reachable = None

        self.traj_pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(PointStamped, "/ik_target", self._on_target_topic, 10)

        self.server = InteractiveMarkerServer(self, "ik_marker")
        self._make_marker(Point(x=START_POINT[0], y=START_POINT[1], z=START_POINT[2]), reachable=True)

        self.get_logger().info(
            "IK node ready. Drag the marker in RViz, or publish a geometry_msgs/PointStamped on /ik_target."
        )

    # ------------------------------------------------------------------ inputs
    def _on_joint_states(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.current_q = [pos[n] for n in JOINT_NAMES]

    def _on_target_topic(self, msg: PointStamped):
        if msg.header.frame_id not in ("", "base_link", "world"):
            self.get_logger().warn(
                f"target frame '{msg.header.frame_id}' ignored; treating the point as base_link coordinates"
            )
        p = msg.point
        ok = self.solve_and_move(p.x, p.y, p.z)
        # move the RViz marker to the requested point as well
        pose = Pose()
        pose.position = p
        pose.orientation.w = 1.0
        self.server.setPose(MARKER_NAME, pose)
        self._set_marker_color(ok)
        self.server.applyChanges()

    def _on_marker_feedback(self, fb: InteractiveMarkerFeedback):
        p = fb.pose.position
        if fb.event_type == InteractiveMarkerFeedback.POSE_UPDATE:
            # While dragging: follow live, but at most ~7 times/second
            if not self.get_parameter("follow_while_dragging").value:
                return
            now = time.monotonic()
            if now - self._last_drag_solve < 0.15:
                return
            self._last_drag_solve = now
            self.solve_and_move(p.x, p.y, p.z, quiet=True)
        elif fb.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            ok = self.solve_and_move(p.x, p.y, p.z)
            self._set_marker_color(ok)
            self.server.applyChanges()

    # ------------------------------------------------------------------ core
    def solve_and_move(self, x, y, z, quiet=False) -> bool:
        pitch = None if self.get_parameter("auto_pitch").value else math.radians(
            self.get_parameter("pitch_deg").value
        )
        res = inverse_kinematics(x, y, z, pitch=pitch, elbow_up=self.get_parameter("elbow_up").value)

        if not res.success:
            if not quiet or self._last_reachable is not False:
                self.get_logger().warn(f"target ({x:.3f}, {y:.3f}, {z:.3f}) -> {res.message}")
            self._last_reachable = False
            return False

        self._last_reachable = True
        seconds = travel_time(self.current_q, res.joints, self.get_parameter("max_joint_speed").value)
        if quiet:
            seconds = min(seconds, 0.4)  # keep up with the mouse
        self.traj_pub.publish(single_point_trajectory(res.joints, seconds))

        if not quiet:
            degs = ", ".join(f"{n}={math.degrees(a):6.1f}" for n, a in zip(JOINT_NAMES, res.joints))
            self.get_logger().info(
                f"target ({x:.3f}, {y:.3f}, {z:.3f}) pitch={math.degrees(res.pitch):.0f}deg -> [{degs}] in {seconds:.1f}s"
            )
        return True

    # ------------------------------------------------------------------ marker
    def _make_marker(self, position: Point, reachable: bool):
        im = InteractiveMarker()
        im.header.frame_id = "base_link"
        im.name = MARKER_NAME
        im.description = "IK target (drag me)"
        im.scale = 0.12
        im.pose.position = position
        im.pose.orientation.w = 1.0

        # A sphere you can drag freely in 3D
        sphere = Marker()
        sphere.type = Marker.SPHERE
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.035
        self._color(sphere, reachable)
        ball = InteractiveMarkerControl()
        ball.always_visible = True
        ball.interaction_mode = InteractiveMarkerControl.MOVE_3D
        ball.markers.append(sphere)
        im.controls.append(ball)

        # Arrows that move along exactly one axis each (easier than free 3D)
        for name, (w, ax, ay, az) in {
            "move_x": (1.0, 1.0, 0.0, 0.0),
            "move_y": (1.0, 0.0, 0.0, 1.0),  # quaternion that rotates X onto Y
            "move_z": (1.0, 0.0, 1.0, 0.0),  # quaternion that rotates X onto Z
        }.items():
            c = InteractiveMarkerControl()
            c.name = name
            c.orientation.w, c.orientation.x, c.orientation.y, c.orientation.z = w, ax, ay, az
            c.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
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
