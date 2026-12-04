"""
grip_controller: a "smart" gripper that knows how hard it is squeezing.

The fingers are driven by FORCE (effort). The flex sensors on the finger pads
(/gripper/flex, newtons) tell us when we touch something and how hard we
press, so the gripper can:

  * close gently until BOTH pads feel contact      (no slamming into a glass)
  * then hold a chosen force, corrected by the     (so an egg gets 3 N,
    flex readings                                    a metal can 15 N)
  * notice when it closed on nothing, or when the force drops (slipping)

While /estop (std_msgs/Bool) is true the gripper keeps its current grip and
ignores commands, so an emergency stop never drops what the arm is holding.

Commands, on /gripper/command (std_msgs/String, JSON):
    {"action": "open", "width_mm": 80}     move fingers to an opening (position control)
    {"action": "grip", "force_n": 4.0}     close and hold 4 N per finger
    {"action": "relax"}                    stop pushing (zero force)

State, on /gripper/state (std_msgs/String, JSON, 20 Hz):
    {"mode", "width_mm", "force_n": [left, right], "target_force_n", "contact",
     "holding", "object_width_mm", "missed", "grasped": "<gazebo model or ''>"}

    ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: '{\\"action\\": \\"grip\\", \\"force_n\\": 3}'}"
    ros2 topic echo /gripper/state
"""

import json
import random
import os
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String

from arm_control.kinematics import GRIPPER_JOINTS, GRIPPER_OPEN

RATE_HZ = 200.0
MAX_FORCE = 20.0  # newtons, the finger motors' limit


class GripController(Node):
    def __init__(self):
        super().__init__("grip_controller")
        self.declare_parameter("kp", 300.0)  # N/m, position mode stiffness
        self.declare_parameter("kd", 6.0)  # N/(m/s)
        self.declare_parameter("approach_force", 2.0)  # N while closing towards an object
        self.declare_parameter("contact_threshold", 0.3)  # N on a pad = "touching"

        self.pos = [GRIPPER_OPEN, GRIPPER_OPEN]
        self.vel = [0.0, 0.0]
        self.force = [0.0, 0.0]
        self.mode = "open"
        self.target = GRIPPER_OPEN  # metres per finger (open mode)
        self.target_force = 0.0
        self.i_term = [0.0, 0.0]
        self.object_width = None
        self.grasped = ""
        self._steps_closed = 0
        self.estop = False  # emergency stop: keep doing what we do now, ignore new commands

        self.cmd_pub = self.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        self.state_pub = self.create_publisher(String, "/gripper/state", 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.create_subscription(Float64MultiArray, "/gripper/flex", self._on_flex, 10)
        # realism.py: noisy finger sensors, on purpose
        self.flex_noise = 0.0
        self.create_subscription(String, "/yoru/realism", self._on_realism,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/gripper/command", self._on_command, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/gripper/grasped", self._on_grasped, latched)
        self.create_subscription(Bool, "/estop", self._on_estop, latched)
        # Only one grip controller may drive the fingers. Each announces itself on
        # a latched topic; a newer one that sees an older one still running quits.
        self.started = time.time()
        self.me = f"{os.getpid()}@{self.started:.3f}"
        self.duplicate = False
        self._owner_pub = self.create_publisher(String, "/gripper/controller_owner", latched)
        self.create_subscription(String, "/gripper/controller_owner", self._on_owner, latched)
        self._owner_pub.publish(String(data=self.me))
        self.create_timer(1.0 / RATE_HZ, self._control)
        self.create_timer(0.05, self._publish_state)
        self.get_logger().info("grip controller ready (commands on /gripper/command)")

    def _on_owner(self, msg: String):
        if msg.data == self.me:
            return
        try:
            other_started = float(msg.data.split("@")[1])
        except (IndexError, ValueError):
            return
        if other_started < self.started and not self.duplicate:
            self.duplicate = True
            self.get_logger().error(
                f"another grip_controller ({msg.data.split('@')[0]}) is already driving the fingers; "
                "this one is stopping so the two don't fight")
        elif other_started > self.started:
            self._owner_pub.publish(String(data=self.me))  # tell the newcomer we're here

    # ------------------------------------------------------------- inputs
    def _on_js(self, msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        for f, name in enumerate(GRIPPER_JOINTS):
            if name in idx:
                i = idx[name]
                self.pos[f] = msg.position[i]
                if msg.velocity:
                    self.vel[f] = msg.velocity[i]

    def _on_flex(self, msg: Float64MultiArray):
        if len(msg.data) >= 2:
            noise = (lambda: random.gauss(0.0, self.flex_noise)) if self.flex_noise else (lambda: 0.0)
            self.force = [max(0.0, float(msg.data[0]) + noise()), max(0.0, float(msg.data[1]) + noise())]

    def _on_realism(self, msg: String):
        try:
            self.flex_noise = float(json.loads(msg.data).get("flex_noise_n", 0.0))
        except (ValueError, AttributeError):
            pass

    def _on_grasped(self, msg: String):
        self.grasped = msg.data

    def _on_estop(self, msg: Bool):
        self.estop = bool(msg.data)
        if self.estop:
            self.get_logger().warn("EMERGENCY STOP: holding the current grip, ignoring commands")

    def _on_command(self, msg: String):
        if self.estop:
            self.get_logger().warn(f"ignored {msg.data!r}: emergency stop is on")
            return
        try:
            cmd = json.loads(msg.data)
            action = cmd.get("action")
            if action == "open":
                width_mm = float(cmd.get("width_mm", 2000 * GRIPPER_OPEN))
                self.target = min(max(width_mm / 2000, 0.0), GRIPPER_OPEN)
                self.mode = "open"
                self.object_width = None
            elif action == "grip":
                self.target_force = min(max(float(cmd.get("force_n", 5.0)), 0.5), MAX_FORCE)
                self.mode = "grip"
                self.i_term = [0.0, 0.0]
                self.object_width = None
                self._steps_closed = 0
            elif action == "relax":
                self.mode = "relax"
            else:
                raise ValueError(f"unknown action {action!r}")
        except (ValueError, TypeError, AttributeError) as e:
            self.get_logger().warn(f"bad gripper command {msg.data!r}: {e}")

    # ------------------------------------------------------------- control
    def _contact(self, f):
        return self.force[f] > self.get_parameter("contact_threshold").value

    def _control(self):
        if not rclpy.ok() or self.duplicate:  # shutting down, or another controller is in charge
            return
        kp = self.get_parameter("kp").value
        kd = self.get_parameter("kd").value
        effort = [0.0, 0.0]
        if self.mode == "open":
            for f in range(2):
                effort[f] = kp * (self.target - self.pos[f]) - kd * self.vel[f]
        elif self.mode == "grip":
            approach = min(self.get_parameter("approach_force").value, self.target_force)
            both = self._contact(0) and self._contact(1)
            if both and self.object_width is None:
                self.object_width = self.pos[0] + self.pos[1]
            for f in range(2):
                if self._contact(f):
                    # Hold the target force; the integral term uses the flex
                    # reading to cancel joint friction and other errors.
                    err = self.target_force - self.force[f]
                    self.i_term[f] = min(max(self.i_term[f] + 2.0 * err / RATE_HZ, -3.0), 3.0)
                    effort[f] = -(self.target_force + self.i_term[f])
                else:
                    # Not touching yet: close gently, and not too fast.
                    effort[f] = -approach - kd * min(self.vel[f], 0.0) * 0.5
            self._steps_closed = self._steps_closed + 1 if max(self.pos) < 0.002 else 0
        effort = [min(max(e, -MAX_FORCE), MAX_FORCE) for e in effort]
        self.cmd_pub.publish(Float64MultiArray(data=effort))

    # ------------------------------------------------------------- state
    def _publish_state(self):
        if self.duplicate:
            return
        contact = self._contact(0) and self._contact(1)
        state = {
            "mode": self.mode,
            "width_mm": round(1000 * (self.pos[0] + self.pos[1]), 1),
            "force_n": [round(v, 2) for v in self.force],
            "target_force_n": self.target_force if self.mode == "grip" else 0.0,
            "contact": contact,
            "holding": self.mode == "grip" and contact,
            "object_width_mm": round(1000 * self.object_width, 1) if self.object_width else None,
            "missed": self.mode == "grip" and self._steps_closed > RATE_HZ * 0.3,
            "grasped": self.grasped,
            "estop": self.estop,
        }
        self.state_pub.publish(String(data=json.dumps(state)))


def main():
    rclpy.init()
    node = GripController()
    try:
        while rclpy.ok() and not node.duplicate:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # a timer firing while ROS shuts down; only a real error if ROS is still up
        if rclpy.ok():
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
