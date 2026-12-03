"""
joint_sliders: a small window with one slider per joint.

It also shows FORWARD KINEMATICS live: as you move the sliders, it prints
where the gripper (tool0) is in x/y/z and which way it faces (roll/pitch/yaw).
Try to predict the numbers before you look!

Two modes (ROS parameter `mode`):
  controller   (default) send the slider angles to the Gazebo arm controller
  joint_states           publish /joint_states directly (RViz-only, no physics)
"""

import math
import signal
import threading
import tkinter as tk

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from arm_control.kinematics import (
    GRIPPER_JOINTS,
    GRIPPER_OPEN,
    JOINT_NAMES,
    LIMITS,
    home_joints,
    tool_pose,
)
from arm_control.ros_utils import (
    GRIPPER_COMMAND_TOPIC,
    TRAJECTORY_TOPIC,
    gripper_open_cmd,
    single_point_trajectory,
)

LABELS = {
    "joint1": "joint1  base yaw",
    "joint2": "joint2  shoulder",
    "joint3": "joint3  elbow",
    "joint4": "joint4  wrist 1",
    "joint5": "joint5  wrist 2",
    "joint6": "joint6  wrist 3",
}


class SliderNode(Node):
    def __init__(self):
        super().__init__("joint_sliders")
        self.declare_parameter("mode", "controller")
        self.mode = self.get_parameter("mode").value
        self.q = [0.0] * len(JOINT_NAMES)
        self.grip = GRIPPER_OPEN  # metres per finger
        self.dirty = False
        self.grip_dirty = False
        self.lock = threading.Lock()

        if self.mode == "joint_states":
            self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
            self.create_timer(0.05, self._publish_joint_states)  # 20 Hz
        else:
            self.traj_pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
            self.grip_pub = self.create_publisher(String, GRIPPER_COMMAND_TOPIC, 10)
            self.create_timer(0.1, self._send_if_changed)  # max 10 commands/s
        self.get_logger().info(f"joint_sliders running in '{self.mode}' mode")

    def set_q(self, q, grip):
        with self.lock:
            self.dirty |= list(q) != self.q
            self.grip_dirty |= grip != self.grip
            self.q, self.grip = list(q), grip

    def _publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES) + list(GRIPPER_JOINTS)
        with self.lock:
            msg.position = list(self.q) + [self.grip, self.grip]
        self.js_pub.publish(msg)

    def _send_if_changed(self):
        with self.lock:
            send_arm, send_grip = self.dirty, self.grip_dirty
            self.dirty = self.grip_dirty = False
            q, grip = list(self.q), self.grip
        if send_arm:
            self.traj_pub.publish(single_point_trajectory(q, 0.3))
        if send_grip:
            self.grip_pub.publish(gripper_open_cmd(2000 * grip))


class SliderWindow:
    def __init__(self, node: SliderNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title(f"learn_arm joints ({node.mode})")
        self.vars = []

        home = [math.degrees(a) for a in home_joints()]
        for row, (name, (lo, hi)) in enumerate(zip(JOINT_NAMES, LIMITS)):
            tk.Label(self.root, text=LABELS[name], anchor="w", width=20).grid(row=row, column=0, padx=6)
            v = tk.DoubleVar(value=round(home[row]))
            tk.Scale(
                self.root, variable=v, from_=math.degrees(lo), to=math.degrees(hi),
                orient=tk.HORIZONTAL, length=360, resolution=1, command=lambda _=None: self._changed(),
            ).grid(row=row, column=1, padx=6)
            self.vars.append(v)

        n = len(JOINT_NAMES)
        tk.Label(self.root, text="gripper  opening (mm)", anchor="w", width=20).grid(row=n, column=0, padx=6)
        self.grip_var = tk.DoubleVar(value=GRIPPER_OPEN * 2000)
        tk.Scale(
            self.root, variable=self.grip_var, from_=0, to=GRIPPER_OPEN * 2000,
            orient=tk.HORIZONTAL, length=360, resolution=1, command=lambda _=None: self._changed(),
        ).grid(row=n, column=1, padx=6)
        n += 1
        self.fk_label = tk.Label(self.root, font=("Courier", 12), justify="left")
        self.fk_label.grid(row=n, column=0, columnspan=2, pady=8)

        buttons = tk.Frame(self.root)
        buttons.grid(row=n + 1, column=0, columnspan=2, pady=(0, 8))
        tk.Button(buttons, text="Zero (straight up)", command=lambda: self._preset([0] * 6)).pack(side=tk.LEFT, padx=4)
        tk.Button(buttons, text="Home (pointing down)", command=lambda: self._preset(home)).pack(side=tk.LEFT, padx=4)
        tk.Button(buttons, text="Open", command=lambda: self._grip(GRIPPER_OPEN * 2000)).pack(side=tk.LEFT, padx=4)
        tk.Button(buttons, text="Close", command=lambda: self._grip(0)).pack(side=tk.LEFT, padx=4)

        self._changed()

    def _preset(self, degs):
        for v, d in zip(self.vars, degs):
            v.set(round(d))
        self._changed()

    def _grip(self, mm):
        self.grip_var.set(mm)
        self._changed()

    def _changed(self):
        q = [math.radians(v.get()) for v in self.vars]
        self.node.set_q(q, self.grip_var.get() / 2000)
        x, y, z, roll, pitch, yaw = tool_pose(q)
        self.fk_label.config(
            text=(
                "Forward kinematics -> tool0 (between the fingers)\n"
                f"  x = {x:+.3f} m   y = {y:+.3f} m   z = {z:+.3f} m\n"
                f"  roll = {math.degrees(roll):+6.1f}  pitch = {math.degrees(pitch):+6.1f}  "
                f"yaw = {math.degrees(yaw):+6.1f} deg\n"
                "  (0, 0, 0 = gripper pointing straight down)"
            )
        )

    def run(self):
        self.root.protocol("WM_DELETE_WINDOW", self.root.quit)
        # Tk swallows Ctrl+C, so catch SIGINT/SIGTERM ourselves and let a
        # 200 ms timer close the window when one arrives.
        self._stop = False
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: setattr(self, "_stop", True))
        self._watch()
        self.root.mainloop()

    def _watch(self):
        if self._stop or not rclpy.ok():
            self.root.quit()
            return
        self.root.after(200, self._watch)


def _spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


def main():
    rclpy.init()
    node = SliderNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    # ROS callbacks run in a background thread; Tk must own the main thread.
    spin_thread = threading.Thread(target=_spin, args=(executor,), daemon=True)
    spin_thread.start()
    try:
        SliderWindow(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        # Order matters: stop the executor, wait for the thread, THEN clean up.
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
