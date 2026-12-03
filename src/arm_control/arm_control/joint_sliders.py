"""
joint_sliders: a small window with one slider per joint.

It also shows FORWARD KINEMATICS live: as you move the sliders, it prints
where the gripper tip (tool0) is in x/y/z. Try to predict the numbers before
you look!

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
from trajectory_msgs.msg import JointTrajectory

from arm_control.kinematics import DEFAULT_GEOMETRY, JOINT_NAMES, forward_kinematics
from arm_control.ros_utils import TRAJECTORY_TOPIC, single_point_trajectory

LABELS = {
    "joint1": "joint1  base yaw",
    "joint2": "joint2  shoulder",
    "joint3": "joint3  elbow",
    "joint4": "joint4  wrist pitch",
    "joint5": "joint5  wrist roll",
}


class SliderNode(Node):
    def __init__(self):
        super().__init__("joint_sliders")
        self.declare_parameter("mode", "controller")
        self.mode = self.get_parameter("mode").value
        self.q = [0.0] * len(JOINT_NAMES)
        self.dirty = False
        self.lock = threading.Lock()

        if self.mode == "joint_states":
            self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
            self.create_timer(0.05, self._publish_joint_states)  # 20 Hz
        else:
            self.traj_pub = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
            self.create_timer(0.1, self._send_if_changed)  # max 10 commands/s
        self.get_logger().info(f"joint_sliders running in '{self.mode}' mode")

    def set_q(self, q):
        with self.lock:
            self.q = list(q)
            self.dirty = True

    def _publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES)
        with self.lock:
            msg.position = list(self.q)
        self.js_pub.publish(msg)

    def _send_if_changed(self):
        with self.lock:
            if not self.dirty:
                return
            self.dirty = False
            q = list(self.q)
        self.traj_pub.publish(single_point_trajectory(q, 0.3))


class SliderWindow:
    def __init__(self, node: SliderNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title(f"learn_arm joints ({node.mode})")
        self.vars = []

        for row, (name, (lo, hi)) in enumerate(zip(JOINT_NAMES, DEFAULT_GEOMETRY.limits)):
            tk.Label(self.root, text=LABELS[name], anchor="w", width=20).grid(row=row, column=0, padx=6)
            v = tk.DoubleVar(value=0.0)
            tk.Scale(
                self.root, variable=v, from_=math.degrees(lo), to=math.degrees(hi),
                orient=tk.HORIZONTAL, length=360, resolution=1, command=lambda _=None: self._changed(),
            ).grid(row=row, column=1, padx=6)
            self.vars.append(v)

        n = len(JOINT_NAMES)
        self.fk_label = tk.Label(self.root, font=("Courier", 12), justify="left")
        self.fk_label.grid(row=n, column=0, columnspan=2, pady=8)

        buttons = tk.Frame(self.root)
        buttons.grid(row=n + 1, column=0, columnspan=2, pady=(0, 8))
        tk.Button(buttons, text="Zero (straight up)", command=lambda: self._preset([0, 0, 0, 0, 0])).pack(side=tk.LEFT, padx=4)
        tk.Button(buttons, text="Ready pose", command=lambda: self._preset([0, 30, 60, 90, 0])).pack(side=tk.LEFT, padx=4)

        self._changed()

    def _preset(self, degs):
        for v, d in zip(self.vars, degs):
            v.set(d)
        self._changed()

    def _changed(self):
        q = [math.radians(v.get()) for v in self.vars]
        self.node.set_q(q)
        x, y, z, pitch = forward_kinematics(q)
        self.fk_label.config(
            text=(
                "Forward kinematics -> tool0 (gripper tip)\n"
                f"  x = {x:+.3f} m   y = {y:+.3f} m   z = {z:+.3f} m\n"
                f"  gripper pitch = {math.degrees(pitch):+.1f} deg from horizontal"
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
