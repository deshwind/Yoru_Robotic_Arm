"""
The SO-101 (The Robot Studio / Hugging Face LeRobot): an affordable 3D-printed
arm with six Feetech STS3215 servos. Yoru Arm's twin of it runs in Gazebo
(so101_description), and the same code drives a real one through
so101_driver, which listens on the twin's topics:

    /so101/arm_controller/joint_trajectory   (trajectory_msgs/JointTrajectory, 5 arm joints)
    /so101/gripper_controller/commands       (std_msgs/Float64MultiArray, [jaw angle, rad])
    /so101/joint_states                      (published)

Real arm, step by step (see docs/so101.md):
    ros2 run arm_control so101_calibrate --ros-args -p port:=/dev/ttyACM0   # once
    ros2 run arm_control so101_driver --ros-args -p port:=/dev/ttyACM0
    ros2 run arm_control so101_demo                                         # twin or real: same thing

Calibration (like LeRobot's): with the motors limp, move every joint through
its whole range. The middle of each range is that joint's zero, which is how
the official "new_calib" model is defined. A joint that turns the wrong way
gets "dir": -1 in the calibration file.
"""
import json
import math
import os
import sys
import threading
import time
from typing import Dict, List, Optional

import numpy as np

from arm_control.feetech import GOAL_POSITION, TICKS_PER_TURN, Bus, FakeServos

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINTS = ARM_JOINTS + ["gripper"]
IDS = {name: i + 1 for i, name in enumerate(JOINTS)}  # the SO-101's standard servo IDs, 1..6
CALIBRATION_FILE = os.path.expanduser("~/.config/yoru_arm/so101_calibration.json")
JAW_OPEN, JAW_CLOSED = 1.2, 0.0  # radians


# --------------------------------------------------------------- calibration
def calibration_from_ranges(ranges: Dict[str, tuple]) -> dict:
    """{joint: (min_ticks, max_ticks)} -> calibration (the middle of each range is that joint's zero)."""
    return {j: {"id": IDS[j], "zero": (lo + hi) / 2, "min": lo, "max": hi, "dir": 1} for j, (lo, hi) in ranges.items()}


def to_radians(cal: dict, joint: str, ticks: float) -> float:
    c = cal[joint]
    return (ticks - c["zero"]) * 2 * math.pi / TICKS_PER_TURN * c["dir"]


def to_ticks(cal: dict, joint: str, rad: float) -> int:
    """Joint angle -> servo position, clamped to the range the joint really has (from calibration)."""
    c = cal[joint]
    t = c["zero"] + rad * c["dir"] * TICKS_PER_TURN / (2 * math.pi)
    return int(round(min(max(t, c["min"]), c["max"])))


def load_calibration(path: str = CALIBRATION_FILE) -> dict:
    with open(path) as f:
        return json.load(f)


# ----------------------------------------------------------- trajectories
def sample(points, t: float, start: List[float]) -> List[float]:
    """Where a trajectory [(time_s, [angles])] wants the joints at time t (linear between points)."""
    prev_t, prev_q = 0.0, start
    for pt, q in points:
        if t <= pt:
            a = (t - prev_t) / max(pt - prev_t, 1e-6)
            return [p + (c - p) * a for p, c in zip(prev_q, q)]
        prev_t, prev_q = pt, q
    return list(prev_q)


# ------------------------------------------------------------- kinematics
def chain():
    """The SO-101's kinematic chain, read from the twin's URDF."""
    from ament_index_python.packages import get_package_share_directory

    from arm_control.chain import Chain

    path = os.path.join(get_package_share_directory("so101_description"), "urdf", "so101.urdf")
    return Chain(open(path).read(), "base_link", "gripper_frame_link")


def reach(ch, x, y, z, seed=None):
    """
    Joint angles putting the jaw's tip at (x, y, z) in the arm's base frame,
    pointing as close to straight down as this arm can: the SO-101 can't point
    straight down near its own base, so it tilts the approach outwards in 15
    degree steps, and failing that takes any approach that reaches the point.
    Returns (angles, degrees away from straight down) or (None, None).
    """
    r = math.hypot(x, y) or 1.0
    out = np.array([x / r, y / r, 0.0])
    for tilt in range(0, 91, 15):
        t = math.radians(tilt)
        point = np.array([0.0, 0.0, -1.0]) * math.cos(t) + out * math.sin(t)
        q, ok, _ = ch.ik([x, y, z], point=point, axis=[1, 0, 0], seed=seed)
        if ok:
            return q, tilt
    q, ok, _ = ch.ik([x, y, z], seed=seed)  # any approach that reaches the point
    if not ok:
        return None, None
    down = -ch.fk(q)[2, 0]  # how much the jaw's axis points down
    return q, round(math.degrees(math.acos(max(-1.0, min(1.0, down)))))


# ----------------------------------------------------------------- the driver
def driver_main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory

    class So101Driver(Node):
        """Real servos <-> the twin's topics, 50 times a second."""

        def __init__(self):
            super().__init__("so101_driver")
            port = self.declare_parameter("port", "/dev/ttyACM0").value
            cal_file = self.declare_parameter("calibration", CALIBRATION_FILE).value
            try:
                self.cal = load_calibration(cal_file)
            except OSError:
                raise SystemExit(f"no calibration at {cal_file}: run so101_calibrate first")
            self.bus = Bus("", serial_obj=FakeServos()) if port == "fake" else Bus(port)
            ids = [self.cal[j]["id"] for j in JOINTS]
            missing = [i for i in ids if not self.bus.ping(i)]
            if missing:
                raise SystemExit(f"servos {missing} don't answer: power on? cable? IDs set?")
            self.q = [to_radians(self.cal, j, self.bus.read_position(self.cal[j]["id"])) for j in JOINTS]
            self.traj, self.t0, self.start = None, 0.0, list(self.q[:5])
            self.jaw = self.q[5]
            self.stopped = False
            self.bus.write  # (torque on: the arm holds where it is)
            self.bus.torque(ids, True)
            self.pub = self.create_publisher(JointState, "/so101/joint_states", 10)
            self.create_subscription(JointTrajectory, "/so101/arm_controller/joint_trajectory", self.on_traj, 10)
            self.create_subscription(Float64MultiArray, "/so101/gripper_controller/commands", self.on_jaw, 10)
            self.create_subscription(Bool, "/estop", self.on_estop, 10)
            self.create_timer(0.02, self.tick)
            self.get_logger().info(f"SO-101 driver on {port}: {len(ids)} servos answering")

        def on_traj(self, msg: JointTrajectory):
            if self.stopped:
                return
            order = [msg.joint_names.index(j) for j in ARM_JOINTS]
            self.start = list(self.q[:5])
            self.traj = [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, [p.positions[k] for k in order])
                         for p in msg.points]
            self.t0 = time.monotonic()

        def on_jaw(self, msg: Float64MultiArray):
            if msg.data and not self.stopped:
                self.jaw = float(msg.data[0])

        def on_estop(self, msg: Bool):
            self.stopped = msg.data
            if msg.data:  # hold exactly where it is now
                self.traj, self.start, self.jaw = None, list(self.q[:5]), self.q[5]

        def tick(self):
            target = sample(self.traj, time.monotonic() - self.t0, self.start) if self.traj else self.start
            goals = {self.cal[j]["id"]: to_ticks(self.cal, j, a) for j, a in zip(JOINTS, list(target) + [self.jaw])}
            self.bus.sync_write(GOAL_POSITION, goals)
            try:
                self.q = [to_radians(self.cal, j, self.bus.read_position(self.cal[j]["id"])) for j in JOINTS]
            except IOError as e:
                self.get_logger().warn(str(e), throttle_duration_sec=2.0)
                return
            m = JointState()
            m.header.stamp = self.get_clock().now().to_msg()
            m.name, m.position = list(JOINTS), list(self.q)
            self.pub.publish(m)

    rclpy.init()
    node = So101Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().warn("stopping: the motors go limp, so hold the arm")
        node.bus.torque([node.cal[j]["id"] for j in JOINTS], False)
        node.destroy_node()


# ------------------------------------------------------------ calibration CLI
def calibrate_main():
    """Record each joint's range with the motors limp; save the calibration."""
    port = next((a.split(":=", 1)[1] for a in sys.argv if a.startswith("port:=")), "/dev/ttyACM0")
    bus = Bus("", serial_obj=FakeServos()) if port == "fake" else Bus(port)
    ids = [IDS[j] for j in JOINTS]
    bus.torque(ids, False)
    print("The motors are now limp. Move EVERY joint slowly through its whole range")
    print("(as far as it goes each way, gently), then press Enter.")
    ranges = {j: [4096, -1] for j in JOINTS}
    done = threading.Event()
    threading.Thread(target=lambda: (sys.stdin.readline(), done.set()), daemon=True).start()
    while not done.is_set():
        for j in JOINTS:
            p = bus.read_position(IDS[j])
            ranges[j] = [min(ranges[j][0], p), max(ranges[j][1], p)]
        print("  " + "  ".join(f"{j}: {lo}-{hi}" for j, (lo, hi) in ranges.items()), end="\r")
        time.sleep(0.05)
    cal = calibration_from_ranges({j: tuple(r) for j, r in ranges.items()})
    narrow = [j for j, (lo, hi) in ranges.items() if hi - lo < 300]
    if narrow:
        print(f"\nWarning: {narrow} hardly moved: did you move them all the way?")
    os.makedirs(os.path.dirname(CALIBRATION_FILE), exist_ok=True)
    with open(CALIBRATION_FILE, "w") as f:
        json.dump(cal, f, indent=1)
    print(f"\nSaved {CALIBRATION_FILE}. Next: so101_driver, then check each joint turns the same way as")
    print("the twin in Gazebo; flip a joint's \"dir\" to -1 in that file if it doesn't.")


# ------------------------------------------------------------------- the demo
def demo_main():
    """Hover over each spot on the table and work the jaw: the twin and a real SO-101 behave the same."""
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration

    rclpy.init()
    node = Node("so101_demo")
    arm = node.create_publisher(JointTrajectory, "/so101/arm_controller/joint_trajectory", 10)
    jaw = node.create_publisher(Float64MultiArray, "/so101/gripper_controller/commands", 10)
    ch = chain()
    time.sleep(1.0)  # let the publishers connect

    def go(q, secs):
        t = JointTrajectory()
        t.joint_names = list(ARM_JOINTS)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start = Duration(sec=int(secs), nanosec=int((secs % 1) * 1e9))
        t.points.append(p)
        arm.publish(t)
        time.sleep(secs + 0.3)

    q = [0.0] * 5
    for x, y in [(0.20, 0.0), (0.20, -0.12), (0.26, 0.10), (0.30, 0.0)]:  # in the arm's own base frame
        target, tilt = reach(ch, x, y, 0.06, seed=q)
        if target is None:
            node.get_logger().warn(f"can't reach ({x}, {y})")
            continue
        node.get_logger().info(f"over ({x:.2f}, {y:.2f}), pointing {tilt} degrees from straight down")
        go(target, 2.0)
        jaw.publish(Float64MultiArray(data=[JAW_OPEN])); time.sleep(0.6)
        jaw.publish(Float64MultiArray(data=[JAW_CLOSED])); time.sleep(0.6)
        q = target
    go([0.0, -1.5, 1.5, 0.8, 0.0], 2.5)  # tucked in
    node.destroy_node()
    rclpy.shutdown()
