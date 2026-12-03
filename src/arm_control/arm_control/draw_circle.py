"""
draw_circle: IK in a loop. The gripper traces a horizontal circle in the air.

  ros2 run arm_control draw_circle
  ros2 run arm_control draw_circle --ros-args -p cx:=0.25 -p cy:=0.0 -p z:=0.15 -p radius:=0.08

Every point on the circle is solved with inverse_kinematics() and the whole
list of joint angles is sent as ONE trajectory; the controller then plays it
back smoothly. Exercise: change it to draw a square, or your initials!
"""

import math

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_control.kinematics import JOINT_NAMES, home_joints, solve_pose
from arm_control.ros_utils import TRAJECTORY_TOPIC, to_duration


def main():
    rclpy.init()
    node = Node("draw_circle")
    cx = node.declare_parameter("cx", 0.32).value
    cy = node.declare_parameter("cy", 0.0).value
    z = node.declare_parameter("z", 0.15).value
    radius = node.declare_parameter("radius", 0.08).value
    period = node.declare_parameter("period", 6.0).value  # seconds per lap
    laps = node.declare_parameter("laps", 2).value
    pitch_deg = node.declare_parameter("pitch_deg", 0.0).value  # 0 = gripper pointing down

    steps_per_lap = 60
    traj = JointTrajectory()
    traj.joint_names = list(JOINT_NAMES)
    lead_in = 2.0  # time to travel from wherever the arm is to the circle start
    seed = home_joints()  # each solution seeds the next, so the arm moves smoothly

    for i in range(steps_per_lap * laps + 1):
        angle = 2 * math.pi * i / steps_per_lap
        x = cx + radius * math.cos(angle)
        y = cy + radius * math.sin(angle)
        res = solve_pose(x, y, z, pitch=math.radians(pitch_deg), seed=seed)
        if not res.success:
            node.get_logger().error(f"point {i} ({x:.3f}, {y:.3f}, {z:.3f}) unreachable: {res.message}")
            node.destroy_node()
            rclpy.shutdown()
            return 1
        seed = res.joints
        pt = JointTrajectoryPoint()
        pt.positions = res.joints
        pt.time_from_start = to_duration(lead_in + period * i / steps_per_lap)
        traj.points.append(pt)

    pub = node.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
    while pub.get_subscription_count() == 0:
        node.get_logger().info("waiting for the arm controller...", throttle_duration_sec=2.0)
        rclpy.spin_once(node, timeout_sec=0.2)
    pub.publish(traj)
    node.get_logger().info(
        f"drawing circle: centre=({cx}, {cy}, {z}) r={radius} m, {laps} laps, "
        f"{len(traj.points)} IK solutions sent"
    )
    rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    main()
