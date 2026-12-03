"""
goto: move the gripper tip to an x y z position from the command line.

  ros2 run arm_control goto 0.3 0.0 0.15               # auto gripper angle
  ros2 run arm_control goto 0.3 0.0 0.15 --pitch -90   # gripper pointing down
  ros2 run arm_control goto 0.3 0.0 0.15 --dry-run     # just print the IK answer
  ros2 run arm_control goto home                       # all joints to 0

Prints the joint angles IK found, so you can see the maths at work.
"""

import argparse
import math
import sys
import time

from arm_control.kinematics import JOINT_NAMES, forward_kinematics, inverse_kinematics


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    p = argparse.ArgumentParser(prog="goto", description="Move tool0 to x y z (metres, base_link frame)")
    p.add_argument("coords", nargs="+", help="x y z   or   'home'")
    p.add_argument("--pitch", type=float, default=None, help="gripper angle in degrees (-90 = down). Default: auto")
    p.add_argument("--roll", type=float, default=0.0, help="wrist roll in degrees")
    p.add_argument("--elbow-down", action="store_true", help="use the elbow-down solution")
    p.add_argument("--time", type=float, default=2.0, help="seconds to take for the move")
    p.add_argument("--dry-run", action="store_true", help="only print the solution, don't move")
    args = p.parse_args(_strip_ros_args(argv))

    if args.coords == ["home"]:
        q = [0.0] * len(JOINT_NAMES)
        print("home: all joints -> 0")
    else:
        if len(args.coords) != 3:
            p.error("give exactly three numbers: x y z")
        x, y, z = (float(c) for c in args.coords)
        res = inverse_kinematics(
            x, y, z,
            pitch=None if args.pitch is None else math.radians(args.pitch),
            roll=math.radians(args.roll),
            elbow_up=not args.elbow_down,
        )
        if not res.success:
            print(f"IK failed for ({x}, {y}, {z}): {res.message}")
            return 1
        q = res.joints
        print(f"IK solution (gripper pitch {math.degrees(res.pitch):.0f} deg):")
        for name, a in zip(JOINT_NAMES, q):
            print(f"  {name}: {math.degrees(a):8.2f} deg   ({a:+.4f} rad)")
        fx, fy, fz, _ = forward_kinematics(q)
        print(f"check with FK -> tool0 at ({fx:.4f}, {fy:.4f}, {fz:.4f})")

    if args.dry_run:
        return 0
    return _send(q, args.time)


def _send(q, seconds):
    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory

    from arm_control.ros_utils import TRAJECTORY_TOPIC, single_point_trajectory

    rclpy.init()
    node = Node("goto")
    pub = node.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
    # Wait (up to 5 s) until the controller is actually listening,
    # otherwise our single message would be lost.
    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print(f"No one is listening on {TRAJECTORY_TOPIC}. Is the Gazebo simulation running?")
        node.destroy_node()
        rclpy.shutdown()
        return 2
    pub.publish(single_point_trajectory(q, seconds))
    rclpy.spin_once(node, timeout_sec=0.2)
    print(f"sent - moving for {seconds:.1f}s")
    node.destroy_node()
    rclpy.shutdown()
    return 0


def _strip_ros_args(argv):
    """`ros2 run` may append --ros-args ...; argparse shouldn't see those."""
    if "--ros-args" in argv:
        return argv[: argv.index("--ros-args")]
    return argv


if __name__ == "__main__":
    sys.exit(main())
