"""
goto: move the gripper to a position (and orientation) from the command line.

  ros2 run arm_control goto 0.35 0.0 0.15                  # gripper pointing down
  ros2 run arm_control goto 0.35 0.0 0.15 --yaw 45         # ...twisted 45 deg
  ros2 run arm_control goto 0.30 0.1 0.30 --pitch 60       # tilted forward
  ros2 run arm_control goto 0.35 0.0 0.15 --dry-run        # just print the IK answer
  ros2 run arm_control goto home                           # back to the home pose

Angles in degrees (0, 0, 0 = pointing straight down), positions in metres
in base_link (the table top under the robot). Prints the joint angles IK
found, so you can see the maths at work.
"""

import argparse
import math
import sys

from arm_control.kinematics import JOINT_NAMES, home_joints, solve_pose, tool_pose


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    p = argparse.ArgumentParser(prog="goto", description="Move tool0 to x y z (metres, base_link frame)")
    p.add_argument("coords", nargs="+", help="x y z   or   'home'")
    p.add_argument("--roll", type=float, default=0.0, help="tilt left/right, degrees")
    p.add_argument("--pitch", type=float, default=0.0, help="tilt forward, degrees (90 = pointing ahead)")
    p.add_argument("--yaw", type=float, default=0.0, help="twist, degrees")
    p.add_argument("--time", type=float, default=2.5, help="seconds to take for the move")
    p.add_argument("--dry-run", action="store_true", help="only print the solution, don't move")
    args = p.parse_args(_strip_ros_args(argv))

    if args.coords == ["home"]:
        q = home_joints()
        print("home pose")
    else:
        if len(args.coords) != 3:
            p.error("give exactly three numbers: x y z")
        x, y, z = (float(c) for c in args.coords)
        res = solve_pose(x, y, z, *(math.radians(a) for a in (args.roll, args.pitch, args.yaw)))
        if not res.success:
            print(f"IK failed for ({x}, {y}, {z}): {res.message}")
            return 1
        q = res.joints
    print("joint angles:")
    for name, a in zip(JOINT_NAMES, q):
        print(f"  {name}: {math.degrees(a):8.2f} deg   ({a:+.4f} rad)")
    fx, fy, fz, r, pi, ya = tool_pose(q)
    print(f"check with FK -> tool0 at ({fx:.4f}, {fy:.4f}, {fz:.4f}), "
          f"roll/pitch/yaw = ({math.degrees(r):.1f}, {math.degrees(pi):.1f}, {math.degrees(ya):.1f}) deg")

    if args.dry_run:
        return 0
    return _send(q, args.time)


def _send(q, seconds):
    import rclpy
    from rclpy.node import Node

    from arm_control.arm_client import ArmClient

    rclpy.init()
    node = Node("goto")
    arm = ArmClient(node)
    if not arm.wait_until_ready(timeout=5.0):
        print("The arm controller isn't running. Is the Gazebo simulation up?")
        node.destroy_node()
        rclpy.shutdown()
        return 2
    arm.move_joints(q, seconds)
    print("done")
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
