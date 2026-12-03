"""
gripper: open or close the gripper from the command line.

  ros2 run arm_control gripper open
  ros2 run arm_control gripper close
  ros2 run arm_control gripper 25        # 25 mm between the fingers
"""

import sys

import rclpy
from rclpy.node import Node

from arm_control.arm_client import ArmClient
from arm_control.kinematics import GRIPPER_CLOSED, GRIPPER_OPEN


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[: argv.index("--ros-args")]
    if len(argv) != 1:
        print(__doc__)
        return 1
    arg = argv[0].lower()
    if arg == "open":
        width = GRIPPER_OPEN
    elif arg == "close":
        width = GRIPPER_CLOSED
    else:
        try:
            width = float(arg) / 1000 / 2  # mm between fingers -> m per finger
        except ValueError:
            print(__doc__)
            return 1
    rclpy.init()
    node = Node("gripper_cli")
    arm = ArmClient(node)
    if not arm.wait_until_ready(timeout=10):
        print("gripper controller not running - is the Gazebo simulation up?")
        return 2
    arm.gripper(width)
    gap = 2000 * (arm.finger or 0)
    print(f"fingers now {gap:.0f} mm apart" + ("  (holding something)" if arg == "close" and arm.holding_something() else ""))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
