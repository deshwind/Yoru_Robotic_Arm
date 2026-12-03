"""
gripper: open or close the gripper from the command line.

  ros2 run arm_control gripper open
  ros2 run arm_control gripper close            # grip with 10 N
  ros2 run arm_control gripper grip 3           # grip gently: 3 N per finger
  ros2 run arm_control gripper 25               # open to 25 mm between the fingers
"""

import sys

import rclpy
from rclpy.node import Node

from arm_control.arm_client import ArmClient


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[: argv.index("--ros-args")]
    if not argv:
        print(__doc__)
        return 1
    arg = argv[0].lower()
    try:
        if arg == "open":
            action = ("open", 80.0)
        elif arg == "close":
            action = ("grip", 10.0)
        elif arg == "grip":
            action = ("grip", float(argv[1]))
        else:
            action = ("open", float(arg))
    except (ValueError, IndexError):
        print(__doc__)
        return 1
    rclpy.init()
    node = Node("gripper_cli")
    arm = ArmClient(node)
    if not arm.wait_until_ready(timeout=10):
        print("gripper controller not running - is the Gazebo simulation up?")
        return 2
    if action[0] == "open":
        arm.gripper_open(action[1])
        print(f"fingers now {arm.grip_state.get('width_mm', 0):.0f} mm apart")
    else:
        st = arm.grip(action[1])
        if st.get("holding"):
            print(f"holding: {st['object_width_mm']} mm wide, pad forces {st['force_n']} N")
        else:
            print("closed on nothing" if st.get("missed") else f"no grip yet: {st}")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
