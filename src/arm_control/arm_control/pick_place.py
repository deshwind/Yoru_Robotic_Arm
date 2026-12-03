"""
pick_place: pick up each block on the table and drop it into the tray.

    ros2 run arm_control pick_place                      # all three blocks
    ros2 run arm_control pick_place red_block            # just one
    ros2 run arm_control pick_place --ros-args -p speed:=0.6

Each pick follows the classic recipe:
    1. go ABOVE the block, gripper open, twisted to match the block
    2. move STRAIGHT DOWN around it
    3. close the gripper (it squeezes with a limited force)
    4. lift STRAIGHT UP, carry it over the tray, lower it, open, lift away

The block positions come live from Gazebo, so you can knock the blocks
around (or move them in the Gazebo window) and run it again.
"""

import math
import sys

import rclpy
from rclpy.node import Node

from arm_control.arm_client import ArmClient

BLOCKS = ["red_block", "green_block", "blue_block"]
TRAY = (0.10, 0.38)  # tray centre on the table (base_link frame)
DROP_SPOTS = [(-0.04, -0.035), (0.04, -0.035), (0.0, 0.04)]  # offsets inside the tray
SAFE_Z = 0.14  # travel height above the table
GRASP_Z = 0.026  # tool0 height when grasping a 4 cm block (fingertips ~6 mm above the table)
RELEASE_Z = 0.085


def grasp_yaw(block_yaw: float) -> float:
    """A cube looks the same every 90 deg: pick the twist closest to zero."""
    return (block_yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4


def pick_and_place(arm: ArmClient, name: str, drop_xy) -> bool:
    log = arm.node.get_logger()
    pose = arm.object_pose(name)
    if pose is None:
        log.error(f"{name}: not found in Gazebo")
        return False
    bx, by, bz, byaw = pose
    if bz < -0.05:
        log.warn(f"{name} fell off the table, skipping")
        return False
    yaw = grasp_yaw(byaw)
    log.info(f"{name}: at ({bx:.3f}, {by:.3f}), twisted {math.degrees(byaw):.0f} deg")

    arm.gripper_open()
    if not arm.move_pose(bx, by, SAFE_Z, yaw=yaw).success:
        return False
    if not arm.move_pose(bx, by, GRASP_Z, yaw=yaw, straight=True).success:
        return False
    arm.grip(force_n=10.0)
    if not arm.holding_something():
        log.warn(f"{name}: gripper closed on nothing")
        arm.move_pose(bx, by, SAFE_Z, yaw=yaw, straight=True)
        return False

    arm.move_pose(bx, by, SAFE_Z, yaw=yaw, straight=True)
    tx, ty = drop_xy
    arm.move_pose(tx, ty, SAFE_Z)
    arm.move_pose(tx, ty, RELEASE_Z, straight=True)
    arm.gripper_open()
    arm.move_pose(tx, ty, SAFE_Z, straight=True)

    after = arm.object_pose(name)
    placed = after is not None and math.hypot(after[0] - TRAY[0], after[1] - TRAY[1]) < 0.08
    log.info(f"{name}: {'in the tray' if placed else 'NOT in the tray'}")
    return placed


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[: argv.index("--ros-args")]
    names = argv or BLOCKS

    rclpy.init()
    node = Node("pick_place")
    speed = node.declare_parameter("speed", 1.0).value
    arm = ArmClient(node, max_speed=speed)
    if not arm.wait_until_ready():
        node.get_logger().error("arm not ready - is `ros2 launch arm_bringup gazebo.launch.py` running?")
        return 1

    done = 0
    for i, name in enumerate(names):
        off = DROP_SPOTS[i % len(DROP_SPOTS)]
        done += pick_and_place(arm, name, (TRAY[0] + off[0], TRAY[1] + off[1]))
    arm.home()
    node.get_logger().info(f"finished: {done}/{len(names)} blocks placed")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if done == len(names) else 2


if __name__ == "__main__":
    sys.exit(main())
