"""
STEP 1 - look at the robot model (no physics, no Gazebo).

    ros2 launch arm_bringup display.launch.py

Starts:
  robot_state_publisher  URDF + /joint_states  ->  TF (where every link is)
  joint_sliders          slider window that publishes /joint_states directly
  rviz2                  3D view
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("arm_description")
    xacro_file = os.path.join(desc_share, "urdf", "arm.urdf.xacro")
    rviz_config = os.path.join(desc_share, "rviz", "arm.rviz")

    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="arm_control",
            executable="joint_sliders",
            parameters=[{"mode": "joint_states"}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            output="log",
        ),
    ])
