"""
The SO-101 twin in Gazebo, on Yoru Arm's table with the same objects.

    ros2 launch so101_description so101_sim.launch.py            (gui:=true to see Gazebo)

It listens on the same topics a real SO-101 does with so101_driver, so a
script that works here works on the real arm:
    /so101/arm_controller/joint_trajectory, /so101/gripper_controller/commands,
    /so101/joint_states
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("so101_description")
    world = os.path.join(get_package_share_directory("arm_bringup"), "worlds", "table.world")
    description = ParameterValue(Command(["xacro ", os.path.join(share, "urdf", "so101_sim.urdf.xacro")]), value_type=str)
    gui = LaunchConfiguration("gui")
    sim_time = {"use_sim_time": True}
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")),
        launch_arguments={"world": world, "gui": gui, "verbose": "false"}.items())
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="so101",
               parameters=[{"robot_description": description}, sim_time])
    spawn = Node(package="gazebo_ros", executable="spawn_entity.py",
                 arguments=["-topic", "/so101/robot_description", "-entity", "so101"])

    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--controller-manager", "/so101/controller_manager"])

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        gazebo, rsp, spawn,
        spawner("joint_state_broadcaster"), spawner("arm_controller"), spawner("gripper_controller"),
    ])
