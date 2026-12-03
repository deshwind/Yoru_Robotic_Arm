"""
STEP 2/3 - full physics simulation in Gazebo, controlled through ros2_control.

    ros2 launch arm_bringup gazebo.launch.py                 # Gazebo + RViz + IK marker
    ros2 launch arm_bringup gazebo.launch.py sliders:=true   # + joint slider window
    ros2 launch arm_bringup gazebo.launch.py gui:=false      # no Gazebo window (faster)
    ros2 launch arm_bringup gazebo.launch.py web:=false      # skip the web UI (http://localhost:8080)
    ros2 launch arm_bringup gazebo.launch.py light:=true     # no Gazebo window, no RViz: faster
                                                             # (use Yoru Arm's 3D view instead)

What happens, in order:
  1. robot_state_publisher publishes the URDF on /robot_description
  2. Gazebo starts worlds/table.world (floor, light, three blocks)
  3. spawn_entity.py reads /robot_description and creates the arm (with its
     table) in Gazebo. The URDF's gazebo_ros2_control plugin starts a
     controller_manager.
  4. Once spawned, three controllers are started, one after the other:
       joint_state_broadcaster  -> /joint_states
       arm_controller           <- /arm_controller/joint_trajectory
       gripper_controller       <- /gripper_controller/commands (finger forces)
  5. grip_controller turns gripper commands + flex sensor readings into finger forces.
  6. ik_node (drag-the-marker IK), RViz and web_control (browser UI on :8080) start.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import xacro


def robot_description_xml(xacro_file, controllers_file):
    """
    Run xacro and return the URDF as a string, WITHOUT XML comments.

    Why strip comments? gazebo_ros2_control on Humble passes the URDF along as a
    command-line parameter, and some characters inside comments (quotes etc.)
    break its parser ("Couldn't parse parameter override rule").
    """
    doc = xacro.process_file(
        xacro_file, mappings={"use_gazebo": "true", "controllers_file": controllers_file}
    )

    def strip(node):
        for child in list(node.childNodes):
            if child.nodeType == child.COMMENT_NODE:
                node.removeChild(child)
            else:
                strip(child)

    strip(doc)
    return doc.toxml()


def generate_launch_description():
    desc_share = get_package_share_directory("arm_description")
    bringup_share = get_package_share_directory("arm_bringup")
    gazebo_share = get_package_share_directory("gazebo_ros")

    xacro_file = os.path.join(desc_share, "urdf", "arm.urdf.xacro")
    controllers = os.path.join(bringup_share, "config", "controllers.yaml")
    rviz_config = os.path.join(desc_share, "rviz", "arm.rviz")

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    sliders = LaunchConfiguration("sliders")
    ik = LaunchConfiguration("ik")
    web = LaunchConfiguration("web")
    light = LaunchConfiguration("light")
    # light:=true switches off both windows; they draw the scene again, which costs a lot of CPU
    show_gazebo = PythonExpression(["'true' if '", gui, "' == 'true' and '", light, "' != 'true' else 'false'"])
    show_rviz = PythonExpression(["'", rviz, "' == 'true' and '", light, "' != 'true'"])

    robot_description = robot_description_xml(xacro_file, controllers)
    sim_time = {"use_sim_time": True}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}, sim_time],
        output="screen",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gazebo.launch.py")),
        launch_arguments={"gui": show_gazebo, "verbose": "false",
                          "world": os.path.join(bringup_share, "worlds", "table.world")}.items(),
    )

    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-topic", "robot_description", "-entity", "learn_arm"],
        output="screen",
    )

    def spawner(name, *extra):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager", *extra],
            output="screen",
        )

    jsb = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")
    gripper = spawner("gripper_controller")
    brake = spawner("arm_brake", "--inactive")  # emergency-stop brake, swapped in by web_control

    ik_node = Node(
        package="arm_control", executable="ik_node", parameters=[sim_time],
        output="screen", condition=IfCondition(ik),
    )
    slider_node = Node(
        package="arm_control", executable="joint_sliders",
        parameters=[{"mode": "controller"}, sim_time],
        output="screen", condition=IfCondition(sliders),
    )
    # wall-clock timers: Gazebo's /clock only ticks at 10 Hz, too coarse for a 200 Hz force loop
    grip_node = Node(package="arm_control", executable="grip_controller", output="screen")
    web_node = Node(
        package="arm_control", executable="web_control",
        output="screen", condition=IfCondition(web),
    )
    rviz_node = Node(
        package="rviz2", executable="rviz2", arguments=["-d", rviz_config],
        parameters=[sim_time], output="log", condition=IfCondition(show_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Show the Gazebo window"),
        DeclareLaunchArgument("rviz", default_value="true", description="Start RViz"),
        DeclareLaunchArgument("sliders", default_value="false", description="Start the joint slider window"),
        DeclareLaunchArgument("ik", default_value="true", description="Start the IK node"),
        DeclareLaunchArgument("web", default_value="true", description="Start the web UI on http://localhost:8080"),
        DeclareLaunchArgument("light", default_value="false",
                              description="No Gazebo window and no RViz (faster camera; use the web 3D view)"),
        robot_state_publisher,
        gazebo,
        spawn,
        # Start controllers only after the robot exists in Gazebo, one after the other
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[gripper])),
        RegisterEventHandler(OnProcessExit(target_action=gripper, on_exit=[brake, grip_node, ik_node, slider_node, rviz_node, web_node])),
    ])
