import os
from glob import glob

from setuptools import setup

package_name = "arm_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".learning"],
    package_data={package_name + ".learning": ["push_policy.json", "push_policy_random.json", "push_policy_ppo.json"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/web", [f for f in glob("web/*") if os.path.isfile(f)]),
        # the lessons (docs/learn) are served by the app at /lessons/
        ("share/" + package_name + "/web/lessons", glob("../../docs/learn/*.md")),
        ("share/" + package_name + "/web/images", glob("../../docs/images/*.png") + glob("../../docs/images/*.jpg")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="desh",
    maintainer_email="you@example.com",
    description="Kinematics, IK node and control tools for learn_arm",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ik_node = arm_control.ik_node:main",
            "so101_driver = arm_control.so101:driver_main",
            "so101_calibrate = arm_control.so101:calibrate_main",
            "so101_demo = arm_control.so101:demo_main",
            "joint_sliders = arm_control.joint_sliders:main",
            "goto = arm_control.goto:main",
            "draw_circle = arm_control.draw_circle:main",
            "web_control = arm_control.web_control:main",
            "pick_place = arm_control.pick_place:main",
            "gripper = arm_control.gripper:main",
            "grip_controller = arm_control.grip_controller:main",
            "flex_serial_bridge = arm_control.flex_serial_bridge:main",
        ],
    },
)
