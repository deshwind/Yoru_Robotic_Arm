#!/usr/bin/env python3
"""
Export what the online demo needs as plain files (no ROS on a web host):

    site/data/robot.json   the arm (links, joints, mesh files), from the URDF
    site/data/scene.json   the starting table: every object with its place

Run after changing the robot or the objects (needs ROS: xacro):
    source install/setup.bash && python3 scripts/export_site_data.py
"""
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src", "arm_control"))
from arm_control import scene_objects  # noqa: E402
from arm_control.web_control import parse_robot  # noqa: E402

OUT = os.path.join(ROOT, "site", "data")


def main():
    xacro = os.path.join(ROOT, "src", "arm_description", "urdf", "arm.urdf.xacro")
    urdf = subprocess.run(["xacro", xacro], check=True, capture_output=True, text=True).stdout
    robot = parse_robot(urdf)
    for visuals in robot["links"].values():  # "/meshes/x.json" -> "meshes/x.json": the site lives in a folder
        for v in visuals:
            if v.get("mesh"):
                v["mesh"] = v["mesh"].lstrip("/")
    scene = []
    for kind, x, y, yaw in scene_objects.DEFAULT_SCENE:
        e = scene_objects.scene_entry(kind, kind)
        if e.get("mesh"):
            e["mesh"] = e["mesh"].lstrip("/")
        e.update(x=x, y=y, yaw=yaw)
        scene.append(e)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "robot.json"), "w") as f:
        json.dump(robot, f, separators=(",", ":"))
    with open(os.path.join(OUT, "scene.json"), "w") as f:
        json.dump(scene, f, indent=1)
    print(f"wrote site/data/robot.json ({len(robot['links'])} links) and scene.json ({len(scene)} objects)")


if __name__ == "__main__":
    main()
