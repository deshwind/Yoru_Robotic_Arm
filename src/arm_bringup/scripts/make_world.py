#!/usr/bin/env python3
"""
Generate the simulation world (objects on the table) from one list.

    cd ~/robotic_arm/src/arm_bringup && python3 scripts/make_world.py

Writes:
  worlds/table.world   Gazebo world: physics, light, the objects (+ fragile plugins)
  worlds/scene.json    the same objects for Yoru Arm's 3D view

Positions are in base_link (the table top under the robot), metres.
break_force: squeeze harder than this (newtons, any finger) and the object
"breaks" (see arm_gazebo/src/fragile.cpp). None = unbreakable.
"""

import json
import math
import os

TABLE_H = 0.75  # world z of the table top
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "worlds")
MESH = "model://arm_description/meshes"  # found via arm_description's gazebo_model_path export

WOOD = {"mu": 1.2, "kp": 1e6, "kd": 100}
OBJECTS = [
    # name, label, shape, size, xy, yaw, mass, colour, extra
    dict(name="red_block", label="red wooden block", shape="box", size=[0.04, 0.04, 0.04],
         xy=(0.30, -0.24), yaw=0.0, mass=0.05, color=[0.85, 0.15, 0.12], surface=WOOD),
    dict(name="green_block", label="green wooden block", shape="box", size=[0.04, 0.04, 0.04],
         xy=(0.42, -0.20), yaw=0.35, mass=0.05, color=[0.20, 0.70, 0.25], surface=WOOD),
    dict(name="blue_block", label="blue wooden block", shape="box", size=[0.04, 0.04, 0.04],
         xy=(0.30, 0.20), yaw=-0.2, mass=0.05, color=[0.15, 0.35, 0.85], surface=WOOD),
    dict(name="glass", label="drinking glass", shape="cylinder", size=[0.028, 0.09],
         xy=(0.30, -0.09), yaw=0.0, mass=0.12, color=[0.82, 0.92, 0.98], alpha=0.45, mesh="glass",
         break_force=6.0, surface={"mu": 0.9, "kp": 1e6, "kd": 100}),
    dict(name="egg", label="egg", shape="cylinder", size=[0.0205, 0.055],
         xy=(0.42, -0.04), yaw=0.0, mass=0.06, color=[0.96, 0.91, 0.80], mesh="egg",
         break_force=3.5, surface={"mu": 1.0, "kp": 1e6, "kd": 100}),
    dict(name="sponge", label="kitchen sponge", shape="box", size=[0.07, 0.045, 0.035],
         xy=(0.30, 0.06), yaw=0.0, mass=0.02, color=[0.98, 0.85, 0.20],
         surface={"mu": 1.5, "kp": 5000, "kd": 50}),  # soft: squeezes ~2 mm at 10 N
    dict(name="can", label="soda can", shape="cylinder", size=[0.033, 0.115],
         xy=(0.42, 0.10), yaw=0.0, mass=0.35, color=[0.80, 0.12, 0.12], mesh="can",
         break_force=18.0, surface={"mu": 1.0, "kp": 1e6, "kd": 100}),
]


def height(o):
    return o["size"][2] if o["shape"] == "box" else o["size"][1]


def inertia(o):
    m = o["mass"]
    if o["shape"] == "box":
        x, y, z = o["size"]
        return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12
    r, h = o["size"]
    i = m * (3 * r * r + h * h) / 12
    return i, i, m * r * r / 2


def geometry(o):
    if o["shape"] == "box":
        return f"<box><size>{' '.join(map(str, o['size']))}</size></box>"
    return f"<cylinder><radius>{o['size'][0]}</radius><length>{o['size'][1]}</length></cylinder>"


def material(color, alpha=1.0):
    r, g, b = color
    return (f"<material><ambient>{r * .6:.2f} {g * .6:.2f} {b * .6:.2f} 1</ambient>"
            f"<diffuse>{r} {g} {b} 1</diffuse><specular>0.3 0.3 0.3 1</specular></material>"
            + (f"<transparency>{1 - alpha:.2f}</transparency>" if alpha < 1 else ""))


def model(o):
    h = height(o)
    ixx, iyy, izz = inertia(o)
    s = o["surface"]
    if "mesh" in o:
        visual = (f'<visual name="visual"><pose>0 0 {-h / 2:.4f} 0 0 0</pose>'
                  f'<geometry><mesh><uri>{MESH}/{o["mesh"]}.dae</uri></mesh></geometry>'
                  # the .dae carries its own colours; only see-through objects need a material here
                  f'{material(o["color"], o["alpha"]) if o.get("alpha", 1.0) < 1 else ""}</visual>')
    elif o["name"] == "sponge":  # yellow foam with a green scrub layer on top
        x, y, z = o["size"]
        visual = (f'<visual name="visual"><pose>0 0 {-0.004:.4f} 0 0 0</pose><geometry><box><size>{x} {y} {z - 0.008}</size></box></geometry>'
                  f'{material(o["color"])}</visual>'
                  f'<visual name="scrub"><pose>0 0 {z / 2 - 0.004:.4f} 0 0 0</pose><geometry><box><size>{x} {y} 0.008</size></box></geometry>'
                  f'{material([0.15, 0.55, 0.25])}</visual>')
    else:
        visual = f'<visual name="visual"><geometry>{geometry(o)}</geometry>{material(o["color"])}</visual>'
    plugin = ""
    if o.get("break_force"):
        plugin = (f'\n      <plugin name="fragile_{o["name"]}" filename="libarm_fragile.so">'
                  f'<break_force>{o["break_force"]}</break_force><robot_model>learn_arm</robot_model>'
                  f'<broken_color>0.30 0.26 0.26 1</broken_color></plugin>')
    x, y = o["xy"]
    return f"""
    <model name="{o['name']}">
      <pose>{x} {y} {TABLE_H + h / 2:.4f} 0 0 {o['yaw']}</pose>
      <link name="link">
        <inertial><mass>{o['mass']}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="collision">
          <geometry>{geometry(o)}</geometry>
          <surface>
            <friction><ode><mu>{s['mu']}</mu><mu2>{s['mu']}</mu2></ode></friction>
            <contact><ode><kp>{s['kp']}</kp><kd>{s['kd']}</kd><min_depth>0.001</min_depth><max_vel>0.1</max_vel></ode></contact>
          </surface>
        </collision>
        {visual}
      </link>{plugin}
    </model>"""


def table_collision():
    def col(name, xyz, size):
        return (f'        <collision name="{name}"><pose>{xyz[0]} {xyz[1]} {xyz[2] + TABLE_H:.4f} 0 0 0</pose>'
                f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
                f'<surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>\n')
    cols = (col("top", (0.20, 0, -0.02), (1.0, 1.1, 0.04))
            + col("tray_floor", (0.08, 0.36, 0.003), (0.24, 0.24, 0.006))
            + col("tray_wall1", (0.08, 0.243, 0.0175), (0.24, 0.006, 0.035))
            + col("tray_wall2", (0.08, 0.477, 0.0175), (0.24, 0.006, 0.035))
            + col("tray_wall3", (-0.037, 0.36, 0.0175), (0.006, 0.24, 0.035))
            + col("tray_wall4", (0.197, 0.36, 0.0175), (0.006, 0.24, 0.035)))
    return f"""
    <!-- Collision-only table + tray (the robot's URDF draws them). Matches
         arm_description/scripts/make_meshes.py: top 1.0 x 1.1 m, tray 24 cm square at (0.08, 0.36). -->
    <model name="table_collision">
      <static>true</static>
      <link name="link">
{cols}      </link>
    </model>"""


def main():
    world = f"""<?xml version="1.0"?>
<!--
  GENERATED by arm_bringup/scripts/make_world.py - edit that file, not this one.

  learn_arm work cell: floor, light, and things to pick up (wooden blocks,
  a glass, an egg, a sponge and a soda can). The glass, egg and can break if
  squeezed too hard. The table and tray are drawn by the robot's URDF.
-->
<sdf version="1.6">
  <world name="arm_table">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
      <ode>
        <solver><type>quick</type><iters>100</iters><sor>1.3</sor></solver>
        <constraints><cfm>0</cfm><erp>0.2</erp>
          <contact_max_correcting_vel>0.1</contact_max_correcting_vel>
          <contact_surface_layer>0.001</contact_surface_layer></constraints>
      </ode>
    </physics>

    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <scene><ambient>0.55 0.55 0.58 1</ambient><background>0.82 0.85 0.9 1</background><shadows>false</shadows></scene>

    <!-- lets ROS read/move models: /gazebo/get_entity_state, /gazebo/set_entity_state -->
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20</update_rate>
    </plugin>

    <gui><camera name="user_camera"><pose>1.45 -1.25 1.55 0 0.40 2.40</pose></camera></gui>
{table_collision()}
{"".join(model(o) for o in OBJECTS)}
  </world>
</sdf>
"""
    with open(os.path.join(OUT, "table.world"), "w") as f:
        f.write(world)
    scene = [{
        "name": o["name"], "label": o["label"], "shape": o["shape"], "size": o["size"], "height": height(o),
        "color": o["color"], "alpha": o.get("alpha", 1.0), "fragile": bool(o.get("break_force")),
        "mesh": f"/meshes/{o['mesh']}.json" if "mesh" in o else None,
    } for o in OBJECTS]
    with open(os.path.join(OUT, "scene.json"), "w") as f:
        json.dump(scene, f, indent=1)
    print(f"wrote worlds/table.world and worlds/scene.json ({len(OBJECTS)} objects)")


if __name__ == "__main__":
    main()
