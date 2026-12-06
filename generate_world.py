"""Bikin kki_asv_world.sdf (Gazebo Harmonic) dari course.py"""
import math
from course import *

OX, OY = -FIELD[0] / 2, -FIELD[1] / 2   # pusat lapangan = pusat dunia Gazebo

def mat(r, g, b):
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>")

RED, GREEN, BLUE = mat(0.9, 0, 0), mat(0, 0.7, 0), mat(0, 0.1, 1)

def static_model(name, x, y, z, geom, material):
    return f"""
    <model name="{name}"><static>true</static><pose>{x + OX} {y + OY} {z} 0 0 0</pose>
      <link name="l"><collision name="c"><geometry>{geom}</geometry></collision>
        <visual name="v"><geometry>{geom}</geometry>{material}</visual></link></model>"""

def ball(r): return f"<sphere><radius>{r}</radius></sphere>"
def box(sx, sy, sz): return f"<box><size>{sx} {sy} {sz}</size></box>"

parts = []
for i, (red, grn) in enumerate(PAIRS, 1):
    parts.append(static_model(f"merah_{i}", *red, 0.2, ball(0.2), RED))
    parts.append(static_model(f"hijau_{i}", *grn, 0.2, ball(0.2), GREEN))
parts.append(static_model("kotak_biru", *BOX_BLUE, BOX_SIZE / 2, box(BOX_SIZE, BOX_SIZE, BOX_SIZE), BLUE))
parts.append(static_model("kotak_hijau", *BOX_GREEN, BOX_SIZE / 2, box(BOX_SIZE, BOX_SIZE, BOX_SIZE), GREEN))
parts.append(static_model("dermaga", *DOCK_WALL, 0.25, box(0.2, 1.6, 0.5), mat(0.8, 0.8, 0.8)))
for i, (x, y) in enumerate(DOCK_BALLS, 1):
    parts.append(static_model(f"bola_dock_{i}", x, y, 0.08, ball(0.08), BLUE))
# garis tepi lapangan (visual saja)
W, H = FIELD
for n, (x, y, sx, sy) in {"tepi_b": (W/2, 0, W, 0.1), "tepi_a": (W/2, H, W, 0.1),
                          "tepi_kr": (0, H/2, 0.1, H), "tepi_kn": (W, H/2, 0.1, H)}.items():
    parts.append(f"""
    <model name="{n}"><static>true</static><pose>{x + OX} {y + OY} 0.01 0 0 0</pose><link name="l">
      <visual name="v"><geometry>{box(sx, sy, 0.02)}</geometry>{mat(1, 1, 1)}</visual></link></model>""")

x0, y0, yaw0 = START_POSE
robot = f"""
    <model name="robot"><pose>{x0 + OX} {y0 + OY} 0.08 0 0 {yaw0}</pose>
      <link name="chassis"><pose>0 0 0.03 0 0 0</pose>
        <inertial><mass>5</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial>
        <collision name="c"><geometry>{box(0.5, 0.3, 0.1)}</geometry></collision>
        <visual name="v"><geometry>{box(0.5, 0.3, 0.1)}</geometry>{mat(0.9, 0.5, 0)}</visual></link>
      <link name="left_wheel"><pose>0 0.17 0 -1.5707 0 0</pose>
        <inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
        <collision name="c"><geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>{mat(0.1, 0.1, 0.1)}</visual></link>
      <link name="right_wheel"><pose>0 -0.17 0 -1.5707 0 0</pose>
        <inertial><mass>0.5</mass><inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.002</izz></inertia></inertial>
        <collision name="c"><geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><cylinder><radius>0.08</radius><length>0.04</length></cylinder></geometry>{mat(0.1, 0.1, 0.1)}</visual></link>
      <link name="caster_f"><pose>0.2 0 -0.03 0 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz></inertia></inertial>
        <collision name="c"><geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><sphere><radius>0.05</radius></sphere></geometry></visual></link>
      <link name="caster_r"><pose>-0.2 0 -0.03 0 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz></inertia></inertial>
        <collision name="c"><geometry><sphere><radius>0.05</radius></sphere></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><sphere><radius>0.05</radius></sphere></geometry></visual></link>
      <link name="camera_link"><pose>0.25 0 0.12 0 0 0</pose>
        <inertial><mass>0.05</mass><inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz></inertia></inertial>
        <visual name="v"><geometry>{box(0.03, 0.06, 0.03)}</geometry>{mat(0, 0, 0)}</visual>
        <sensor name="camera" type="camera"><always_on>1</always_on><update_rate>15</update_rate>
          <topic>/camera/image_raw</topic>
          <camera><horizontal_fov>1.2</horizontal_fov><image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>50</far></clip></camera></sensor></link>
      <joint name="left_wheel_joint" type="revolute"><parent>chassis</parent><child>left_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>
      <joint name="right_wheel_joint" type="revolute"><parent>chassis</parent><child>right_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>
      <joint name="cf" type="fixed"><parent>chassis</parent><child>caster_f</child></joint>
      <joint name="cr" type="fixed"><parent>chassis</parent><child>caster_r</child></joint>
      <joint name="cam" type="fixed"><parent>chassis</parent><child>camera_link</child></joint>
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
        <wheel_separation>0.34</wheel_separation><wheel_radius>0.08</wheel_radius>
        <topic>/cmd_vel</topic><odom_topic>/odom</odom_topic><odom_publish_frequency>30</odom_publish_frequency>
        <frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id>
        <max_linear_velocity>1.5</max_linear_velocity><max_angular_velocity>2.0</max_angular_velocity>
        <max_linear_acceleration>1.0</max_linear_acceleration><max_angular_acceleration>2.0</max_angular_acceleration>
      </plugin>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <dimensions>2</dimensions><odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame>
        <odom_topic>/ground_truth</odom_topic><odom_publish_frequency>30</odom_publish_frequency>
      </plugin>
    </model>"""

sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="kki_asv">
    <physics name="p" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>15 15 20 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.4 0.2 -1</direction></light>
    <model name="lantai"><static>true</static><pose>0 0 -0.05 0 0 0</pose><link name="l">
      <collision name="c"><geometry>{box(W + 4, H + 4, 0.1)}</geometry></collision>
      <visual name="v"><geometry>{box(W + 4, H + 4, 0.1)}</geometry>{mat(0.55, 0.38, 0.22)}</visual></link></model>
    {''.join(parts)}
    {robot}
  </world>
</sdf>
"""
open("kki_asv_world.sdf", "w").write(sdf)
print("ok -> kki_asv_world.sdf")
