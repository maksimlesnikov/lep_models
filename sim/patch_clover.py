#!/usr/bin/env python3
"""Включает навигацию по ArUco и добавляет фронтальную камеру. Повторный запуск безопасен."""
import re
import shutil
import sys
import os

clover, description = sys.argv[1], sys.argv[2]


def edit(path, func):
    if not os.path.exists(path + ".orig"):
        shutil.copy(path, path + ".orig")
    with open(path + ".orig") as fh:
        text = func(fh.read())
    with open(path, "w") as fh:
        fh.write(text)
    print("изменён", path)


def set_default(text, name, value):
    text, n = re.subn(r'(<arg name="%s" default=")[^"]*(")' % name, r"\g<1>%s\g<2>" % value, text)
    if n != 1:
        sys.exit("не найден аргумент " + name)
    return text


def clover_launch(t):
    t = set_default(t, "aruco", "true")
    tf = ('    <node pkg="tf2_ros" type="static_transform_publisher" name="front_camera_frame" '
          'args="0.23 0 0.02 -1.5707963 0 -1.5707963 base_link front_camera_optical"/>\n</launch>')
    return t.replace("</launch>", tf)


def aruco_launch(t):
    for name, value in (("aruco_map", "true"), ("aruco_vpe", "true"),
                        ("placement", "floor"), ("map", "lep_map.txt"), ("length", "0.33")):
        t = set_default(t, name, value)
    return t


CAMERA = """
  <!-- front camera for tower inspection -->
  <joint name="front_camera_joint" type="fixed">
    <origin xyz="0.23 0 0.02" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="front_camera_link"/>
  </joint>
  <link name="front_camera_link">
    <inertial>
      <mass value="0.005"/>
      <origin xyz="0 0 0"/>
      <inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/>
    </inertial>
  </link>
  <gazebo reference="front_camera_joint">
    <disableFixedJointLumping>true</disableFixedJointLumping>
    <preserveFixedJoint>true</preserveFixedJoint>
  </gazebo>
  <xacro:camera_sensor name="front_camera" width="640" height="480" rate="10" horizontal_fov="1.3962634"/>

</robot>"""


edit(os.path.join(clover, "launch", "clover.launch"), clover_launch)
edit(os.path.join(clover, "launch", "aruco.launch"), aruco_launch)
edit(os.path.join(description, "urdf", "clover", "clover4.xacro"),
     lambda t: t.replace("</robot>", CAMERA))
