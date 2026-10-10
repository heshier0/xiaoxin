#!/usr/bin/env python3
from pathlib import Path

moveit = Path("src/hardware/robot_control_node/src/moveit_follow_joint_server.cpp").read_text()
node = Path("src/hardware/robot_control_node/src/robot_node.cpp").read_text()
arm_server = Path("src/hardware/robot_control_node/src/arm_action/arm_action_server.cpp").read_text()
hand = Path("src/hardware/robot_control_node/src/robot_unit/robot_hand.cpp").read_text()
page = Path("tools/arm_control.html").read_text(encoding="utf-8")
urdf = Path("src/hardware/robot_5dof_description/urdf/robot_5dof.urdf").read_text()

for src in (moveit, node):
    assert "kRotateWristMinRaw = 500" in src
    assert "kRotateWristMaxRaw = 3800" in src
    assert "kRotateWristMinRad = -kPi / 2.0" in src
    assert "kRotateWristMaxRad = kPi / 2.0" in src

assert "{700, 700, 700, 700, 700, 1100, 2000, 2000, 2150}" not in arm_server
assert "{3400, 700, 700, 3400, 3400, 1100, 2000, 2000, 2150}" not in arm_server
assert "2000, 2000, 500" not in hand

assert "[-90, 90]" in page
assert "rotateWristDegToRaw" in page
assert "ROTATE_WRIST 角度" in page
assert "angles: values.slice(0, 4)" in page
assert "rotate_wrist: values[4]" in page
assert urdf.count('lower="-1.57079632679"') >= 2
assert urdf.count('upper="1.57079632679"') >= 2
