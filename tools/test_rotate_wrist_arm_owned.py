#!/usr/bin/env python3
from pathlib import Path

msg = Path("src/hardware/robot_control_node/msg/HandSideState.msg").read_text()
robot_node = Path("src/hardware/robot_control_node/src/robot_node.cpp").read_text()
hand_action = Path("src/hardware/robot_control_node/src/hand_action/hand_action_server.cpp").read_text()
arm_page = Path("tools/arm_control.html").read_text(encoding="utf-8")
hand_page = Path("tools/hand_control.html").read_text(encoding="utf-8")

assert "int16[8] positions" in msg
assert "int16[8] velocities" in msg
assert "int16[9] positions" not in msg
assert "int16[9] velocities" not in msg

assert "i < unit::RobotHand::ROTATE_WRIST" in robot_node
assert "msg.position.resize(unit::RobotHand::ROTATE_WRIST)" in hand_action
assert '"left_wrist"' not in hand_action
assert '"right_wrist"' not in hand_action

assert "ROTATE_WRIST" in arm_page
assert "ROTATE_WRIST" not in hand_page
assert hand_page.count('class="joint-slider"') == 8
