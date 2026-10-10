#!/usr/bin/env python3
from pathlib import Path

arm = Path("src/hardware/robot_control_node/src/arm_action/arm_action_server.cpp").read_text()
moveit = Path("src/hardware/robot_control_node/src/moveit_follow_joint_server.cpp").read_text()

assert "get_cached_positions(hand_side, cached_positions)" in arm
assert "current_hand_positions" in arm
assert "positions.assign(cached_positions.begin(), cached_positions.end())" in arm
assert "fixed_hand_positions" not in arm

pose_branch = arm.split("if (command.mode == ArmCommandMode::POSE)", 1)[1].split(
    "std::lock_guard<std::mutex>", 1
)[0]
assert pose_branch.index("set_rotate_wrist") < pose_branch.index("arm_->set_angles")

assert "hand_->get_cached_positions(hand_side(), cached_positions)" in moveit
assert "fixed positions with rotate_wrist" not in moveit
