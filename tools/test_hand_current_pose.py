from pathlib import Path
import unittest


class HandCurrentPoseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cpp = Path("src/hardware/robot_control_node/src/hand_action/hand_action_server.cpp").read_text()

    def test_actions_start_from_current_pose(self):
        self.assertIn("make_current_pose", self.cpp)
        self.assertIn("last_pose_mutex_", self.cpp)
        self.assertIn("last_pose_for", self.cpp)
        self.assertNotIn("s.start = make_open_pose", self.cpp)
        self.assertNotIn("s.start = make_fist_pose", self.cpp)
        self.assertNotIn("s.start = make_ok_pose", self.cpp)
        self.assertNotIn("HandPose cur = make_open_pose", self.cpp)


if __name__ == "__main__":
    unittest.main()
