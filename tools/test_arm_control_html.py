from pathlib import Path
import unittest


class ArmControlHtmlTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.html = Path(__file__).with_name("arm_control.html").read_text(encoding="utf-8")

    def test_rosbridge_contract(self):
        for text in (
            "/arm_action_cmd/goal",
            "/arm_action_cmd/feedback",
            "/arm_action_cmd/result",
            "std_msgs/msg/String",
            '"advertise"',
            '"subscribe"',
            '"publish"',
        ):
            self.assertIn(text, self.html)

    def test_required_controls(self):
        for text in ('mode: "wave"', 'mode: "pose"', 'mode: "cancel"'):
            self.assertIn(text, self.html)
        self.assertEqual(self.html.count('class="arm-slider"'), 5)
        self.assertIn("ROTATE_WRIST", self.html)

    def test_rotate_wrist_uses_degrees_not_raw_slider_limits(self):
        self.assertIn("[-90, 90]", self.html)
        self.assertIn("rotateWristDegToRaw", self.html)
        self.assertIn("Math.min(90, Math.max(-90, deg))", self.html)
        self.assertIn("(clamped + 90) / 180", self.html)
        self.assertNotIn("[500, 3800]", self.html)


if __name__ == "__main__":
    unittest.main()
