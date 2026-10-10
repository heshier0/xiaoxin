from pathlib import Path
import unittest


class HandControlHtmlTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.html = Path(__file__).with_name("hand_control.html").read_text(encoding="utf-8")

    def test_rosbridge_contract(self):
        for text in (
            "/hand_action_cmd/goal",
            "/hand_action_cmd/feedback",
            "/hand_action_cmd/result",
            "std_msgs/msg/String",
            '"advertise"',
            '"subscribe"',
            '"publish"',
        ):
            self.assertIn(text, self.html)

    def test_required_controls(self):
        for text in ("open", "fist", "ok", "wave", "pose", "cancel"):
            self.assertIn(text, self.html)
        self.assertEqual(self.html.count('class="joint-slider"'), 8)
        self.assertNotIn('value="rotate"', self.html)
        self.assertNotIn("腕旋转", self.html)


if __name__ == "__main__":
    unittest.main()
