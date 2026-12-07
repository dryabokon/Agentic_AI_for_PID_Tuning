"""The target by hand (the red player): a course and a speed from the page's keys, on a simulated experiment.

    cd src && python -m unittest discover -s tests -v
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import utils_console
from fake_experiment import FakeExperiment


class TargetTests(unittest.TestCase):
    def setUp(self):
        self.experiment = FakeExperiment()
        self.console = self.experiment.Console = utils_console.Console(self.experiment)
        self.console.live = self.experiment.console_mode = True
        for _ in range(30):                       # it flies its circle: the console sees its course
            self.frames(1)

    def frames(self, n):
        for _ in range(n):
            self.experiment.frame()
            self.console.pump()

    def steer(self, **params):
        return self.console.command("target", params, "operator")

    def test_the_first_touch_takes_it_off_its_circuit_as_it_flies(self):
        before = self.console.read_state()["target"]
        self.assertFalse(before["by_hand"])
        got = self.steer(turn=0)
        now = self.console.read_state()["target"]
        self.assertEqual((got["state"], now["by_hand"], now["circuit"], now["speed"]), ("done", True, None, 3.0))
        self.assertLess(min(abs(now["course"] - 90), 360 - abs(now["course"] - 90)), 20)      # it flew east at its circle's top
        self.assertEqual(len(self.console.records), 0)          # a held key leaves no records, one line of the journal
        self.steer(turn=6), self.steer(turn=6)
        self.assertEqual([j["text"][:32] for j in self.console.journal if "by hand" in j["text"]], ["The target is steered by hand (R"])

    def test_it_flies_the_course_and_the_speed_it_is_given(self):
        self.steer(course=0, speed=5)
        a = list(self.experiment.target_current)
        self.frames(100)
        b = self.experiment.target_current
        seconds = 100 * 0.05
        self.assertAlmostEqual(b[0], a[0], delta=0.5)
        self.assertAlmostEqual((b[1] - a[1]) / seconds, 5.0, delta=0.3)
        self.steer(faster=-5)
        c = list(self.experiment.target_current)
        self.frames(20)
        self.assertAlmostEqual(self.experiment.target_current[1], c[1], delta=0.1)      # stopped

    def test_the_speed_has_the_limit_and_the_words_are_checked(self):
        self.steer(course=90, speed=100)
        self.assertEqual(self.console.read_state()["target"]["speed"], self.console.limits["speed_max"])
        self.assertEqual(self.steer()["state"], "refused")
        self.assertIn("not both", self.steer(turn=5, course=10)["text"])
        self.assertIn("takes no", self.steer(up=3)["text"])

    def test_it_does_not_leave_the_area(self):
        self.steer(course=90, speed=20)
        self.frames(1200)                         # a minute due east
        x, y = self.experiment.target_current[:2]
        self.assertLess((x * x + y * y) ** 0.5, self.console.limits["area_radius_m"] + 2.0)

    def test_the_agent_may_not_steer_it_and_a_reset_puts_it_back_on_its_circuit(self):
        got = self.console.command("target", {"turn": 10}, "agent")
        self.assertEqual(got["state"], "refused")
        self.assertIn("red player", got["text"])
        self.steer(course=180, speed=2)
        self.console.command("reset_target", {}, "operator")
        self.frames(2)
        now = self.console.read_state()["target"]
        self.assertEqual((now["by_hand"], now["circuit"]), (False, "clover"))
        self.assertIsNone(self.experiment.target_velocity)


if __name__ == "__main__":
    unittest.main()
