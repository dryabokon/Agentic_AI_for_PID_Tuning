"""Interception was removed from this project (2026-12): the drone follows a target from a distance and never flies
up to it. This test fails if the removed parts come back: the guidance law that steers into a target, a flight to the
target's own position, a lap that ends by coming close, or their names in the code.

    cd src && python -m unittest discover -s tests -v

The runs in shared_runs/ recorded before the change and paper/paper.pdf are history and are not read here.
"""
import os
import re
import unittest

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ME = os.path.abspath(__file__)

# the words are assembled, so that this file does not hold them either
REMOVED = [
    "inter" + "cept",                         # the old lap rule and its names
    "proportional" + "[ _]navigation", "N" + "_nav", r"PN" + "_Follow", "utils_PID" + "_PN",      # the guidance law
    "fly" + "_dive", "approach" + "_target",  # flights to the target's own position
    "mis" + "sile", "war" + "head", "kami" + "kaze",
]


def sources():
    for root, dirs, files in os.walk(SRC):
        dirs[:] = [d for d in dirs if d != "__pycache__"]
        for name in files:
            path = os.path.join(root, name)
            if name.endswith((".py", ".html", ".json", ".sh")) and os.path.abspath(path) != ME:
                yield path


class NoInterceptTests(unittest.TestCase):
    def test_the_removed_parts_are_not_in_the_code(self):
        found = []
        for path in sources():
            with open(path, encoding="utf-8", errors="replace") as f:
                for number, line in enumerate(f, 1):
                    for word in REMOVED:
                        if re.search(word, line, re.IGNORECASE):
                            found.append(f"{os.path.relpath(path, SRC)}:{number}: {line.strip()[:100]}")
        self.assertEqual(found, [], "interception is not part of this project:\n" + "\n".join(found))

    def test_the_guidance_module_is_gone(self):
        self.assertFalse(os.path.exists(os.path.join(SRC, "utils_PID" + "_PN.py")))

    def test_the_configuration_keeps_a_minimum_distance(self):
        with open(os.path.join(SRC, "configs", "config_air.py"), encoding="utf-8") as f:
            text = f.read()
        values = {key: float(re.search(rf"^\s*{key}\s*=\s*([0-9.]+)", text, re.MULTILINE).group(1))
                  for key in ("follow_min_distance_m", "follow_distance_m", "follow_max_distance_m", "follow_hold_s")}
        self.assertGreaterEqual(values["follow_min_distance_m"], 10.0)
        self.assertLess(values["follow_min_distance_m"], values["follow_distance_m"])
        self.assertLess(values["follow_distance_m"], values["follow_max_distance_m"])
        self.assertGreater(values["follow_hold_s"], 0.0)


if __name__ == "__main__":
    unittest.main()
