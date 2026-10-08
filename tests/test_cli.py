"""The programs you run from the command line must answer a bad number with a short message, not a long error listing."""
import subprocess
import sys
import unittest

import support


def run(*args):
    return subprocess.run([sys.executable, *args], cwd=support.REPO, capture_output=True,
                          text=True, timeout=120)


class BadArguments(unittest.TestCase):
    def check(self, args, message):
        r = run(*args)
        self.assertEqual(r.returncode, 2, r.stderr)          # a mistake in how the command was typed
        self.assertIn(message, r.stderr)
        self.assertNotIn("Traceback", r.stderr)

    def test_eval_episodes(self):
        self.check(["sim/rl/eval.py", "--sensor", "lidar", "--episodes", "0"], "must be 1 or more")

    def test_viewer_episodes(self):
        self.check(["sim/rl/view_web.py", "--episodes", "-1"], "must be 1 or more")

    def test_course_map_seed(self):
        self.check(["sim/render_course_map.py", "--seed", "-1"], "must be 0 or more")


if __name__ == "__main__":
    unittest.main()
