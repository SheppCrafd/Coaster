"""Tests for analysis/analyze.py and the run logs it reads (data/runs.csv from run_trial.py, and the results files from eval.py)."""
import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path

import support

FIELDS = ["run_id", "date", "session", "sensor", "controller", "lighting_lux",
          "battery_v_start", "robot_mass_g", "outcome", "robot_outcome", "collision",
          "min_clearance_cm", "reaction_dist_cm", "time_s", "scan_latency_ms", "notes"]


def _load_analyze():
    try:
        import pandas  # noqa: F401
        import scipy  # noqa: F401
    except ImportError:
        return None
    spec = importlib.util.spec_from_file_location("analyze", support.REPO / "analysis" / "analyze.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


analyze = _load_analyze()


def row(run_id, sensor, outcome, collision, clearance=10.0, **kw):
    r = dict(run_id=run_id, date="2026-10-02", session=1, sensor=sensor, controller="policy",
             lighting_lux=400, battery_v_start=7.6, robot_mass_g=1180, outcome=outcome,
             robot_outcome=outcome, collision=collision, min_clearance_cm=clearance,
             reaction_dist_cm=30, time_s=40, scan_latency_ms=5, notes="")
    r.update(kw)
    return r


@unittest.skipIf(analyze is None, "pandas/scipy not installed (analysis/requirements.txt)")
class Analyze(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def write(self, rows, fields=FIELDS):
        p = Path(self.tmp.name) / "runs.csv"
        with p.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            w.writeheader()
            w.writerows(rows)
        return str(p)

    def test_real_clear_rate_counts_only_runs_that_held_the_goal(self):
        rows = [row(f"L{i}", "lidar", "timeout", 0) for i in range(10)]
        rows += [row(f"U{i}", "ultrasonic", "cleared" if i >= 2 else "collision", int(i < 2))
                 for i in range(10)]
        df = analyze.load(self.write(rows))
        lines = []
        analyze.sim_baseline_block(df, None, lines)
        text = "\n".join(lines)
        self.assertIn("| lidar |", text)
        lidar_line = next(ln for ln in lines if ln.startswith("| lidar |"))
        self.assertTrue(lidar_line.rstrip().endswith("| 0.0 |"), lidar_line)   # every run timed out
        us_line = next(ln for ln in lines if ln.startswith("| ultrasonic |"))
        self.assertTrue(us_line.rstrip().endswith("| 80.0 |"), us_line)

    def test_unscored_rows_stop_the_analysis(self):
        rows = [row("L0", "lidar", "cleared", 0), row("U0", "ultrasonic", "cleared", 0),
                row("U1", "ultrasonic", "", "")]
        with self.assertRaises(SystemExit) as cm:
            analyze.load(self.write(rows))
        self.assertIn("U1", str(cm.exception.code))

    def test_simulator_sonar_label_is_the_ultrasonic_condition(self):
        rows = [row("RL0000", "lidar", "cleared", 0, notes="rl cleared"),
                row("RL0001", "sonar", "cleared", 0, notes="rl cleared")]
        df = analyze.load(self.write(rows), demo=True)
        self.assertEqual(sorted(df["sensor"].unique()), ["lidar", "ultrasonic"])
        sim = analyze._sim_clear_from_csv(Path(self.write(
            [dict(r, session="rl_random") for r in rows])))
        self.assertEqual(sim["random"], {"lidar": 100.0, "ultrasonic": 100.0})

    def test_old_simulator_csv_without_outcome_column(self):
        old = [f for f in FIELDS if f not in ("controller", "outcome", "robot_outcome")]
        rows = [row("RL0000", "lidar", "", 0, notes="rl cleared", session="rl_hero"),
                row("RL0001", "ultrasonic", "", 1, notes="rl collision", session="rl_hero")]
        sim = analyze._sim_clear_from_csv(Path(self.write(rows, fields=old)))
        self.assertEqual(sim["hero"], {"lidar": 100.0, "ultrasonic": 0.0})

    def test_localization_failure_has_no_clearance(self):
        rows = [row("L0", "lidar", "localization_failed", 0, clearance=""),
                row("L1", "lidar", "cleared", 0, clearance=20.0),
                row("U0", "ultrasonic", "cleared", 0, clearance=10.0),
                row("U1", "ultrasonic", "cleared", 0, clearance=12.0)]
        df = analyze.load(self.write(rows))
        self.assertEqual(df[df.sensor == "lidar"]["min_clearance_cm"].dropna().tolist(), [20.0])

    def test_no_collisions_in_either_group(self):
        """The most likely real result for a good robot (no collisions at all) must not crash the analysis."""
        from unittest import mock
        rows = [row(f"L{i}", "lidar", "cleared", 0, clearance=10.0 + i) for i in range(6)]
        rows += [row(f"U{i}", "ultrasonic", "cleared", 0, clearance=8.0 + i) for i in range(6)]
        path = self.write(rows)
        out = Path(self.tmp.name)
        with mock.patch.object(analyze, "SUMMARY_MD", out / "summary.md"), \
                mock.patch.object(analyze, "FIG_DIR", out / "figures"), \
                mock.patch.object(analyze.sys, "argv", ["analyze.py", path]), \
                support.quiet():
            analyze.main()
        text = (out / "summary.md").read_text(encoding="utf-8")
        self.assertIn("do not apply", text)
        self.assertIn("Minimum clearance", text)

    def test_clear_messages_for_bad_input(self):
        with self.assertRaises(SystemExit) as cm:
            analyze.load(str(Path(self.tmp.name) / "nope.csv"))
        self.assertIn("No such file", str(cm.exception.code))
        with self.assertRaises(SystemExit) as cm:
            analyze.load(self.write([{"run_id": "x", "sensor": "lidar"}], fields=["run_id", "sensor"]))
        self.assertIn("missing column", str(cm.exception.code))


class RunLogs(unittest.TestCase):
    def test_run_trial_defaults_to_the_policy_controller(self):
        from src.robot import run_trial
        args = run_trial.build_parser().parse_args(["--sensor", "fake", "--session", "1", "--run", "01"])
        self.assertEqual(args.controller, "policy")
        self.assertIn("controller", run_trial.FIELDS)
        self.assertIn("outcome", run_trial.FIELDS)

    def test_run_trial_and_eval_write_the_same_columns(self):
        from src.robot import run_trial
        import eval as ev
        self.assertEqual(run_trial.FIELDS, ev.FIELDS)
        with (support.REPO / "data" / "runs.csv").open(newline="", encoding="utf-8") as f:
            self.assertEqual(next(csv.reader(f)), run_trial.FIELDS)

    def test_run_trial_refuses_a_file_with_another_header(self):
        from src.robot import run_trial
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "runs.csv"
            self.assertIsNone(run_trial.header_problem(p))
            p.write_text("run_id,date,session,sensor,notes\n", encoding="utf-8")
            self.assertIn("different header", run_trial.header_problem(p))
            p.write_text(",".join(run_trial.FIELDS) + "\n", encoding="utf-8")
            self.assertIsNone(run_trial.header_problem(p))


if __name__ == "__main__":
    unittest.main()
