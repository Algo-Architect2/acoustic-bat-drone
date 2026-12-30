"""Holds the committed sweep to the claims README.md makes.

results/sweep.json is written by

    python3 simulation.py --json results/sweep.json

so the measured sweep is a file a reader can diff, not a table that exists only
in a README. Regenerate it in the same commit as any change that moves the
numbers. The reproduction test re-runs the whole sweep (about 15 s) and is off
by default:

    SWEEP_REPRODUCE=1 python3 -m unittest discover -s tests -v
"""

import json
import os
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import scene
import simulation

ARTIFACT = ROOT / "results" / "sweep.json"


class CommittedSweepTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads(ARTIFACT.read_text())

    def rows(self, sigma):
        for entry in self.data["sweeps"]:
            if entry["sigma"] == sigma:
                return entry["rows"]
        self.fail(f"no sweep at sigma {sigma} in {ARTIFACT}")

    def by_distance(self, sigma):
        return {row["true_m"]: row for row in self.rows(sigma)}

    def test_the_artifact_records_how_it_was_made(self):
        self.assertEqual(self.data["script"], "simulation.py")
        self.assertEqual(self.data["args"],
                         {"seeds": 20, "pings": 64, "min_pnr": 1.75,
                          "rpm": 12000.0})
        for key in ("python", "numpy", "scipy"):
            self.assertIn(key, self.data["environment"])
        self.assertEqual(len(self.data["sweeps"]), 3)
        for entry in self.data["sweeps"]:
            self.assertEqual(len(entry["rows"]), len(simulation.DISTANCES))

    def test_the_assumed_noise_reaches_about_0_6_m(self):
        """README: "At the noise level assumed here the system reaches about
        0.6 m, not 3 m." """
        rows = self.rows(0.5)
        self.assertEqual(rows[0]["true_m"], 0.3)
        self.assertEqual(rows[0]["rate"], 1.0, "0.3 m is not detected every time")
        reached = [row["true_m"] for row in rows if row["rate"] > 0.0]
        self.assertGreaterEqual(max(reached), 0.5)
        self.assertLessEqual(max(reached), 0.75,
                             "the assumed noise now reaches further than 0.6 m")

    def test_half_the_noise_reaches_1_75_m(self):
        rows = self.by_distance(0.25)
        self.assertEqual(rows[1.0]["rate"], 1.0)
        self.assertGreater(rows[1.75]["rate"], 0.0)
        self.assertEqual(rows[3.0]["rate"], 0.0)

    def test_a_quarter_of_the_noise_reaches_3_m(self):
        rows = self.by_distance(0.125)
        self.assertGreaterEqual(rows[3.0]["rate"], 0.9,
                                "3 m is no longer detected at a quarter noise")
        for distance, row in rows.items():
            self.assertGreaterEqual(
                row["rate"], 0.9,
                f"{distance} m is not detected at a quarter noise")
            if distance <= 2.5:
                self.assertEqual(row["rate"], 1.0,
                                 f"{distance} m is not detected every time")

    def test_every_detection_is_within_a_centimetre(self):
        for entry in self.data["sweeps"]:
            for row in entry["rows"]:
                if row["median_m"] is None:
                    continue
                where = f"sigma {entry['sigma']}, {row['true_m']} m"
                self.assertLessEqual(row["median_err_cm"], 1.0, where)
                self.assertLessEqual(row["max_err_cm"], 1.0, where)
                self.assertLess(abs(row["median_m"] - row["true_m"]), 0.01,
                                where)

    def test_a_row_with_no_detection_carries_no_distance(self):
        for entry in self.data["sweeps"]:
            for row in entry["rows"]:
                if row["rate"] == 0.0:
                    self.assertIsNone(row["median_m"])
                    self.assertIsNone(row["median_err_cm"])
                else:
                    self.assertIsNotNone(row["median_m"])

    def test_the_noise_only_gate_stays_below_the_threshold(self):
        floor = self.data["noise_only_gate"]
        self.assertLess(floor["pnr_max"], floor["threshold"],
                        "a gate with no echo now crosses the threshold")
        self.assertGreater(floor["pnr_median"], 1.0)

    def test_a_wall_at_1_2_m_holds_at_the_assumed_noise(self):
        """The failure that started the project: at the assumed noise nothing is
        detected at 1.2 m, and the flight command is HOLD_NO_RETURN."""
        by_sigma = {row["sigma"]: row for row in self.data["decisions"]}
        self.assertEqual(by_sigma[0.5]["detected"], 0)
        self.assertIsNone(by_sigma[0.5]["measured_m"])
        self.assertEqual(by_sigma[0.5]["command"], "ACTION: HOLD_NO_RETURN")
        for sigma in (0.25, 0.125):
            self.assertEqual(by_sigma[sigma]["command"], "ACTION: MOVE_FORWARD")
            self.assertAlmostEqual(by_sigma[sigma]["measured_m"], 1.20,
                                   places=2)

    def test_the_budget_agrees_with_the_scene(self):
        gain = self.data["scene"]["matched_gain_db"]
        for row in self.data["budget"]:
            self.assertAlmostEqual(row["echo_amp"],
                                   scene.echo_amplitude(row["true_m"]),
                                   places=12)
            self.assertAlmostEqual(row["after_mf_db"] - row["inband_snr_db"],
                                   gain, places=2)

    def test_the_artifact_reproduces(self):
        if os.environ.get("SWEEP_REPRODUCE") != "1":
            self.skipTest("set SWEEP_REPRODUCE=1 to re-run the whole sweep")
        args = self.data["args"]
        fresh = simulation.collect(seeds=args["seeds"], n_pings=args["pings"],
                                   min_pnr=args["min_pnr"], rpm=args["rpm"])
        self.assertEqual(fresh["scene"], self.data["scene"])
        self.assertEqual(fresh["noise_only_gate"], self.data["noise_only_gate"])
        self.assertEqual(fresh["budget"], self.data["budget"])
        self.assertEqual(fresh["decisions"], self.data["decisions"])
        self.assertEqual(fresh["sweeps"], self.data["sweeps"])


if __name__ == "__main__":
    unittest.main()
