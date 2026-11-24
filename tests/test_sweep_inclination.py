import csv
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from cubesat_sim.config import load_config
from utilities.sweep_inclination import inclinations, main, sweep

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config.orbit_solar.yaml"


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


class InclinationSweepTests(unittest.TestCase):
    def test_range_endpoints_and_invalid_values(self):
        self.assertEqual(inclinations(interval=["0", "0.3", "0.1"]), [0, 0.1, 0.2, 0.3])
        self.assertEqual(inclinations(interval=["0", "1", "0.3"]), [0, 0.3, 0.6, 0.9])
        self.assertEqual(inclinations(["51.6", "97.5", "180"]), [51.6, 97.5, 180])
        for values in (["NaN"], ["inf"], ["-1"], ["181"], ["1", "1.0"], ["bad"], []):
            with self.subTest(values=values), self.assertRaises(ValueError):
                inclinations(values)
        for interval in (["0", "90", "0"], ["90", "0", "1"], ["0", "180", "0.001"],
                         ["0", "NaN", "1"], ["0", "181", "1"]):
            with self.subTest(interval=interval), self.assertRaises(ValueError):
                inclinations(interval=interval)

    def test_actual_day_runs_isolated_configs_and_aggregate_passes(self):
        original = CONFIG.read_bytes()
        with TemporaryDirectory() as tmp, patch("sys.stderr", io.StringIO()), patch("sys.stdout", io.StringIO()):
            output = Path(tmp) / "sweep"
            sweep(CONFIG, [0, 51.6], output)
            summary = read_csv(output / "summary.csv")
            combined = read_csv(output / "passes.csv")
            self.assertEqual([float(row["inclination_deg"]) for row in summary], [0, 51.6])
            self.assertEqual(len(combined), sum(int(row["pass_count"]) for row in summary))
            self.assertGreater(len(combined), 0)
            for row in summary:
                directory = output / row["run_directory"]
                passes = read_csv(directory / "passes.csv")
                matched = [p for p in combined if p["inclination_deg"] == row["inclination_deg"]]
                self.assertEqual([{k: v for k, v in p.items() if k != "inclination_deg"} for p in matched], passes)
                config = load_config(directory / "config.yaml")
                self.assertEqual(Path(config["simulation"]["output_csv"]), (directory / "telemetry.csv").resolve())
                h = np.cross(config["orbit"]["position_m"], config["orbit"]["velocity_m_s"])
                actual = np.degrees(np.arccos(h[2] / np.linalg.norm(h)))
                self.assertAlmostEqual(actual, float(row["inclination_deg"]), places=7)
                self.assertAlmostEqual(float(row["total_visible_s"]), sum(float(p["duration_s"]) for p in passes))
        self.assertEqual(CONFIG.read_bytes(), original)

    def test_cli_overrides_and_zero_pass_summary(self):
        with TemporaryDirectory() as tmp, patch("sys.stderr", io.StringIO()), patch("sys.stdout", io.StringIO()):
            output = Path(tmp) / "sweep"
            result = main([str(CONFIG), "--inclination-range", "10", "20", "10",
                           "--simulation.duration_s=20", "--ground_station.min_elevation_deg=90",
                           "--ground_station.latitude_deg=45", "--output-dir", str(output)])
            self.assertEqual(result, 0)
            summary = read_csv(output / "summary.csv")
            self.assertEqual(len(summary), 2)
            self.assertEqual(read_csv(output / "passes.csv"), [])
            for row in summary:
                self.assertEqual(row["pass_count"], "0")
                self.assertEqual(row["max_elevation_deg"], "")
                config = load_config(output / row["run_directory"] / "config.yaml")
                self.assertEqual(config["ground_station"]["latitude_deg"], 45)
                self.assertEqual(config["simulation"]["duration_s"], 20)

    def test_preflight_and_existing_output_protection(self):
        with TemporaryDirectory() as tmp:
            output = Path(tmp) / "sweep"
            with self.assertRaises(ValueError):
                sweep(CONFIG, [0, 20], output, [("simulation.step_s", "-1")])
            self.assertFalse(output.exists())
            output.mkdir()
            marker = output / "keep.txt"
            marker.write_text("existing data")
            with self.assertRaisesRegex(ValueError, "not empty"):
                sweep(CONFIG, [0], output)
            self.assertEqual(marker.read_text(), "existing data")

    def test_interruption_retains_completed_aggregate(self):
        from cubesat_sim.orbit_solar import run as real_run
        calls = 0
        def interrupted(config):
            nonlocal calls
            calls += 1
            if calls == 2:
                raise KeyboardInterrupt
            return real_run(config)
        with TemporaryDirectory() as tmp, patch("sys.stderr", io.StringIO()), patch("sys.stdout", io.StringIO()), \
                patch("utilities.sweep_inclination.run", side_effect=interrupted):
            output = Path(tmp) / "sweep"
            result = main([str(CONFIG), "--inclinations", "0", "30", "60", "--output-dir", str(output),
                           "--simulation.duration_s=20"])
            self.assertEqual(result, 130)
            self.assertEqual(len(read_csv(output / "summary.csv")), 1)
            self.assertEqual(calls, 2)


if __name__ == "__main__":
    unittest.main()
