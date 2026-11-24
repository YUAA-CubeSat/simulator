import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import yaml

from cubesat_sim.__main__ import main
from cubesat_sim.config import apply_overrides, load_config

ROOT = Path(__file__).resolve().parents[1]


class ConfigOverrideTests(unittest.TestCase):
    def test_yaml_values_nested_paths_lists_and_order(self):
        config = {"spacecraft": {"panels": [{"normal": [1, 0, 0]}]}}
        apply_overrides(config, [
            ("simulation.duration_s", "100"), ("simulation.duration_s", "200"),
            ("hitl.log_usb_rx", "true"), ("simulation.output_csv", "null"),
            ("simulation.start_utc", "2027-01-01T00:00:00Z"),
            ("spacecraft.panels.0.normal", "[0, 0, 1]"),
            ("spacecraft.panels.0.normal.1", "-1"),
            ("station.settings", "{name: Example, latitude: 45.5}"),
        ])
        self.assertEqual(config["simulation"]["duration_s"], 200)
        self.assertIs(config["hitl"]["log_usb_rx"], True)
        self.assertIsNone(config["simulation"]["output_csv"])
        self.assertEqual(config["simulation"]["start_utc"], "2027-01-01T00:00:00Z")
        self.assertEqual(config["spacecraft"]["panels"][0]["normal"], [0, -1, 1])
        self.assertEqual(config["station"]["settings"]["latitude"], 45.5)

    def test_invalid_paths_values_and_list_indices(self):
        for path, value in (("simulation", "1"), ("simulation..mode", "sitl"),
                            ("items.2", "1"), ("items.-1", "1"),
                            ("scalar.child", "1"), ("simulation.mode", "[broken")):
            with self.subTest(path=path), self.assertRaises(ValueError):
                apply_overrides({"items": [0], "scalar": 1}, [(path, value)])

    def test_overrides_before_mode_validation_and_file_unchanged(self):
        raw = yaml.safe_load((ROOT / "config.orbit_solar.yaml").read_text())
        raw["simulation"]["mode"] = "invalid"
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.yaml"
            original = yaml.safe_dump(raw)
            path.write_text(original)
            config = load_config(path, [("simulation.mode", "orbit_solar"),
                                        ("orbit.inclination_deg", "90"),
                                        ("simulation.output_csv", "override.csv")])
            self.assertEqual(config["simulation"]["mode"], "orbit_solar")
            self.assertAlmostEqual(config["orbit"]["velocity_m_s"][1], 0, places=8)
            self.assertEqual(config["simulation"]["output_csv"], str((Path(tmp) / "override.csv").resolve()))
            self.assertEqual(path.read_text(), original)

    def test_cli_forms_negative_values_and_optional_sections(self):
        with patch("cubesat_sim.__main__.run") as run:
            self.assertEqual(main(["--simulation.mode", "sitl", str(ROOT / "config.example.yaml"),
                                   "--orbit.angular_rate_rad_s", "[0, 0, 0]",
                                   "--orbit.angular_rate_rad_s.1", "-1e-3",
                                   "--ground_station.latitude_deg=40",
                                   "ground_station.longitude_deg=-74",
                                   "--simulation.duration_s=10"]), 0)
        config = run.call_args.args[0]
        self.assertEqual(config["orbit"]["angular_rate_rad_s"], [0, -0.001, 0])
        self.assertEqual(config["ground_station"]["longitude_deg"], -74)
        self.assertEqual(config["ground_station"]["altitude_m"], 0)
        self.assertEqual(config["simulation"]["duration_s"], 10)

    def test_live_viewer_receives_overrides(self):
        with patch("utilities.live_dashboard.run_simulator_viewer", return_value=0) as viewer:
            self.assertEqual(main([str(ROOT / "config.orbit_solar.yaml"), "--live", "--no-browser",
                                   "--simulation.duration_s", "120"]), 0)
        self.assertEqual(viewer.call_args.args[0]["simulation"]["duration_s"], 120)

    def test_switch_modes_using_the_same_base_config(self):
        for mode, options in (
                ("hitl", ["--simulation.clock=realtime", "--hitl.port=/dev/example"]),
                ("orbit_solar", ["--solar.effective_area_m2=0.015", "--solar.efficiency=0.3",
                                 "--solar.conversion_efficiency=0.95", "--solar.irradiance_W_m2_at_1au=1361"])):
            with self.subTest(mode=mode), patch("cubesat_sim.__main__.run") as run:
                main([str(ROOT / "config.example.yaml"), f"--simulation.mode={mode}", *options])
            self.assertEqual(run.call_args.args[0]["simulation"]["mode"], mode)

    def test_cli_reports_missing_value_unknown_option_and_invalid_config(self):
        for options in (["--simulation.mode"], ["--simulation.mode", "bad"],
                        ["--simulation.step_s", "-1"], ["--unknown", "3"],
                        ["--orbit..altitude_m=500000"]):
            with self.subTest(options=options), patch("sys.stderr", io.StringIO()), \
                    patch("cubesat_sim.__main__.run") as run, self.assertRaises(SystemExit) as error:
                main([str(ROOT / "config.orbit_solar.yaml"), *options])
            self.assertEqual(error.exception.code, 2)
            run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
