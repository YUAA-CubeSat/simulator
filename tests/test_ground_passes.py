import copy
import csv
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
import yaml

from cubesat_sim.config import load_config
from cubesat_sim.__main__ import run
from cubesat_sim.frames import earth_fixed_dcm
from cubesat_sim.ground_passes import GroundStation, PassRecorder, LOOK_COLUMNS, validate_pass_config
from cubesat_sim.orbit_solar import elements_to_state

ROOT = Path(__file__).resolve().parents[1]


class GroundPassTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT / "config.orbit_solar.yaml")

    def test_elements_against_basilisk_and_perigee_apogee(self):
        from Basilisk.utilities import orbitalMotion
        env = self.config["environment"]
        elements = dict(altitude_m=1500000, eccentricity=0.1, inclination_deg=67,
                        raan_deg=123, argument_of_perigee_deg=41, true_anomaly_deg=87)
        reference = orbitalMotion.ClassicElements()
        reference.a = env["earth_radius_m"] + elements["altitude_m"]
        reference.e = elements["eccentricity"]
        reference.i, reference.Omega, reference.omega, reference.f = np.radians([67, 123, 41, 87])
        expected = orbitalMotion.elem2rv(env["earth_mu_m3_s2"], reference)
        actual = elements_to_state(elements, env)
        for a, b in zip(actual, expected):
            np.testing.assert_allclose(a, b, rtol=1e-13, atol=1e-8)
        for anomaly, radius in ((0, reference.a*0.9), (180, reference.a*1.1)):
            elements["true_anomaly_deg"] = anomaly
            r, _ = elements_to_state(elements, env)
            self.assertAlmostEqual(np.linalg.norm(r), radius, places=7)
        elements["semi_major_axis_m"] = reference.a
        del elements["altitude_m"]
        np.testing.assert_allclose(elements_to_state(elements, env)[0], r)

    def test_config_rejects_ambiguous_and_invalid_elements(self):
        raw = yaml.safe_load((ROOT / "config.orbit_solar.yaml").read_text())
        for changes in ({"eccentricity": 1}, {"eccentricity": -0.1}, {"eccentricity": 0.5},
                        {"inclination_deg": 181}, {"raan_deg": float("nan")},
                        {"semi_major_axis_m": 6878137}, {"position_m": [7e6, 0, 0]}):
            config = copy.deepcopy(raw)
            config["orbit"].update(changes)
            with TemporaryDirectory() as tmp:
                path = Path(tmp) / "config.yaml"
                path.write_text(yaml.safe_dump(config))
                with self.assertRaises(ValueError):
                    load_config(path)

    def test_geodetic_look_angles_and_earth_rotation(self):
        station = GroundStation(self.config)
        for time in (0, 21600):
            rotation, _ = earth_fixed_dcm(station.epoch_days + time/86400)
            for enu, elevation, azimuth in (([0, 0, 500000], 90, 0),
                                          ([500000, 0, 0], 0, 90),
                                          ([0, 500000, 500000], 45, 0),
                                          ([0, 0, -500000], -90, 0)):
                position = rotation.T @ (station.position + station.enu.T @ enu)
                look = station.look(position, time)
                self.assertAlmostEqual(look[0], elevation, places=8)
                if abs(elevation) < 90:
                    self.assertAlmostEqual(look[1] % 360, azimuth, places=8)
                self.assertAlmostEqual(look[2], np.linalg.norm(enu), places=7)
        self.config["ground_station"]["latitude_deg"] = 90
        polar = GroundStation(self.config)
        self.assertAlmostEqual(polar.position[2], 6378137*(1-1/298.257223563), places=7)

    def test_pass_crossings_peaks_and_partial_windows(self):
        stream = io.StringIO()
        station = GroundStation(self.config)
        recorder = PassRecorder(self.config["ground_station"], station.epoch, csv.writer(stream))
        for time, elevation in enumerate((-10, 10, 30, -10, 20)):
            recorder.update(time, [elevation, 0, 1, elevation >= 0])
        recorder.finish()
        rows = list(csv.reader(io.StringIO(stream.getvalue())))
        self.assertEqual(len(rows), 2)
        self.assertEqual(float(rows[0][2]), 0.5)
        self.assertEqual(float(rows[0][3]), 2.75)
        self.assertEqual(float(rows[0][7]), 30)
        self.assertEqual(rows[0][-2:], ["0", "0"])
        self.assertEqual(rows[1][-2:], ["0", "1"])
        stream = io.StringIO()
        recorder = PassRecorder(self.config["ground_station"], station.epoch, csv.writer(stream))
        recorder.update(0, [30, 0, 1, 1])
        recorder.finish()
        self.assertEqual(next(csv.reader(io.StringIO(stream.getvalue())))[-2:], ["1", "1"])

    def test_both_modes_record_the_same_passes_with_sparse_telemetry(self):
        summaries = []
        for mode in ("orbit_solar", "sitl"):
            config = copy.deepcopy(self.config) if mode == "orbit_solar" else load_config(ROOT / "config.example.yaml")
            config["ground_station"] = copy.deepcopy(self.config["ground_station"])
            with TemporaryDirectory() as tmp:
                output = Path(tmp) / "telemetry.csv"
                config["simulation"].update(duration_s=4, step_s=0.2, telemetry_period_s=4, output_csv=str(output))
                def look(position, time):
                    elevation = 10 - abs(time-2)*10
                    return [elevation, 90, 500000, int(elevation >= 0)]
                with patch("cubesat_sim.ground_passes.GroundStation.look", side_effect=look), \
                        patch("cubesat_sim.__main__.SitlController") as controller, patch("sys.stderr", io.StringIO()):
                    controller.return_value.step.return_value = (np.zeros(3), 0)
                    controller.return_value.estimate = None
                    run(config)
                with output.open() as f:
                    rows = list(csv.DictReader(f))
                self.assertTrue(set(LOOK_COLUMNS).issubset(rows[0]))
                self.assertEqual(float(rows[-1]["time_s"]), 4)
                self.assertTrue(any(int(row["station_visible"]) for row in rows))
                with output.with_name("telemetry_passes.csv").open() as f:
                    summary = list(csv.DictReader(f))
                self.assertEqual(len(summary), 1)
                self.assertAlmostEqual(float(summary[0]["start_s"]), 1)
                self.assertAlmostEqual(float(summary[0]["end_s"]), 3)
                self.assertAlmostEqual(float(summary[0]["max_elevation_deg"]), 10)
                summaries.append(summary)
        # Epochs differ between example configs, so compare elapsed-time metrics.
        for key in ("start_s", "end_s", "max_elevation_deg", "partial_start", "partial_end"):
            self.assertEqual(summaries[0][0][key], summaries[1][0][key])

    def test_station_validation_and_paths(self):
        for key, value in (("latitude_deg", 91), ("longitude_deg", -181),
                           ("min_elevation_deg", -1), ("altitude_m", float("nan"))):
            config = copy.deepcopy(self.config)
            config["ground_station"][key] = value
            with self.assertRaises(ValueError):
                validate_pass_config(config, ROOT / "config.yaml")
        self.config["ground_station"]["passes_csv"] = self.config["simulation"]["output_csv"]
        with self.assertRaises(ValueError):
            validate_pass_config(self.config, ROOT / "config.yaml")

    def test_interrupt_preserves_partial_pass_in_both_modes(self):
        from cubesat_sim.orbit_solar import solar_sample
        for mode in ("orbit_solar", "sitl"):
            config = copy.deepcopy(self.config) if mode == "orbit_solar" else load_config(ROOT / "config.example.yaml")
            config["ground_station"] = copy.deepcopy(self.config["ground_station"])
            with TemporaryDirectory() as tmp:
                output = Path(tmp) / "telemetry.csv"
                config["simulation"].update(duration_s=4, step_s=0.2, telemetry_period_s=4,
                                            control_period_s=0.2, output_csv=str(output))
                def sample(config, r, time):
                    if time >= 2:
                        raise KeyboardInterrupt
                    return solar_sample(config, r, time)
                def control(tick, time, dt):
                    if time >= 2:
                        raise KeyboardInterrupt
                    return np.zeros(3), 0
                with patch("cubesat_sim.ground_passes.GroundStation.look", return_value=[45, 0, 500000, 1]), \
                        patch("cubesat_sim.orbit_solar.solar_sample", side_effect=sample), \
                        patch("cubesat_sim.__main__.SitlController") as controller, patch("sys.stderr", io.StringIO()):
                    controller.return_value.step.side_effect = control
                    controller.return_value.estimate = None
                    with self.assertRaises(KeyboardInterrupt):
                        run(config)
                with output.open() as f:
                    rows = list(csv.DictReader(f))
                with output.with_name("telemetry_passes.csv").open() as f:
                    summary = list(csv.DictReader(f))
                self.assertEqual(len(summary), 1)
                self.assertEqual(summary[0]["partial_start"], "1")
                self.assertEqual(summary[0]["partial_end"], "1")
                self.assertEqual(float(summary[0]["end_s"]), float(rows[-1]["time_s"]))


if __name__ == "__main__":
    unittest.main()
