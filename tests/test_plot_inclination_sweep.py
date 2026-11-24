from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from utilities.plot_inclination_sweep import load_passes, main


class InclinationSweepPlotTests(unittest.TestCase):
    def test_summary_keeps_zero_pass_angles_on_axis(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "passes.csv"
            summary = Path(tmp) / "summary.csv"
            summary.write_text("inclination_deg,pass_count\n0,0\n30,1\n45,0\n60,1\n90,0\n")
            path.write_text("inclination_deg,pass_id,max_elevation_deg,duration_s\n30,1,20,120\n60,1,70,600\n")
            def inspect(fig):
                ax = fig.axes[0]
                np.testing.assert_array_equal(ax.get_xticks(), [0, 30, 45, 60, 90])
                np.testing.assert_array_equal(ax.collections[0].get_offsets(), [[30, 20], [60, 70]])
                self.assertLess(ax.get_xlim()[0], 0)
                self.assertGreater(ax.get_xlim()[1], 90)
            main([str(path)], render=inspect)

            summary.rename(Path(tmp) / "custom.csv")
            main([str(path), "--summary", str(Path(tmp) / "custom.csv")], render=inspect)

    def test_all_zero_pass_angles_remain_even_with_many_inclinations(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "passes.csv"
            path.write_text("inclination_deg,pass_id,max_elevation_deg,duration_s\n")
            (Path(tmp) / "summary.csv").write_text(
                "inclination_deg,pass_count\n" + "".join(f"{i},0\n" for i in range(0, 181, 5)))
            def inspect(fig):
                ax = fig.axes[0]
                np.testing.assert_array_equal(ax.get_xticks(), np.arange(0, 181, 5))
                self.assertEqual(len(ax.collections[0].get_offsets()), 0)
                self.assertIn("No passes recorded", [text.get_text() for text in ax.texts])
            main([str(path)], render=inspect)

    def test_each_pass_is_a_point_without_averaging_or_deduplication(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "passes.csv"
            path.write_text("inclination_deg,pass_id,max_elevation_deg,duration_s\n"
                            "60,1,70,600\n30,1,20,120\n60,2,40,300\n60,3,70,60\n")
            def inspect(fig):
                ax = fig.axes[0]
                np.testing.assert_array_equal(ax.collections[0].get_offsets(),
                                              [[60, 70], [30, 20], [60, 40], [60, 70]])
                np.testing.assert_array_equal(ax.collections[0].get_array(), [10, 2, 5, 1])
                self.assertEqual(fig.axes[1].get_ylabel(), "Pass duration (min)")
                self.assertEqual(ax.get_xlabel(), "Inclination (deg)")
                self.assertEqual(ax.get_ylabel(), "Maximum pass elevation (deg)")
            main([str(path)], render=inspect)
            output = Path(tmp) / "plot.png"
            main([str(path), "-o", str(output)])
            self.assertGreater(output.stat().st_size, 1000)

    def test_empty_sweep_and_invalid_inputs(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "passes.csv"
            header = "inclination_deg,pass_id,max_elevation_deg,duration_s\n"
            path.write_text(header)
            def inspect(fig):
                self.assertIn("No passes recorded", [text.get_text() for text in fig.axes[0].texts])
            main([str(path)], render=inspect)
            for contents in ("inclination_deg,max_elevation_deg\n30,40\n",
                             header + "30,1,nan,60\n", header + "181,1,40,60\n",
                             header + "30,1,91,60\n", header + "30,1,,60\n",
                             header + "30,1,40,-1\n", header + "30,1,40,nan\n",
                             header + "30,1,40,\n"):
                path.write_text(contents)
                with self.assertRaises(ValueError):
                    load_passes(path)


if __name__ == "__main__":
    unittest.main()
