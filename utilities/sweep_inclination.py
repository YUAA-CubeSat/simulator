"""Run orbit_solar at multiple inclinations and collect ground-station passes."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import argparse
import csv
from decimal import Decimal, InvalidOperation
from pathlib import Path
import sys

import yaml

from cubesat_sim.__main__ import config_override_args
from cubesat_sim.config import load_config
from cubesat_sim.ground_passes import PASS_COLUMNS
from cubesat_sim.orbit_solar import run

SUMMARY_COLUMNS = ("inclination_deg", "pass_count", "complete_pass_count", "total_visible_s",
                   "max_elevation_deg", "mean_max_elevation_deg", "duration_s", "run_directory")


def inclinations(values=None, interval=None):
    """Build an ascending inclusive range without floating-point endpoint drift."""
    try:
        if interval is not None:
            start, stop, step = map(Decimal, interval)
            if not all(x.is_finite() for x in (start, stop, step)) or not 0 <= start <= stop <= 180 or step <= 0:
                raise ValueError("Inclination range requires 0 <= START <= STOP <= 180 and STEP > 0")
            count = int((stop - start) // step) + 1
            if count > 10000:
                raise ValueError("Inclination range exceeds 10,000 runs; increase STEP")
            angles = [start + index * step for index in range(count)]
        else:
            angles = [Decimal(value) for value in values or []]
        if not angles or any(not x.is_finite() or not 0 <= x <= 180 for x in angles):
            raise ValueError("Inclinations must be finite angles in [0, 180] degrees")
        if len(set(angles)) != len(angles):
            raise ValueError("Inclinations must not contain duplicates")
    except InvalidOperation as exc:
        raise ValueError("Inclinations must be numeric") from exc
    return [float(angle) for angle in angles]


def sweep(config_path, angles, output_dir, overrides=()):
    """Validate every run first, then save isolated runs and incremental aggregates."""
    output_dir = Path(output_dir).resolve()
    if output_dir.exists() and (not output_dir.is_dir() or any(output_dir.iterdir())):
        raise ValueError(f"Output directory is not empty: {output_dir}; choose a new --output-dir")
    jobs = []
    for index, angle in enumerate(angles):
        label = str(angle).replace(".", "_")
        directory = output_dir / f"{index:03d}_inclination_{label}deg"
        config = load_config(config_path, [*overrides,
            ("simulation.mode", "orbit_solar"), ("simulation.clock", "simulated"),
            ("orbit.inclination_deg", repr(angle)),
            ("simulation.output_csv", yaml.safe_dump(str(directory / "telemetry.csv"))),
            ("ground_station.passes_csv", yaml.safe_dump(str(directory / "passes.csv"))),
        ])
        jobs.append((angle, directory, config))
    output_dir.mkdir(parents=True, exist_ok=True)
    with (output_dir / "passes.csv").open("w", newline="", encoding="utf-8") as pass_file, \
            (output_dir / "summary.csv").open("w", newline="", encoding="utf-8") as summary_file:
        passes_writer = csv.DictWriter(pass_file, fieldnames=("inclination_deg", *PASS_COLUMNS))
        summary_writer = csv.DictWriter(summary_file, fieldnames=SUMMARY_COLUMNS)
        passes_writer.writeheader()
        summary_writer.writeheader()
        pass_file.flush()
        summary_file.flush()
        for index, (angle, directory, config) in enumerate(jobs, 1):
            directory.mkdir()
            (directory / "config.yaml").write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
            print(f"[{index}/{len(jobs)}] Inclination {angle:g}°", flush=True)
            run(config)
            with (directory / "passes.csv").open(newline="", encoding="utf-8") as source:
                passes = list(csv.DictReader(source))
            for record in passes:
                passes_writer.writerow({"inclination_deg": angle, **record})
            elevations = [float(record["max_elevation_deg"]) for record in passes]
            summary_writer.writerow({
                "inclination_deg": angle,
                "pass_count": len(passes),
                "complete_pass_count": sum(record["partial_start"] == record["partial_end"] == "0" for record in passes),
                "total_visible_s": sum(float(record["duration_s"]) for record in passes),
                "max_elevation_deg": max(elevations) if elevations else "",
                "mean_max_elevation_deg": sum(elevations) / len(elevations) if elevations else "",
                "duration_s": config["simulation"]["duration_s"],
                "run_directory": directory.name,
            })
            pass_file.flush()
            summary_file.flush()
            print(f"  {len(passes)} passes; saved {directory}", flush=True)
    return output_dir


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, epilog=
        "Accepts --parent.child VALUE config overrides. Uses orbital-element input, "
        "orbit_solar mode, and simulated clock; inclination and output paths are controlled by the sweep.")
    parser.add_argument("config", nargs="?", type=Path, default=Path("config.orbit_solar.yaml"))
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--inclinations", nargs="+", metavar="DEG", help="Explicit inclination values")
    selection.add_argument("--inclination-range", nargs=3, metavar=("START", "STOP", "STEP"),
                           help="Ascending range; STOP is included when reached by STEP")
    parser.add_argument("--output-dir", type=Path, default=Path("plots/inclination_sweep"),
                        help="New or empty destination (default: plots/inclination_sweep)")
    remaining, overrides = config_override_args(list(sys.argv[1:] if argv is None else argv), parser)
    args = parser.parse_args(remaining)
    try:
        angles = inclinations(args.inclinations, args.inclination_range)
        output = sweep(args.config, angles, args.output_dir, overrides)
    except KeyboardInterrupt:
        print("Sweep stopped. Completed runs are in the aggregate CSVs; the interrupted run's "
              "partial telemetry and passes remain in its directory.", file=sys.stderr)
        return 130
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    print(f"Saved combined passes: {output / 'passes.csv'}\nSaved comparison: {output / 'summary.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
