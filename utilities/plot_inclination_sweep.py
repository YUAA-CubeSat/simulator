"""Plot each pass's maximum elevation against inclination, colored by duration."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import csv
from pathlib import Path

import numpy as np

from utilities.common import parser, pyplot, run, save_plot


def load_passes(path):
    """Keep every pass, including repeated inclinations and overlapping points."""
    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        required = {"inclination_deg", "max_elevation_deg", "pass_id", "duration_s"}
        missing = required - set(reader.fieldnames or [])
        if missing:
            raise ValueError("Use the sweep's combined passes.csv, not summary.csv; missing columns: "
                             + ", ".join(sorted(missing)))
        points = []
        for line, row in enumerate(reader, 2):
            try:
                inclination = float(row["inclination_deg"])
                elevation = float(row["max_elevation_deg"])
                duration = float(row["duration_s"])
            except (ValueError, TypeError) as exc:
                raise ValueError(f"Invalid pass value on line {line}") from exc
            if not np.isfinite([inclination, elevation]).all() or not (0 <= inclination <= 180 and 0 <= elevation <= 90):
                raise ValueError(f"Pass angles on line {line} must be finite; inclination 0–180°, elevation 0–90°")
            if not np.isfinite(duration) or duration < 0:
                raise ValueError(f"Pass duration on line {line} must be finite and nonnegative")
            points.append((inclination, elevation, duration))
    return np.asarray(points, dtype=float).reshape(-1, 3)


def load_inclinations(path):
    """Read all simulated inclinations, including zero-pass summary rows."""
    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        if "inclination_deg" not in (reader.fieldnames or []):
            raise ValueError("Sweep summary is missing inclination_deg")
        angles = []
        for line, row in enumerate(reader, 2):
            try:
                angle = float(row["inclination_deg"])
            except (ValueError, TypeError) as exc:
                raise ValueError(f"Invalid summary inclination on line {line}") from exc
            if not np.isfinite(angle) or not 0 <= angle <= 180:
                raise ValueError(f"Summary inclination on line {line} must be finite and in [0, 180]")
            angles.append(angle)
    return np.asarray(angles)


def main(argv=None, render=None):
    cli = parser(__doc__, "plots/inclination_sweep_elevation.png")
    cli.set_defaults(csv=Path("plots/inclination_sweep/passes.csv"))
    cli.add_argument("--summary", type=Path,
                     help="Sweep summary CSV (default: summary.csv beside the passes CSV, if present)")
    args = cli.parse_args(argv)
    points = load_passes(args.csv)
    summary = args.summary if args.summary is not None else args.csv.with_name("summary.csv")
    angles = points[:, 0]
    if args.summary is not None or summary.exists():
        angles = np.r_[angles, load_inclinations(summary)]
    angles = np.unique(angles)
    plt = pyplot(args.show)
    fig, ax = plt.subplots(figsize=(10, 6), layout="constrained")
    dots = ax.scatter(points[:, 0], points[:, 1], c=points[:, 2] / 60,
                      s=22, linewidths=0, cmap="viridis", vmin=0,
                      vmax=max(1, points[:, 2].max() / 60) if len(points) else 1)
    if len(points):
        fig.colorbar(dots, ax=ax, label="Pass duration (min)")
    ax.set(title=f"Pass elevation by inclination · {len(points)} passes",
           xlabel="Inclination (deg)", ylabel="Maximum pass elevation (deg)", ylim=(-2, 92))
    ax.set_yticks(np.arange(0, 91, 15))
    ax.set_axisbelow(True)
    ax.grid(alpha=0.25)
    if len(angles):
        margin = max(2, (angles[-1] - angles[0]) * 0.05)
        ax.set_xlim(max(-2, angles[0] - margin), min(182, angles[-1] + margin))
        ax.set_xticks(angles)
        if len(angles) > 20:
            ax.tick_params(axis="x", labelrotation=90, labelsize=8)
    else:
        ax.set_xlim(0, 180)
    if not len(points):
        ax.text(0.5, 0.5, "No passes recorded", transform=ax.transAxes, ha="center", va="center")
    return save_plot(fig, plt, args, render=render)


if __name__ == "__main__":
    run(main)
