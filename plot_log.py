"""Plot servo load from a run log: % of stall per servo over time, with sustained limits.

Example:
    python plot_log.py logs/run_20261124_153000.csv
Saves a PNG next to the CSV.
"""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig  # noqa: E402

AVERAGE_WINDOW_S = 1.0  # same smoothing as the live readout


def moving_average(values: np.ndarray, times: np.ndarray, window: float) -> np.ndarray:
    dt = np.median(np.diff(times)) if len(times) > 1 else window
    n = max(1, int(round(window / dt)))
    kernel = np.ones(n) / n
    # Trailing average; the first n-1 samples average over what exists so far.
    return np.convolve(values, kernel, mode="full")[: len(values)] * np.maximum(1, n / np.arange(1, len(values) + 1))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", type=Path)
    args = parser.parse_args()

    with open(args.csv, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        raise SystemExit(f"{args.csv} has no data rows")
    t = np.array([float(r["time"]) for r in rows])
    gaits = sorted({r["gait"] for r in rows})
    servos = RobotConfig().servos()

    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    for ax, jname, servo in zip(axes, JOINT_NAMES, servos):
        for leg in LEG_NAMES:
            torque = np.array([float(r[f"{leg}_{jname}_torque"]) for r in rows])
            pct = np.abs(torque) / servo.stall_torque * 100
            ax.plot(t, moving_average(pct, t, AVERAGE_WINDOW_S), label=leg, linewidth=1.4)
        limit = servo.sustained_fraction * 100
        ax.axhline(limit, color="crimson", linestyle="--", linewidth=1)
        ax.text(t[0], limit, f" sustained limit {limit:.0f}%", color="crimson", va="bottom", fontsize=8)
        ax.set_ylabel(f"{jname} ({servo.name})\n% of stall, 1 s avg")
        ax.set_ylim(0, max(limit * 1.4, ax.get_ylim()[1]))
        ax.grid(alpha=0.3)
    axes[0].legend(ncol=6, fontsize=8, loc="upper right")
    axes[-1].set_xlabel("time (s)")
    fig.suptitle(f"Servo load — {args.csv.name} — gait: {', '.join(gaits)}")
    fig.tight_layout()
    out = args.csv.with_suffix(".png")
    fig.savefig(out, dpi=120)
    print(f"Plot: {out.resolve()}")


if __name__ == "__main__":
    main()
