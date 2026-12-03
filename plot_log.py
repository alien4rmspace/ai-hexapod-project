"""Plot servo load from a run log: % of stall per servo over time (1 s RMS), with sustained limits.

One panel per leg joint (coxa, femur, tibia; the six legs in each), and one for each servo type among the arm's six joints
(the STS3215s, the STS3250) when the log has them.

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

from hexapod.config import JOINT_NAMES, LEG_NAMES, RobotConfig, arm_servo  # noqa: E402

RMS_WINDOW_S = 1.0  # same span as the live readout's time constant


def moving_average(values: np.ndarray, times: np.ndarray, window: float) -> np.ndarray:
    dt = np.median(np.diff(times)) if len(times) > 1 else window
    n = max(1, int(round(window / dt)))
    kernel = np.ones(n) / n
    # Trailing average; the first n-1 samples average over what exists so far.
    return np.convolve(values, kernel, mode="full")[: len(values)] * np.maximum(1, n / np.arange(1, len(values) + 1))


def moving_rms(values: np.ndarray, times: np.ndarray, window: float) -> np.ndarray:
    """Trailing RMS over `window` seconds: what heats the motor, so what the sustained limit is judged on."""
    return np.sqrt(moving_average(np.square(values), times, window))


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
    cfg = RobotConfig()
    # Each panel: a servo type, its title, and the actuators in it (a CSV column prefix and the legend's label).
    panels = [(servo, jname, [(f"{leg}_{jname}", leg) for leg in LEG_NAMES])
              for jname, servo in zip(JOINT_NAMES, cfg.servos())]
    arm = [c.removesuffix("_torque") for c in rows[0] if c.startswith("arm_") and c.endswith("_torque")]
    by_servo = {}  # the arm's actuators per distinct servo spec, in first-seen order (spec S1)
    for name in arm:
        by_servo.setdefault(arm_servo(name.removeprefix("arm_")), []).append((name, name.removeprefix("arm_")))
    panels += [(servo, "arm", actuators) for servo, actuators in by_servo.items()]

    fig, axes = plt.subplots(len(panels), 1, figsize=(11, 3 * len(panels)), sharex=True)
    for ax, (servo, title, actuators) in zip(axes, panels):
        for column, label in actuators:
            torque = np.array([float(r[f"{column}_torque"]) for r in rows])
            pct = np.abs(torque) / servo.stall_torque * 100
            ax.plot(t, moving_rms(pct, t, RMS_WINDOW_S), label=label, linewidth=1.4)
        limit = servo.sustained_fraction * 100
        ax.axhline(limit, color="crimson", linestyle="--", linewidth=1)
        ax.text(t[0], limit, f" sustained limit {limit:.0f}%", color="crimson", va="bottom", fontsize=8)
        ax.set_ylabel(f"{title} ({servo.name})\n% of stall, 1 s RMS")
        ax.set_ylim(0, max(limit * 1.4, ax.get_ylim()[1]))
        ax.grid(alpha=0.3)
    axes[0].legend(ncol=6, fontsize=8, loc="upper right")
    for ax in axes[len(JOINT_NAMES):]:
        ax.legend(ncol=6, fontsize=8, loc="upper right")
    axes[-1].set_xlabel("time (s)")
    fig.suptitle(f"Servo load — {args.csv.name} — gait: {', '.join(gaits)}")
    fig.tight_layout()
    out = args.csv.with_suffix(".png")
    fig.savefig(out, dpi=120)
    print(f"Plot: {out.resolve()}")


if __name__ == "__main__":
    main()
