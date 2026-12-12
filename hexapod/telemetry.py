"""Servo torque readout against stall / sustained limits, a point's peak acceleration, and CSV run logs."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Sequence

import mujoco
import numpy as np

from .arm import GRAVITY
from .config import JOINT_NAMES, RobotConfig, ServoSpec, arm_servo


def servo_for(actuator: str, cfg: RobotConfig) -> ServoSpec:
    """The servo behind an actuator, by name: <leg>_coxa, _femur and _tibia the legs' three, arm_<joint> the arm's."""
    if actuator.startswith("arm_"):
        return arm_servo(actuator.removeprefix("arm_"))
    joint = actuator.rsplit("_", 1)[-1]
    if joint not in JOINT_NAMES:
        raise ValueError(f"no servo for the actuator {actuator!r}")
    return cfg.servos()[JOINT_NAMES.index(joint)]


def servo_torques(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """Total motor torque per servo: drive output (the `_load` sensor) minus back-EMF damping.

    Uses qfrc_damper, which MuJoCo computes in the same pass as actuator_force; data.qvel has
    already been advanced by mj_step and would be one timestep out of sync.
    """
    dofs = model.jnt_dofadr[model.actuator_trnid[:, 0]]
    return data.actuator_force + data.qfrc_damper[dofs]


def peak_accel_g(acc: np.ndarray, dt: float, window: float = 0.05) -> float:
    """The largest |a - g| over a run, in g (1.0 at rest): what a point's load feels, gravity included (rule 5 of the
    carry design: the grip's 2 g). acc is the point's acceleration a, (n, 3) m/s^2 in the world frame, zero at rest
    (not an accelerometer's reading, which is a - g already), sampled every dt s; g is GRAVITY down -z. Each sample is
    first averaged over window s (each run of round(window / dt) samples, or all n if fewer), so a foot strike's
    single-step spike counts for its share of the window only."""
    acc = np.asarray(acc, dtype=float).reshape(-1, 3)
    n = max(1, min(len(acc), round(window / dt)))
    kernel = np.full(n, 1.0 / n)
    mean = np.column_stack([np.convolve(acc[:, i], kernel, mode="valid") for i in range(3)])
    return float(np.linalg.norm(mean - (0.0, 0.0, -GRAVITY), axis=1).max() / GRAVITY)


class TorqueMonitor:
    """Tracks |torque| as % of stall: now, a moving RMS (time_constant), the all-time peak,
    and a recent peak that decays over peak_hold seconds (what the viewer shows).

    The sustained limit is judged on the RMS: motor heating goes with current squared, and the
    torque follows the current, so a load that swings between high and low heats the motor more
    than its plain average suggests."""

    def __init__(self, names: Sequence[str], stall: np.ndarray, sustained: np.ndarray,
                 time_constant: float = 1.0, peak_hold: float = 2.0):
        self.names = list(names)
        self.stall = np.asarray(stall, dtype=float)
        self.sustained = np.asarray(sustained, dtype=float)
        self.time_constant = time_constant
        self.peak_hold = peak_hold
        n = len(self.names)
        self.pct_now = np.zeros(n)
        self._pct_mean_square = np.zeros(n)
        self.pct_peak = np.zeros(n)
        self.pct_recent_peak = np.zeros(n)

    @classmethod
    def from_model(cls, model: mujoco.MjModel, cfg: RobotConfig) -> "TorqueMonitor":
        names = [model.actuator(i).name for i in range(model.nu)]
        servos = [servo_for(name, cfg) for name in names]
        stall = np.array([s.stall_torque for s in servos])
        sustained = np.array([s.sustained_fraction for s in servos])
        return cls(names, stall, sustained)

    def update(self, torques: np.ndarray, dt: float) -> None:
        pct = np.abs(torques) / self.stall * 100.0
        alpha = 1.0 - math.exp(-dt / self.time_constant)
        self.pct_now = pct
        self._pct_mean_square += alpha * (pct * pct - self._pct_mean_square)
        self.pct_peak = np.maximum(self.pct_peak, pct)
        self.pct_recent_peak = np.maximum(pct, self.pct_recent_peak * math.exp(-dt / self.peak_hold))

    @property
    def pct_rms(self) -> np.ndarray:
        """Each servo's RMS load, % of stall, over the last time_constant seconds (exponentially weighted)."""
        return np.sqrt(self._pct_mean_square)

    def _over_mask(self) -> np.ndarray:
        return self.pct_rms > self.sustained * 100.0

    def over_limit(self) -> list[str]:
        return [name for name, over in zip(self.names, self._over_mask()) if over]

    def columns(self) -> tuple[str, str]:
        """Two text columns for the viewer: leg names (the arm's rows name their joints), and 'rms/peak' % per servo.

        rms is the 1 s RMS, peak the recent peak (decays over peak_hold seconds);
        '!' marks a servo whose RMS is over its sustained limit.
        """
        over, rms = self._over_mask(), self.pct_rms
        labels = ["Load % rms/peak"]
        values = ["coxa      femur      tibia"]
        for start in range(0, len(self.names), 3):
            group = self.names[start:start + 3]
            if group[0].startswith("arm_"):
                labels.append("arm " + "/".join(name.removeprefix("arm_") for name in group))
            else:
                labels.append(group[0].split("_")[0])
            cells = []
            for i in range(start, min(start + 3, len(self.names))):
                mark = "!" if over[i] else " "
                cells.append(f"{rms[i]:3.0f}/{self.pct_recent_peak[i]:3.0f}{mark}")
            values.append("  ".join(cells))
        return "\n".join(labels), "\n".join(values)

    def report(self) -> str:
        labels, values = self.columns()
        return "\n".join(f"{a:<16}{b}" for a, b in zip(labels.splitlines(), values.splitlines()))


class CsvLogger:
    """Writes one row per control step; flushes every row so a closed window loses nothing."""

    def __init__(self, path: str | Path, joint_names: Sequence[str]):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fh)
        header = ["time", "gait", "cmd_vx", "cmd_vy", "cmd_wz", "x", "y", "z", "roll", "pitch", "yaw"]
        for name in joint_names:
            header += [f"{name}_q", f"{name}_target", f"{name}_torque"]
        self._writer.writerow(header)
        self._fh.flush()

    def log(self, t: float, gait: str, command: Sequence[float], base_pos: np.ndarray,
            base_rpy: np.ndarray, q: np.ndarray, targets: np.ndarray, torques: np.ndarray) -> None:
        row = [f"{t:.4f}", gait]
        row += [f"{v:.6g}" for v in (*command, *base_pos, *base_rpy)]
        for qi, ti, tau in zip(q, targets, torques):
            row += [f"{qi:.6g}", f"{ti:.6g}", f"{tau:.6g}"]
        self._writer.writerow(row)
        self._fh.flush()

    def close(self) -> None:
        if not self._fh.closed:
            self._fh.close()

    def __enter__(self) -> "CsvLogger":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
