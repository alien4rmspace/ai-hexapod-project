"""Turns a velocity command into the 18 leg servo targets: gait -> foot targets -> IK. (The arm's are Simulation's.)"""

from __future__ import annotations

import dataclasses

import mujoco
import numpy as np

from .config import GaitParams, RobotConfig, leg_mounts
from .gaits import GaitGenerator
from .kinematics import body_to_leg, leg_ik


def check_gait_params(cfg: RobotConfig, params: GaitParams) -> None:
    """Raise ValueError with a readable message if the gait settings can't work on this robot."""
    if params.cycle_time <= 0:
        raise ValueError(f"cycle time must be positive (got {params.cycle_time} s)")
    if params.max_stride <= 0:
        raise ValueError(f"stride must be positive (got {params.max_stride} m)")
    if params.step_height < 0:
        raise ValueError(f"step height can't be negative (got {params.step_height} m)")
    lo, hi = params.min_body_height, params.max_body_height
    if not lo <= params.body_height <= hi:
        raise ValueError(f"body height must be between {lo} and {hi} m (got {params.body_height} m)")
    # Every foot position the gait can ask for (stride extremes, swing peak) at every body height
    # the keys can reach must be inside the leg's workspace and joint ranges.
    reach, half = params.stance_reach, params.max_stride / 2
    ranges = np.radians(cfg.joint_ranges_deg())
    for h in sorted({lo, params.body_height, hi}):
        ground = -h + cfg.foot_radius
        for x, y, z in ((reach + half, 0, ground), (reach - half, 0, ground), (reach, half, ground),
                        (reach, -half, ground), (reach, 0, ground + params.step_height)):
            angles, ok = leg_ik(np.array([x, y, z]), cfg)
            in_range = np.all((angles >= ranges[:, 0]) & (angles <= ranges[:, 1]))
            if not (ok and in_range):
                raise ValueError(
                    f"reach {reach} m with stride {params.max_stride} m and step height "
                    f"{params.step_height} m is outside the leg's workspace at body height {h} m")


class HexapodController:
    max_linear_accel = 0.5  # m/s^2
    max_yaw_accel = 1.5  # rad/s^2
    max_height_rate = 0.05  # m/s

    def __init__(self, model: mujoco.MjModel, cfg: RobotConfig, gait_params: GaitParams,
                 gait: str = "tripod"):
        check_gait_params(cfg, gait_params)
        self.cfg = cfg
        self.params = dataclasses.replace(gait_params)  # private copy; body height changes live
        self.unreachable_steps = 0  # control steps where some foot target was out of reach
        self._mounts = leg_mounts(cfg)
        self._gen = GaitGenerator(self._mounts, self.params, gait)
        legs = 3 * len(self._mounts)  # the legs' actuators come first; the arm's, if any, follow
        self._ctrl_lo = model.actuator_ctrlrange[:legs, 0].copy()
        self._ctrl_hi = model.actuator_ctrlrange[:legs, 1].copy()
        self._target_cmd = np.zeros(3)
        self._cmd = np.zeros(3)
        self._height_target = self.params.body_height
        self._stance = np.ones(len(self._mounts), dtype=bool)

    # --- commands -------------------------------------------------------
    def set_command(self, vx: float, vy: float, wz: float) -> None:
        self._target_cmd = np.array([vx, vy, wz], dtype=float)

    @property
    def command(self) -> tuple[float, float, float]:
        return tuple(float(v) for v in self._cmd)

    @property
    def target_command(self) -> tuple[float, float, float]:
        return tuple(float(v) for v in self._target_cmd)

    def clamp_command(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        """The command scaled down to what the current gait's stride allows."""
        return self._gen.clamp_command(vx, vy, wz)

    def set_gait(self, name: str) -> None:
        self._gen.set_gait(name)

    @property
    def gait(self) -> str:
        return self._gen.gait

    def set_body_height(self, h: float) -> float:
        self._height_target = min(max(h, self.params.min_body_height), self.params.max_body_height)
        return self._height_target

    @property
    def body_height(self) -> float:
        return self.params.body_height

    @property
    def stance(self) -> np.ndarray:
        return self._stance.copy()

    # --- control step ---------------------------------------------------
    def _smooth(self, dt: float) -> None:
        goal = np.array(self._gen.clamp_command(*self._target_cmd))
        limits = np.array([self.max_linear_accel, self.max_linear_accel, self.max_yaw_accel]) * dt
        self._cmd += np.clip(goal - self._cmd, -limits, limits)
        dh = self._height_target - self.params.body_height
        step = self.max_height_rate * dt
        self.params.body_height += min(max(dh, -step), step)

    def compute_targets(self, dt: float) -> np.ndarray:
        self._smooth(dt)
        feet, self._stance = self._gen.update(dt, *self._cmd)
        ground_z = -self.params.body_height + self.cfg.foot_radius
        targets = np.empty(3 * len(self._mounts))
        all_reachable = True
        for i, mount in enumerate(self._mounts):
            p_body = np.array([feet[i, 0], feet[i, 1], ground_z + feet[i, 2]])
            angles, ok = leg_ik(body_to_leg(p_body, mount), self.cfg)
            all_reachable &= ok
            targets[3 * i: 3 * i + 3] = angles
        if not all_reachable:
            self.unreachable_steps += 1
        return np.clip(targets, self._ctrl_lo, self._ctrl_hi)
