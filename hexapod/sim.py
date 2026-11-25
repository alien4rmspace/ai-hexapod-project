"""One hexapod simulation: model + controller + torque monitor + optional CSV log."""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import mujoco
import numpy as np

from .config import GaitParams, RobotConfig
from .controller import HexapodController, check_gait_params
from .model_builder import load_model
from .telemetry import CsvLogger, TorqueMonitor, servo_torques


class Simulation:
    def __init__(self, cfg: RobotConfig | None = None, gait_params: GaitParams | None = None,
                 gait: str = "tripod", terrain: str = "flat", log_path: str | Path | None = None,
                 seed: int = 0):
        self.cfg = cfg if cfg is not None else RobotConfig()
        gait_params = dataclasses.replace(gait_params) if gait_params is not None else GaitParams()
        check_gait_params(self.cfg, gait_params)
        self.model = load_model(self.cfg, gait_params, terrain, seed)
        self.data = mujoco.MjData(self.model)
        self.controller = HexapodController(self.model, self.cfg, gait_params, gait)
        self.monitor = TorqueMonitor.from_model(self.model, self.cfg)
        self.joint_names = [self.model.actuator(i).name for i in range(self.model.nu)]
        self._substeps = max(1, round(self.cfg.control_dt / self.cfg.timestep))
        self._qadr = self.model.jnt_qposadr[self.model.actuator_trnid[:, 0]]
        self._logger = CsvLogger(log_path, self.joint_names) if log_path is not None else None
        self.reset()

    @property
    def time(self) -> float:
        return float(self.data.time)

    @property
    def log_path(self) -> Path | None:
        return self._logger.path if self._logger is not None else None

    def reset(self) -> None:
        key = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "stand")
        mujoco.mj_resetDataKeyframe(self.model, self.data, key)
        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        """Advance one control period."""
        targets = self.controller.compute_targets(self.cfg.control_dt)
        self.data.ctrl[:] = targets
        for _ in range(self._substeps):
            mujoco.mj_step(self.model, self.data)
            self.monitor.update(servo_torques(self.model, self.data), self.model.opt.timestep)
        if self._logger is not None:
            self._logger.log(self.time, self.controller.gait, self.controller.command,
                             self.base_position(), self.base_rpy(), self.data.qpos[self._qadr],
                             targets, servo_torques(self.model, self.data))

    def base_position(self) -> np.ndarray:
        return self.data.qpos[0:3].copy()

    def base_rpy(self) -> np.ndarray:
        w, x, y, z = self.data.qpos[3:7]
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return np.array([roll, pitch, yaw])

    def close(self) -> None:
        if self._logger is not None:
            self._logger.close()
