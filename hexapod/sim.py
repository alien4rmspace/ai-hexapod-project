"""One hexapod simulation: model + controller + torque monitor + optional CSV log.

The controller drives the legs (actuators 0-17). The arm (actuators 18-23, when cfg.arm is on) holds the joint
targets given to set_arm_targets, starting at the stow, its servos' force limited to their stow caps (ruling SR6;
set_arm_torque_limits lifts them before the arm leaves the stow); set_grasp welds the item (cfg.arm_item) to the
gripper. The stowed forearm lies on its rest (the model's rest pair, ruling SR8): rest_force() is its push.
"""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import mujoco
import numpy as np

from cad import params as P

from . import arm as harm
from .config import LEG_NAMES, GaitParams, RobotConfig
from .controller import HexapodController, check_gait_params
from .model_builder import REST_FACE, REST_SEAT, load_model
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
        self._arm = slice(3 * len(LEG_NAMES), self.model.nu)  # the arm's actuators follow the legs' (none: empty)
        self._arm_forcerange = self.model.actuator_forcerange[self._arm].copy()   # as built: +-each servo's stall
        # the rest pair's two geom ids, as a contact's geom set ({-1} without the arm: no contact matches it)
        self._rest = {mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, g) for g in (REST_FACE, REST_SEAT)}
        self._grasp = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_EQUALITY, "grasp")  # -1: no item
        self._logger = CsvLogger(log_path, self.joint_names) if log_path is not None else None
        self.arm_targets = np.zeros(0)  # rad, ARM_JOINTS order; reset() stows the arm
        self.reset()

    @property
    def time(self) -> float:
        return float(self.data.time)

    @property
    def log_path(self) -> Path | None:
        return self._logger.path if self._logger is not None else None

    def reset(self) -> None:
        """Back to the `stand` keyframe: standing, the arm stowed (its targets too) on its servos' stow caps (ruling
        SR6), the item on the ground, let go."""
        key = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "stand")
        mujoco.mj_resetDataKeyframe(self.model, self.data, key)
        mujoco.mj_forward(self.model, self.data)
        self.arm_targets = harm.stow_pose() if self.cfg.arm else np.zeros(0)
        if self.cfg.arm:
            self.set_arm_torque_limits(harm.stow_torque_limits())

    def step(self) -> None:
        """Advance one control period."""
        targets = np.concatenate([self.controller.compute_targets(self.cfg.control_dt), self.arm_targets])
        self.data.ctrl[:] = targets
        for _ in range(self._substeps):
            mujoco.mj_step(self.model, self.data)
            self.monitor.update(servo_torques(self.model, self.data), self.model.opt.timestep)
        if self._logger is not None:
            self._logger.log(self.time, self.controller.gait, self.controller.command,
                             self.base_position(), self.base_rpy(), self.data.qpos[self._qadr],
                             targets, servo_torques(self.model, self.data))

    # --- the arm ------------------------------------------------------------
    def set_arm_targets(self, q: np.ndarray) -> None:
        """The arm's joint targets (6, rad, ARM_JOINTS order) from the next step on, clipped to the actuator ranges."""
        if not self.cfg.arm:
            raise ValueError("this robot has no arm (RobotConfig.arm is off)")
        q = np.asarray(q, dtype=float)
        if q.shape != (len(harm.ACTUATORS),):
            raise ValueError(f"{q.shape} arm targets for the {len(harm.ACTUATORS)} joints {harm.ARM_JOINTS}")
        lo, hi = self.model.actuator_ctrlrange[self._arm].T
        self.arm_targets = np.clip(q, lo, hi)

    def set_arm_torque_limits(self, limits: np.ndarray | None) -> None:
        """The arm servos' torque limits from now on: limits (6, N*m, ARM_JOINTS order; each at most its servo's stall,
        held to it if over) become the arm actuators' force ranges, +-limits, as the STS torque-limit register caps the
        real servos'; None gives back the built ranges (+-stall). reset() sets the stow caps (ruling SR6)."""
        if not self.cfg.arm:
            raise ValueError("this robot has no arm (RobotConfig.arm is off)")
        if limits is None:
            self.model.actuator_forcerange[self._arm] = self._arm_forcerange
            return
        limits = np.asarray(limits, dtype=float)
        if limits.shape != (len(harm.ACTUATORS),) or not np.all(limits >= 0):   # not any(< 0): NaN gets past it
            raise ValueError(f"torque limits {limits} aren't {len(harm.ACTUATORS)} N*m >= 0 for {harm.ARM_JOINTS}")
        limits = np.minimum(limits, self._arm_forcerange[:, 1])
        self.model.actuator_forcerange[self._arm] = np.column_stack([-limits, limits])

    def rest_force(self) -> float:
        """N: the stowed forearm's push on its rest now, the summed normal force (mj_contactForce's first component) of
        the active contacts between the rest's two geoms (ruling SR8); 0 when it's off the rest."""
        m, d = self.model, self.data
        total, force = 0.0, np.zeros(6)
        for i, c in enumerate(d.contact[:d.ncon]):
            if not c.exclude and {int(g) for g in c.geom} == self._rest:
                mujoco.mj_contactForce(m, d, i, force)
                total += force[0]
        return total

    def set_grasp(self, on: bool) -> bool:
        """Turns the grasp weld on or off and returns whether it's on. It turns on only with the grasp point (the
        arm_grasp site, where a held item's centre sits) within ARM_GRASP_RADIUS of the item's centre, and then holds
        the item where it is relative to the gripper."""
        if self._grasp < 0:
            raise ValueError("no item to grasp (RobotConfig.arm_item is None)")
        m, d, eq = self.model, self.data, self._grasp
        if not on:
            d.eq_active[eq] = 0
            return False
        if d.eq_active[eq]:
            return True
        mujoco.mj_kinematics(m, d)  # the poses at the current qpos (mj_step leaves them one substep behind)
        gripper, item = m.eq_obj1id[eq], m.eq_obj2id[eq]
        if np.linalg.norm(d.site("arm_grasp").xpos - d.xpos[item]) > P.ARM_GRASP_RADIUS / 1000:
            return False
        # MuJoCo's weld data: [0:3] the anchor on body2 (the item's centre), [3:6] the same point in body1's (the
        # gripper's) frame, [6:10] body2's orientation relative to body1, [10] torquescale (kept), [11] zeroed so
        # mj_setConst won't put back the model's qpos0 pose.
        rel_quat, gripper_inv = np.zeros(4), np.zeros(4)
        mujoco.mju_negQuat(gripper_inv, d.xquat[gripper])
        mujoco.mju_mulQuat(rel_quat, gripper_inv, d.xquat[item])
        m.eq_data[eq, 0:3] = 0.0
        m.eq_data[eq, 3:6] = d.xmat[gripper].reshape(3, 3).T @ (d.xpos[item] - d.xpos[gripper])
        m.eq_data[eq, 6:10] = rel_quat
        m.eq_data[eq, 11] = 0.0
        d.eq_active[eq] = 1
        return True

    def contacts(self, prefix: str = "arm_", skip_rest: bool = False) -> list[tuple[str, str]]:
        """The bodies touching now (active contacts), as (body, other body) name pairs, the first named with prefix
        (both: in name order); each pair once, sorted. The floor's body is "world". skip_rest leaves out the rest's
        contacts (the forearm on its rest pair, ruling SR8): "touch only the rest" is then an empty list."""
        m, d = self.model, self.data
        pairs = set()
        for c in d.contact[:d.ncon]:
            if c.exclude or (skip_rest and {int(g) for g in c.geom} == self._rest):
                continue
            a, b = sorted((m.body(m.geom_bodyid[g]).name for g in c.geom), key=lambda n: (not n.startswith(prefix), n))
            if a.startswith(prefix):
                pairs.add((a, b))
        return sorted(pairs)

    # --- state ----------------------------------------------------------------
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
