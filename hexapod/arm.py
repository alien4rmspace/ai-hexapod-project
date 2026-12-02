"""The SO-101 arm's kinematics and statics, numpy only: the CAD (cad.arm, its stow and pick reports) and the sim share
them.

Units are SI (m, rad, kg, N*m), in the torso frame: x forward, y left, z up, z = 0 at the femur axes. params.py is in
mm, deg and g, converted here. The arm is the official model's (cad.so101 parses the committed XML: the body chain,
the joint axes and ranges, the inertials and the `gripperframe` site), so nothing is transcribed by hand. Its
placement is params': the official `base` frame is level, a translation only (`mount_transform`), and puts the
`shoulder` frame (the pan output, its z axis down the pan axis) at (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z). At pan
0 the arm faces +x.

The tool point is the `gripperframe` site on the gripper body, at the fixed jaw's tip (its inner face). The site's x
axis is the approach axis: it points out of the jaws, along the gripper body's -z (the wrist-roll axis, toward the
fingertips; test_approach_axis_runs_out_of_the_jaws). The gripper points straight down when it is (0, 0, -1).
"""
from __future__ import annotations

import functools
import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

from cad import params as P
from cad import so101

from .config import GaitParams, RobotConfig, leg_mounts

ARM_JOINTS: tuple[str, ...] = so101.joint_names()
ACTUATORS: tuple[str, ...] = tuple("arm_" + j for j in ARM_JOINTS)
GRAVITY = 9.81             # m/s^2 along -z: MuJoCo's default, the sim's
TOOL_SITE = "gripperframe"
_DOWN = np.array([0.0, 0.0, -1.0])
_ROLL = ARM_JOINTS.index("wrist_roll")
_MM = 1000.0               # mm per m: params.py is in mm

# solve_ik: damped least squares on central-difference Jacobians over the five arm joints (not the gripper)
IK_JOINTS = 5
IK_LEAN_DEG = 20.0         # solve_ik(down=True) aims the approach axis this far off straight down, its tip away from
                           # the pan axis (toward the target): within ARM_PICK_TILT_MAX_DEG, and it brings the wrist
                           # nearer the shoulder. The 150 g holding torque at the pick zone's far edge drops from 1.04
                           # N*m pointing straight down to 0.94, under the STS3215's sustained 0.97
IK_DOWN_WEIGHT = 0.05      # m per unit of the approach axis' error from that aim: about 50 mm per radian
IK_ROLL_WEIGHT = 0.01      # m per rad of the wrist roll from its start: the roll only swings the tool point's 7.9 mm
                           # offset from its axis (the pan can do the same), so it would drift; this holds it
IK_DAMPING = 1e-3          # m: the damping's lambda, in the residual's units
IK_MAX_STEP = 0.1          # rad: the most any joint moves in one step
IK_FD_STEP = 1e-7          # rad: the Jacobian's central-difference step
IK_ITERS = 200
IK_STOP = 1e-10            # rad: a step this small ends the iteration


# --- frames ---

def _quat_matrix(quat: Sequence[float]) -> np.ndarray:
    """A MuJoCo quaternion (w, x, y, z), normalised as MuJoCo does when it compiles, as a 3x3 rotation."""
    w, x, y, z = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _pose(pos: Sequence[float], quat: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = _quat_matrix(quat), pos
    return t


def _turn(axis: Sequence[float], rad: float) -> np.ndarray:
    """A turn by rad about axis (a joint's, in its body's frame), 4x4."""
    k = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    t = np.eye(4)
    t[:3, :3] = np.eye(3) + math.sin(rad) * cross + (1 - math.cos(rad)) * cross @ cross
    return t


@functools.cache
def _chain() -> tuple[tuple[so101.Link, np.ndarray, int | None], ...]:
    """Per official link, base first: the link, its frame in its parent's at joint angle 0, and its joint's index in
    ARM_JOINTS (None for the base)."""
    return tuple((l, _pose(l.pos, l.quat), None if l.joint is None else ARM_JOINTS.index(l.joint))
                 for l in so101.links())


def _angles(q: Sequence[float]) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    if q.shape != (len(ARM_JOINTS),):
        raise ValueError(f"{q.shape} joint angles for the {len(ARM_JOINTS)} joints {ARM_JOINTS}")
    return q


def joint_limits() -> np.ndarray:
    """(6, 2) rad, ARM_JOINTS order: the official ranges, the pan's clipped to +-ARM_PAN_RANGE_DEG."""
    lim = np.array([l.range_rad for l, _, j in _chain() if j is not None])
    pan = math.radians(P.ARM_PAN_RANGE_DEG)
    lim[0] = max(lim[0, 0], -pan), min(lim[0, 1], pan)
    return lim


def mount_transform(pan_z_mm: float | None = None) -> np.ndarray:
    """The official `base` frame in the torso frame (4x4, m): a translation that puts the `shoulder` frame (the pan
    output) at (ARM_PAD_X, 0, BODY_TOP_Z + pan_z_mm), pan_z_mm defaulting to ARM_BASE_PAN_Z."""
    pan_z = P.ARM_BASE_PAN_Z if pan_z_mm is None else float(pan_z_mm)
    shoulder = next(l for l, _, _ in _chain() if l.parent == "base")
    t = np.eye(4)
    t[:3, 3] = np.array([P.ARM_PAD_X, 0.0, P.BODY_TOP_Z + pan_z]) / _MM - np.array(shoulder.pos)
    return t


def link_transforms(q: Sequence[float], pan_z_mm: float | None = None) -> dict[str, np.ndarray]:
    """Each official link's frame in the torso frame (4x4, m), base first, at the joint angles q (rad, ARM_JOINTS
    order, the gripper's too); the base at mount_transform(pan_z_mm)."""
    q = _angles(q)
    out: dict[str, np.ndarray] = {}
    for link, fixed, j in _chain():
        t = (mount_transform(pan_z_mm) if link.parent is None else out[link.parent]) @ fixed
        out[link.name] = t if j is None else t @ _turn(link.axis, q[j])
    return out


@functools.cache
def _site() -> tuple[str, np.ndarray]:
    body, pos, quat = so101.site(TOOL_SITE)
    return body, _pose(pos, quat)


def tool_transform(q: Sequence[float]) -> np.ndarray:
    """The tool point's frame (the `gripperframe` site) in the torso frame, 4x4, m; its x axis is the approach axis."""
    body, site = _site()
    return link_transforms(q)[body] @ site


def _tilt_deg(tool: np.ndarray) -> float:
    """A tool_transform's approach axis from straight down, deg."""
    return math.degrees(math.acos(float(np.clip(tool[:3, 0] @ _DOWN, -1.0, 1.0))))


# --- statics ---

@functools.cache
def _subtrees() -> dict[str, frozenset[str]]:
    """Each link's name -> its own and its descendants' (the bodies its joint carries)."""
    out: dict[str, frozenset[str]] = {}
    for link, _, _ in reversed(_chain()):          # links() lists every parent before its children
        out[link.name] = frozenset([link.name]).union(*(out[c.name] for c, _, _ in _chain() if c.parent == link.name))
    return out


def holding_torques(q: Sequence[float], item_kg: float = 0.0) -> np.ndarray:
    """The static torque (N*m) each of the 6 joints holds at q against gravity (-z, GRAVITY), the body level, an item
    of item_kg at the tool point: MuJoCo's sign (qfrc_bias, the torque the actuator applies)."""
    frames = link_transforms(q)
    body, site = _site()
    loads = [(l.inertial.mass, frames[l.name][:3, :3] @ l.inertial.com + frames[l.name][:3, 3], l.name)
             for l, _, _ in _chain()]
    if item_kg:
        loads.append((float(item_kg), (frames[body] @ site)[:3, 3], body))
    tau = np.zeros(len(ARM_JOINTS))
    for link, _, j in _chain():
        if j is None:
            continue
        frame, carried = frames[link.name], _subtrees()[link.name]
        axis, anchor = frame[:3, :3] @ np.asarray(link.axis, dtype=float), frame[:3, 3]
        tau[j] = sum(mass * GRAVITY * np.cross(axis, point - anchor)[2] for mass, point, owner in loads
                     if owner in carried)
    return tau


# --- inverse kinematics ---

@dataclass
class IKResult:
    q: np.ndarray           # rad, all 6 joints (the gripper's as given)
    error: float            # m: the tool point's distance to the target
    tilt_deg: float         # the approach axis from straight down
    ok: bool                # error <= ARM_IK_TOL (mm), tilt <= ARM_PICK_TILT_MAX_DEG, q within joint_limits()


def _pan_axis() -> tuple[np.ndarray, np.ndarray]:
    """The pan axis in the torso frame: a point on it (the pan output) and its direction (the shoulder's z, down)."""
    shoulder = link_transforms(np.zeros(len(ARM_JOINTS)))["shoulder"]
    return shoulder[:3, 3], shoulder[:3, 2]


def _aim(target: np.ndarray) -> np.ndarray:
    """Where solve_ik(down=True) points the approach axis: straight down, leaned IK_LEAN_DEG toward the target's side
    of the pan axis (straight down for a target on the axis)."""
    out = target[:2] - _pan_axis()[0][:2]
    reach = np.linalg.norm(out)
    if reach < 1e-9:
        return _DOWN
    lean = math.radians(IK_LEAN_DEG)
    return math.cos(lean) * _DOWN + math.sin(lean) * np.append(out / reach, 0.0)


def _residual(q: np.ndarray, target: np.ndarray, aim: np.ndarray | None, roll: float) -> np.ndarray:
    tool = tool_transform(q)
    r = [tool[:3, 3] - target, [IK_ROLL_WEIGHT * (q[_ROLL] - roll)]]
    return np.concatenate(r if aim is None else r + [IK_DOWN_WEIGHT * (tool[:3, 0] - aim)])


def _seed(target: np.ndarray) -> np.ndarray:
    """solve_ik's default start: the pan toward the target, the rest at 0 (the arm out level, the gripper along it).
    The pan axis points down, so a positive pan turns the arm toward -y."""
    point, axis = _pan_axis()
    q = np.zeros(len(ARM_JOINTS))
    q[0] = axis[2] * math.atan2(target[1] - point[1], target[0] - point[0])
    return q


def _dls(target: np.ndarray, q: np.ndarray, aim: np.ndarray | None, lim: np.ndarray) -> np.ndarray:
    """Damped least squares from q over the IK_JOINTS arm joints, each step at most IK_MAX_STEP and clipped to lim."""
    n, roll = IK_JOINTS, q[_ROLL]
    for _ in range(IK_ITERS):
        r = _residual(q, target, aim, roll)
        jac = np.empty((len(r), n))
        for k in range(n):
            dq = np.zeros(len(q))
            dq[k] = IK_FD_STEP
            jac[:, k] = (_residual(q + dq, target, aim, roll) - _residual(q - dq, target, aim, roll)) / (2 * IK_FD_STEP)
        step = jac.T @ np.linalg.solve(jac @ jac.T + IK_DAMPING ** 2 * np.eye(len(r)), -r)
        if (big := np.abs(step).max()) > IK_MAX_STEP:
            step *= IK_MAX_STEP / big
        new = q.copy()
        new[:n] = np.clip(q[:n] + step, lim[:n, 0], lim[:n, 1])
        q, moved = new, np.abs(new - q).max()
        if moved < IK_STOP:
            break
    return q


def _result(q: np.ndarray, target: np.ndarray, lim: np.ndarray) -> IKResult:
    tool = tool_transform(q)
    error, tilt = float(np.linalg.norm(tool[:3, 3] - target)), _tilt_deg(tool)
    inside = bool(np.all(q >= lim[:, 0]) and np.all(q <= lim[:, 1]))
    return IKResult(q, error, tilt, error * _MM <= P.ARM_IK_TOL and tilt <= P.ARM_PICK_TILT_MAX_DEG and inside)


def solve_ik(target: np.ndarray, q0: np.ndarray | None = None, down: bool = True) -> IKResult:
    """Joint angles that put the tool point at target (torso frame, m): damped least squares on numerical Jacobians
    over the five arm joints, from q0 (6 angles) or else _seed(target), clipped to joint_limits(). down also aims the
    approach axis down, leaned IK_LEAN_DEG outward (_aim). The gripper keeps q0's value (0 without q0). When the solve
    from q0 isn't ok, a solve from _seed(target) is tried too, and the better of the two returned."""
    target = np.asarray(target, dtype=float)
    lim, aim = joint_limits(), (_aim(target) if down else None)
    starts = [_seed(target)] if q0 is None else [_angles(q0).copy(), _seed(target)]
    best = None
    for start in starts:
        start[-1] = starts[0][-1]                      # the gripper: q0's
        r = _result(_dls(target, np.clip(start, lim[:, 0], lim[:, 1]), aim, lim), target, lim)
        if best is None or (r.ok, -r.error) > (best.ok, -best.error):
            best = r
        if best.ok:
            break
    return best


# --- the pick zone and the stow ---

def front_feet_x() -> float:
    """The front feet's x (m) at the walk stance, where the gait puts them: COXA_LEN + WALK_REACH out from each hip
    along its leg's yaw."""
    reach = GaitParams().stance_reach
    return max(m.hip_xy[0] + reach * math.cos(m.yaw) for m in leg_mounts(RobotConfig(mass_props=None)))


def pick_targets() -> list[np.ndarray]:
    """The reach check's tool targets (torso frame, m): an ARM_PICK_GRID x ARM_PICK_GRID grid over ARM_PICK_X by
    ARM_PICK_Y, ARM_PICK_TOOL_Z above the ground at the walk stance (WALK_HEIGHT below the femur axes)."""
    z = (P.ARM_PICK_TOOL_Z - P.WALK_HEIGHT) / _MM
    return [np.array([x / _MM, y / _MM, z]) for x in np.linspace(*P.ARM_PICK_X, P.ARM_PICK_GRID)
            for y in np.linspace(*P.ARM_PICK_Y, P.ARM_PICK_GRID)]


def stow_pose() -> np.ndarray:
    """The stowed arm's joint angles (rad, ARM_JOINTS order), from params.ARM_STOW_DEG (Task 4 adds it)."""
    deg = getattr(P, "ARM_STOW_DEG", None)
    if deg is None:
        raise NotImplementedError("params.ARM_STOW_DEG isn't set yet (the stow search, Task 4)")
    return np.radians(np.asarray(deg, dtype=float))
