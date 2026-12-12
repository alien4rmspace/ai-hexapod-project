"""The SO-101 arm's kinematics and statics, numpy only: the CAD (cad.arm, its stow and pick reports) and the sim share
them.

Units are SI (m, rad, kg, N*m), in the torso frame: x forward, y left, z up, z = 0 at the femur axes. params.py is in
mm, deg and g, converted here. The arm is the official model's (cad.so101 parses the committed XML: the body chain,
the joint axes and ranges, the inertials and the `gripperframe` site), so nothing is transcribed by hand. Its
placement is params': the official `base` frame is level, a translation only (`mount_transform`), and puts the
`shoulder` frame (the pan output, its z axis down the pan axis) at (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z). At pan
0 the arm faces +x.

A link may follow another link's joint (a mimic: jaw B of the twin-jaw gripper turns at minus the gripper's angle,
ruling R6). It turns at its multiplier times that joint's angle and has no servo, so ARM_JOINTS, joint_limits() and
holding_torques() stay the six servos' (its torque goes to the joint it follows); mimic_angles() gives its angle and
adjacent() counts it with the link that joint turns.

The tool point is the `gripperframe` site on the gripper body, on the twin jaws' mirror plane, midway across their
claws and `CLAW_GRIP_DEPTH` back from the fingertips (cad.so101.site moves the official site there for the twin-jaw
gripper: P.TWIN_TOOL_POS, spec G8 of the twin-jaw design). Both jaws close on it, so a held item's centre is the tool
point (GRASP_OFFSET is 0; the sim's arm_grasp site). The site's x axis is the approach axis: it points out of the jaws,
along the gripper body's -z (the wrist-roll axis, toward the fingertips; test_approach_axis_runs_out_of_the_jaws). The
gripper points straight down when it is (0, 0, -1). Its z axis is the jaws' closing axis, square to the mirror plane.
The wrist roll's range is the window over which the jaws clear the wrist (P.TWIN_WRIST_ROLL_DEG, ruling S31): over a
half turn, as the twin gripper is the same turned a half turn (its jaws swap), so every grasp has a roll inside it.

PickScript plays the pick in the sim (spec D6, D10); it only drives a Simulation, so this module stays free of MuJoCo.
"""
from __future__ import annotations

import dataclasses
import functools
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Generator, Iterator, Sequence

import numpy as np

from cad import params as P
from cad import so101

from .config import GaitParams, RobotConfig, arm_servos, leg_mounts

if TYPE_CHECKING:
    from .sim import Simulation

ARM_JOINTS: tuple[str, ...] = so101.joint_names()
ACTUATORS: tuple[str, ...] = tuple("arm_" + j for j in ARM_JOINTS)
GRAVITY = 9.81             # m/s^2 along -z: MuJoCo's default, the sim's
TOOL_SITE = "gripperframe"
_DOWN = np.array([0.0, 0.0, -1.0])
_ELBOW = ARM_JOINTS.index("elbow_flex")
_ROLL = ARM_JOINTS.index("wrist_roll")
_GRIPPER = ARM_JOINTS.index("gripper")
_MM = 1000.0               # mm per m: params.py is in mm
GRASP_OFFSET = 0.0         # m: a held item's centre from the tool point along the closing axis: none, the two jaws
                           # close on the mirror plane, symmetric about the item's centre (ruling R12)

# solve_ik: damped least squares on central-difference Jacobians over the five arm joints (not the gripper)
IK_JOINTS = 5
IK_LEAN_DEG = 20.0         # solve_ik(down=True) aims the approach axis this far off straight down, its tip away from
                           # the pan axis (toward the target): within ARM_PICK_TILT_MAX_DEG, and it brings the wrist
                           # nearer the shoulder. Chosen when the shoulder lift was an STS3215: its 150 g holding
                           # torque at the pick zone's far edge dropped from 1.04 N*m pointing straight down to 0.94,
                           # under that servo's sustained 0.97. With the STS3250 (1.57 sustained) straight down would
                           # pass; the lean stays so the pick's poses and its script don't change (spec S1)
IK_DOWN_WEIGHT = 0.02      # m per unit of the approach axis' error from that aim: about 20 mm per radian. The tool
                           # point sits beside the roll axis (14.1 mm on the Fin-Ray gripper this was set on; 0.51 on the
                           # twin, the hypot of P.TWIN_TOOL_POS's x and y), off the pan plane, so the aim's sideways part
                           # can't be met exactly and the solve trades it against the position: at this weight
                           # grasp_ik's worst error over pick_targets() is 0.0005 mm on the twin (0.0032 at 0.05; on the
                           # Fin-Ray 0.023, and 0.14 at 0.05)
IK_ROLL_WEIGHT = 0.01      # m per rad of the wrist roll from its start: the roll only swings the tool point's offset
                           # from its axis (0.51 mm on the twin; the pan can do the same), so it would drift; this
                           # holds it
IK_DAMPING = 1e-3          # m: the damping's lambda, in the residual's units
IK_MAX_STEP = 0.1          # rad: the most any joint moves in one step
IK_FD_STEP = 1e-7          # rad: the Jacobian's central-difference step
IK_ITERS = 200
IK_STOP = 1e-10            # rad: a step this small ends the iteration
GRASP_TOL = 1e-4           # m: grasp_ik re-solves until its tool target moves less than this
GRASP_ITERS = 20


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
def _chain() -> tuple[tuple[so101.Link, np.ndarray, int | None, float], ...]:
    """Per link of so101.links(), base first: the link, its frame in its parent's at joint angle 0, the ARM_JOINTS
    index of the joint that turns it (None for the base; a mimic link's the followed joint's) and the multiplier on
    that joint's angle (1.0, or the mimic's): the link turns by mult * q[j]."""
    out = []
    for l in so101.links():
        driver, mult = l.mimic if l.mimic is not None else (l.joint, 1.0)
        out.append((l, _pose(l.pos, l.quat), None if driver is None else ARM_JOINTS.index(driver), float(mult)))
    return tuple(out)


def _angles(q: Sequence[float]) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    if q.shape != (len(ARM_JOINTS),):
        raise ValueError(f"{q.shape} joint angles for the {len(ARM_JOINTS)} joints {ARM_JOINTS}")
    return q


def joint_limits() -> np.ndarray:
    """(6, 2) rad, ARM_JOINTS order: so101.links' ranges, the official ones but the wrist roll's (TWIN_WRIST_ROLL_DEG) and
    the gripper's (TWIN_GRIPPER_RANGE_DEG), which the twin jaws measured, the pan's clipped to +-ARM_PAN_RANGE_DEG. A
    mimic link's joint has no servo, so no row: it follows its joint's."""
    lim = np.array([l.range_rad for l, _, j, _ in _chain() if j is not None and l.mimic is None])
    pan = math.radians(P.ARM_PAN_RANGE_DEG)
    lim[0] = max(lim[0, 0], -pan), min(lim[0, 1], pan)
    return lim


def mount_transform(pan_z_mm: float | None = None) -> np.ndarray:
    """The official `base` frame in the torso frame (4x4, m): a translation that puts the `shoulder` frame (the pan
    output) at (ARM_PAD_X, 0, BODY_TOP_Z + pan_z_mm), pan_z_mm defaulting to ARM_BASE_PAN_Z."""
    pan_z = P.ARM_BASE_PAN_Z if pan_z_mm is None else float(pan_z_mm)
    shoulder = next(l for l, *_ in _chain() if l.parent == "base")
    t = np.eye(4)
    t[:3, 3] = np.array([P.ARM_PAD_X, 0.0, P.BODY_TOP_Z + pan_z]) / _MM - np.array(shoulder.pos)
    return t


def link_transforms(q: Sequence[float], pan_z_mm: float | None = None) -> dict[str, np.ndarray]:
    """Each link's frame in the torso frame (4x4, m), so101.links() order, base first, at the joint angles q (rad,
    ARM_JOINTS order, the gripper's too; a mimic link turns at its multiplier times its followed joint's angle); the
    base at mount_transform(pan_z_mm)."""
    q = _angles(q)
    out: dict[str, np.ndarray] = {}
    for link, fixed, j, mult in _chain():
        t = (mount_transform(pan_z_mm) if link.parent is None else out[link.parent]) @ fixed
        out[link.name] = t if j is None else t @ _turn(link.axis, mult * q[j])
    return out


def mimic_angles(q: Sequence[float]) -> np.ndarray:
    """The mimic links' joint angles (rad) at q (ARM_JOINTS order), in so101.links() order: each its multiplier times
    its followed joint's angle (jaw B's minus the gripper's: R6). The sim's keyframe and the URDF's self-contact poses
    set them so."""
    q = _angles(q)
    return np.array([mult * q[j] for l, _, j, mult in _chain() if l.mimic is not None])


# Two link pairs whose collision boxes overlap though their meshes don't touch (rulings S30, S31): the wrist's boxes
# reach both jaws' at q = 0 and at the stow, but over the wrist roll's window (P.TWIN_WRIST_ROLL_DEG) each jaw link's
# meshes clear the wrist link's by P.TWIN_WRIST_CLEAR or more (cad.twin_jaw.wrist_roll_range_deg). The sim's model and
# the URDF's MJCF exclude their contacts; the CAD's sweeps still check the solids.
WRIST_JAW_EXCLUDES = (("wrist", "moving_jaw_so101_v1"), ("wrist", "jaw_b"))


def adjacent(a: str, b: str) -> bool:
    """Whether links a and b (names) share a joint, so their contact isn't checked (in the sim, the URDF's MJCF, the
    stow screen and the CAD's sweeps): one link, a parent and its child, or two links one joint turns (the moving jaw
    and jaw B, whose joint follows the gripper's: R6)."""
    by = {l.name: (l.parent, j) for l, _, j, _ in _chain()}
    (pa, ja), (pb, jb) = by[a], by[b]
    return a == b or pa == b or pb == a or (ja is not None and ja == jb)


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
    for link, *_ in reversed(_chain()):            # links() lists every parent before its children
        out[link.name] = frozenset([link.name]).union(*(out[c.name] for c, *_ in _chain() if c.parent == link.name))
    return out


def holding_torques(q: Sequence[float], item_kg: float = 0.0) -> np.ndarray:
    """The static torque (N*m) each of the 6 joints holds at q against gravity (-z, GRAVITY), the body level, an item
    of item_kg at the tool point: MuJoCo's sign (qfrc_bias, the torque the actuator applies). A mimic link's joint
    torque goes to the joint it follows, times its multiplier (virtual work: it turns mult times as far)."""
    frames = link_transforms(q)
    body, site = _site()
    loads = [(l.inertial.mass, frames[l.name][:3, :3] @ l.inertial.com + frames[l.name][:3, 3], l.name)
             for l, *_ in _chain()]
    if item_kg:
        loads.append((float(item_kg), (frames[body] @ site)[:3, 3], body))
    tau = np.zeros(len(ARM_JOINTS))
    for link, _, j, mult in _chain():
        if j is None:
            continue
        frame, carried = frames[link.name], _subtrees()[link.name]
        axis, anchor = frame[:3, :3] @ np.asarray(link.axis, dtype=float), frame[:3, 3]
        tau[j] += mult * sum(mass * GRAVITY * np.cross(axis, point - anchor)[2] for mass, point, owner in loads
                             if owner in carried)
    return tau


def sustained_torques() -> np.ndarray:
    """N*m per arm joint, in ARM_JOINTS order: its own servo's sustained torque (hexapod.config.arm_servo: its stall
    torque times sustained_fraction; the shoulder lift an STS3250, the rest STS3215s). The one source of the stow's
    caps (cad.arm.sustained_torques returns it)."""
    return np.array([s.sustained_fraction * s.stall_torque for s in arm_servos()])


def stow_torque_limits() -> np.ndarray:
    """N*m per arm joint: what the stowed arm may need of each servo, P.ARM_STOW_TORQUE_FRAC of its sustained torque."""
    return P.ARM_STOW_TORQUE_FRAC * sustained_torques()


def stow_torque_fractions() -> np.ndarray:
    """Per arm joint, its stow cap over its servo's stall torque: what the robot's torque-limit register takes."""
    return stow_torque_limits() / np.array([s.stall_torque for s in arm_servos()])


def grip_need_nm(lever_mm: float | None = None) -> float:
    """N*m: the gripper torque that holds the item (P.ARM_ITEM_MASS_G) at P.ARM_CARRY_GRIP_G times gravity (GRAVITY)
    with the claws' friction P.ARM_CARRY_GRIP_MU: lever * m * g * G / mu. Each claw pushes torque / (2 * lever), and the
    friction on both carries m * g * G. lever_mm defaults to P.ARM_CARRY_GRIP_LEVER_MM."""
    lever = P.ARM_CARRY_GRIP_LEVER_MM if lever_mm is None else lever_mm
    return lever / 1000.0 * P.ARM_ITEM_MASS_G / 1000.0 * GRAVITY * P.ARM_CARRY_GRIP_G / P.ARM_CARRY_GRIP_MU


def carry_torque_limits() -> np.ndarray:
    """N*m per arm joint: what the carrying arm may need of each servo, P.ARM_CARRY_TORQUE_FRAC of its sustained torque;
    the gripper's the larger of that and grip_need_nm(), at most its sustained torque."""
    caps = P.ARM_CARRY_TORQUE_FRAC * sustained_torques()
    caps[-1] = min(sustained_torques()[-1], max(caps[-1], grip_need_nm()))
    return caps


def carry_torque_fractions() -> np.ndarray:
    """Per arm joint, its carry cap over its servo's stall torque: what the robot's torque-limit register takes."""
    return carry_torque_limits() / np.array([s.stall_torque for s in arm_servos()])


def carry_move_limits() -> np.ndarray:
    """N*m per arm joint: the carrying arm's limits from "unfold" to the release (ruling R16): each servo's stall
    torque (the full limits, the sim's built force ranges) but the gripper's, its carry cap (carry_torque_limits). The
    gripper's target stays at its closed end until the release, so the jaws squeeze the item at that cap, not at
    stall."""
    limits = np.array([s.stall_torque for s in arm_servos()])
    limits[-1] = carry_torque_limits()[-1]
    return limits


@dataclass(frozen=True, eq=False)
class RestPoints:
    """The stow's rest contact (P.ARM_REST_CONTACT) as two points that meet at the seat, m."""
    pad: np.ndarray               # (3,) the contact point in P.ARM_REST_LINK's frame
    normal: np.ndarray            # (3,) its unit normal, out of the pad toward the forearm, the same frame
    forearm: np.ndarray           # (3,) the same point at the seat, fixed in the forearm (lower_arm)'s frame
    forearm_normal: np.ndarray    # (3,) the normal in the forearm's frame at the seat


REST_FOREARM = "lower_arm"        # the link the elbow turns, the rest's other side
REST_STEP = 1e-6                  # rad: the rest lever's central differences' step (cad.arm_rest, cad.arm_screen)


def rest_points() -> RestPoints:
    """P.ARM_REST_CONTACT's point and normal (mm in params, m here) in the rest link's frame, and the point fixed in
    the forearm's frame: the elbow's transform at P.ARM_REST_SEAT_DEG applied inverse (the other joints don't move the
    forearm against its parent). It is where the forearm lands on the pad; nothing else places it."""
    point, normal = (np.asarray(v, dtype=float) for v in P.ARM_REST_CONTACT)
    point = point / _MM
    q = np.zeros(len(ARM_JOINTS))
    q[ARM_JOINTS.index("elbow_flex")] = math.radians(P.ARM_REST_SEAT_DEG)
    t = link_transforms(q)
    rel = np.linalg.inv(t[REST_FOREARM]) @ t[P.ARM_REST_LINK]       # the rest link's frame in the forearm's
    return RestPoints(point, normal, rel[:3, :3] @ point + rel[:3, 3], rel[:3, :3] @ normal)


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


def _level_roll(q: np.ndarray) -> float:
    """The wrist roll (rad) that levels the closing axis (the tool frame's z) at q's other joints. The roll turns the
    tool frame about the approach axis, so z(roll + a) = cos(a) z(roll) + sin(a) z(roll + 90 deg); exact when the
    approach axis is the roll axis, and grasp_ik iterates anyway. Its two roots lie a half turn apart, and either holds
    the item alike (the twin jaws swap). It takes the one inside the wrist roll's limits (joint_limits(): the window
    the jaws clear the wrist over, ruling S31); if both are, the one nearer q's roll; if neither is, the nearer too
    (then the solve can't level it, and its result isn't ok)."""
    q = np.array(q, dtype=float)
    roll = q[_ROLL]
    z0 = tool_transform(q)[:3, 2]
    q[_ROLL] = roll + math.pi / 2
    z90 = tool_transform(q)[:3, 2]
    a = math.atan2(-z0[2], z90[2])                 # z(roll + a)[2] = 0; a + pi is the other root
    lo, hi = joint_limits()[_ROLL]
    roots = [math.remainder(roll + a + k * math.pi, 2 * math.pi) for k in (0, 1)]
    inside = [r for r in roots if lo <= r <= hi] or roots
    return float(min(inside, key=lambda r: abs(r - roll)))


def closing_axis(q: Sequence[float]) -> np.ndarray:
    """The jaws' closing axis at q (torso frame, unit): the tool frame's z, square to the jaws' mirror plane, from jaw
    B's side toward jaw A's (the gripper frame's +x)."""
    return tool_transform(q)[:3, 2]


def grasp_ik(centre: np.ndarray, q0: np.ndarray | None = None) -> IKResult:
    """Joint angles that put the grasp point (GRASP_OFFSET along the closing axis from the tool point, where a held
    item's centre sits: the sim's arm_grasp; the tool point itself, the offset being 0) on centre (torso frame, m):
    solve_ik(down=True) on the tool target centre - GRASP_OFFSET * closing axis. The two jaws come down symmetric about
    the centre (ruling R12). The wrist roll is set each round (through q0's, which solve_ik holds) to level the closing
    axis, across an unturned item's 40 mm side (_level_roll: of its two roots, the one inside the roll's limits, or the
    nearer q0's roll; ruling S31). It re-solves until the tool target moves less than GRASP_TOL. The gripper keeps q0's
    value (0 without q0). The result's error is the grasp point's, and ok also needs it within ARM_IK_TOL."""
    centre = np.asarray(centre, dtype=float)
    q = _seed(centre) if q0 is None else _angles(q0).copy()
    target, result = None, None
    for _ in range(GRASP_ITERS):
        q[_ROLL] = _level_roll(q)
        aim = centre - GRASP_OFFSET * closing_axis(q)
        if target is not None and np.linalg.norm(aim - target) < GRASP_TOL:
            break
        target = aim
        result = solve_ik(target, q, down=True)
        q = result.q.copy()
    tool = tool_transform(result.q)
    error = float(np.linalg.norm(tool[:3, 3] + GRASP_OFFSET * tool[:3, 2] - centre))
    return dataclasses.replace(result, error=error, ok=result.ok and error * _MM <= P.ARM_IK_TOL)


# --- the pick zone and the stow ---

def front_feet_x() -> float:
    """The front feet's x (m) at the walk stance, where the gait puts them: COXA_LEN + WALK_REACH out from each hip
    along its leg's yaw."""
    reach = GaitParams().stance_reach
    return max(m.hip_xy[0] + reach * math.cos(m.yaw) for m in leg_mounts(RobotConfig(mass_props=None)))


def pick_targets() -> list[np.ndarray]:
    """The held item's centres at the pick (torso frame, m): an ARM_PICK_GRID x ARM_PICK_GRID grid over ARM_PICK_X by
    ARM_PICK_Y, ARM_PICK_TOOL_Z above the ground at the walk stance (WALK_HEIGHT below the femur axes). grasp_ik
    solves each for the grasp point (cad.arm.pick_poses uses it so), and the holding test holds the item there."""
    z = (P.ARM_PICK_TOOL_Z - P.WALK_HEIGHT) / _MM
    return [np.array([x / _MM, y / _MM, z]) for x in np.linspace(*P.ARM_PICK_X, P.ARM_PICK_GRID)
            for y in np.linspace(*P.ARM_PICK_Y, P.ARM_PICK_GRID)]


def stow_pose() -> np.ndarray:
    """The stowed arm's joint angles (rad, ARM_JOINTS order): params.ARM_STOW_DEG (measured by cad.arm.stow_search)."""
    return np.radians(np.asarray(P.ARM_STOW_DEG, dtype=float))


def carry_pose() -> np.ndarray:
    """The carrying arm's joint angles (rad, ARM_JOINTS order), the gripper's target its closed end:
    params.ARM_CARRY_DEG (measured by cad.carry.carry_search; the raised carry, the forearm off its rest)."""
    return np.radians(np.asarray(P.ARM_CARRY_DEG, dtype=float))


# --- the scripted pick (spec D6, D10) ---

PICK_ABOVE = 0.060         # m: "above" holds the grasp point this far over its "down" spot; the fingers (at
                           # PICK_OPEN each jaw's finger box reaches 9.5 mm past the tool point along the approach
                           # axis, its claw 9.4: cad.twin_jaw's TWIN_COLLISION at jaw_frames, and _claw_frames) then
                           # pass 30.5 mm over the item's top along that axis (60 - 20, the item's half height, - 9.5),
                           # and 27.6 mm or more straight up (the zone's grasp_ik poses, unsagged: the lean drops the
                           # boxes' outer corners)
PICK_OPEN = math.radians(22.0)   # measured (cad.twin_jaw.pick_open_deg; spec F8, G5, ruling R24; the claws, K3 of the
                                 # 2026-12-06 claw design): the gripper opened, the twin claws 62.5 mm apart or more all
                                 # the way from the tool point's level up to the item's top (32.1 mm back from the claws'
                                 # tips along the leaned approach axis; the narrowest 31.8 back; 60.5 at 21 deg); the
                                 # item's footprint spans up to 57.8 mm along the closing axis (turned 19.5 deg off its
                                 # 40 mm side at the zone's near corners), plus PICK_JAW_MARGIN each side: 60.8.
                                 # tests/test_arm_model.py test_pick_open_clears_the_item re-measures
PICK_JAW_MARGIN = 0.0015   # m: the open jaws come down this far clear of the item's extent along the closing axis
PICK_SPEED = math.radians(90.0)  # rad/s: a move takes its biggest joint change at this average speed (min-jerk)
PICK_MIN_MOVE = 0.3        # s: the shortest move
PICK_SETTLE = 0.2          # s: the wait at a waypoint before the grasp point is measured
PICK_CORRECTIONS = 2       # the measured miss is fed back into the aim this many times at "above", "down" and "lift"
PICK_CLOSE_SPEED = math.radians(30.0)   # rad/s: the gripper closes this fast
PICK_GRIP_LAG = math.radians(3.0)       # the jaws are on the item once the gripper lags its target by this
PICK_HOLD = 1.0            # s: the item is held up this long (spec D6)
PICK_UNFOLD_DEG = 30.0     # deg: the unfold waypoint opens the elbow this far off its seat on the rest, the other
                           # joints still at the stow (ruling SR7); cad.arm.unfold_path_clears holds the path through it
PICK_TIMEOUT = 20.0        # s of sim time: PickScript.run's default, plus the carry's walk and CARRY_STOP
PICK_PHASES = ("stow", "above", "down", "close", "lift", "hold", "lower", "release", "stow")
CARRY_PHASES = ("stow", "above", "down", "close", "lift", "carry", "walk", "unfold", "lower", "release", "stow")
CARRY_SPEED_ASK = 10.0     # m/s: the carry's "walk" asks this forward of the gait; its stride clamps it to its top
                           # speed (the tripod's 0.16)
CARRY_STOP = 1.5           # s: the carry's "walk" ends standing this long, the gait commanded to stop, before "unfold"
                           # (M2 of the final review): the tripod slows from 0.16 m/s at the controller's 0.5 m/s^2
                           # (0.32 s), then each leg steps back to its neutral spot within a gait cycle (1 s). Its last
                           # foot comes down 1.02 to 1.06 s after the walk (the gait's commanded lift under 0.5 mm; the
                           # box, the can and the bottle picked at the zone's centre, measured); the end-to-end test
                           # holds all six feet on the ground from "unfold" on
_UP = np.array([0.0, 0.0, 1.0])


def unfold_pose() -> np.ndarray:
    """The pick's unfold waypoint (rad, ARM_JOINTS order; ruling SR7): stow_pose() with the elbow PICK_UNFOLD_DEG open,
    away from the rest (the forearm closes onto it as the elbow angle grows), every other joint the stow's, the gripper
    at the stow's opening. The pick leaves the stow through it and comes back through it (F7)."""
    q = stow_pose()
    q[_ELBOW] -= math.radians(PICK_UNFOLD_DEG)
    return q


def item_extent_along_closing(q: Sequence[float], item: np.ndarray | None = None) -> float:
    """m: the item's extent along the jaws' closing axis at q (closing_axis), its ARM_ITEM_SIZE box seen along that
    axis. `item` is its axes in the torso frame (3x3, as columns); by default the torso's, the item unturned as it
    spawns. cad.twin_jaw.pick_open_deg opens the jaws for the largest over the zone."""
    axes = np.eye(3) if item is None else np.asarray(item, dtype=float)
    return float(np.abs(axes.T @ closing_axis(q)) @ np.divide(P.ARM_ITEM_SIZE, _MM))


def check_pick_zone(item_xy: Sequence[float]) -> None:
    """ValueError unless item_xy (mm, body frame) is in the pick zone: ARM_PICK_X by ARM_PICK_Y (spec D6)."""
    x, y = item_xy
    (x0, x1), (y0, y1) = P.ARM_PICK_X, P.ARM_PICK_Y
    if not (x0 <= x <= x1 and y0 <= y <= y1):
        raise ValueError(f"({x:g}, {y:g}) mm is outside the pick zone: x {x0:g} to {x1:g}, y {y0:g} to {y1:g} mm")


class PickScript:
    """The scripted pick in the sim (spec D6): from the stow, open the elbow alone off the rest (unfold_pose, ruling
    SR7), reach above the item, lower the open jaws round it, close them and weld it on (Simulation.set_grasp), lift it
    ARM_LIFT and hold it PICK_HOLD, lower it back, release it and stow again the same way back, through the unfold
    waypoint (`phase`, PICK_PHASES; "done" after). step() plays one control period; the robot stands still all the
    while (the gait command held at zero: all six feet stay down), but for the carry's "walk" (below). The arm's servos
    run on their full limits from the first step and on their stow caps again once it is stowed and settled (ruling
    SR6).

    item_xy is the item's centre, mm in the body frame (the world's at spawn); it must be in the pick zone (ARM_PICK_X,
    ARM_PICK_Y) and where the item is. Every pose is a grasp_ik pose, its aim a point in the torso frame, taken from the
    item's measured centre in the current torso frame. The open jaws come down symmetric about the item's centre and
    close on it from both sides (ruling R12). At "above", "down" and "lift" the measured miss of the grasp point (of
    the item's centre once it's welded on) is fed back into the aim PICK_CORRECTIONS times: the position servos sag
    under load. ValueError when item_xy is out of the zone or not where the item is, or a pose has no IK
    (the waypoints are checked up front), or carry is negative; RuntimeError when the closed jaws don't hold the item
    where the weld can take it.

    With carry > 0 (s) it carries the item instead of holding it up (CARRY_PHASES; the carry design's "Getting in and
    out of the carry" in its amendment's order, ruling R15, its rule 7 end to end): after "lift", "carry" takes it to
    the unfold pose, the jaws still on it, then opens the elbow alone to carry_pose()'s, off the rest, then moves the
    other joints there, and once settled sets the carry caps and the gripper's target to its closed end, so the
    gripper squeezes the item at its cap; "walk" walks carry s at the gait's top forward speed, then stands CARRY_STOP
    s while the gait stops; "unfold" sets the full limits on every joint but the gripper, which stays on its carry cap
    and its closed end (carry_move_limits, ruling R16), and takes every joint but the elbow back to the unfold pose's
    angles, then the elbow; "lower" takes the item over the spot it was picked from, in the torso frame (the "above"
    point, now wherever the robot has walked to), and down to where it was picked; "release" opens the jaws on the
    gripper's carry cap, then gives the gripper its full limit back; then "stow" as without the carry."""

    def __init__(self, sim: Simulation, item_xy: tuple[float, float], carry: float = 0.0):
        check_pick_zone(item_xy)
        x, y = item_xy
        if sim.cfg.arm_item is None:
            raise ValueError("no item to pick (RobotConfig.arm_item is None)")
        if not carry >= 0.0:
            raise ValueError(f"the carry's walk must last 0 s or more (got {carry} s)")
        self.sim, self.carry = sim, float(carry)
        self._centre = centre = self._item_point()
        if (miss := np.linalg.norm(centre[:2] * _MM - (x, y))) > P.ARM_GRASP_RADIUS:
            raise ValueError(f"the item is {miss:.0f} mm from ({x:g}, {y:g}) mm: at "
                             f"({centre[0] * _MM:.0f}, {centre[1] * _MM:.0f}) mm")
        down = self._solve("down", centre, None)
        self._above_q = self._solve("above", centre + PICK_ABOVE * _UP, down.q).q
        self._solve("lift", centre + P.ARM_LIFT / _MM * _UP, down.q)
        self.phase = PICK_PHASES[0]
        self._steps = self._script()

    # --- playing ---
    def step(self) -> bool:
        """One control period of the script; True once it's done (and then nothing more happens)."""
        if self.phase == "done":
            return True
        try:
            next(self._steps)
        except StopIteration:
            self.phase = "done"
        return self.phase == "done"

    def run(self, timeout: float | None = None) -> None:
        """Plays the script to the end; TimeoutError after timeout s of sim time (by default PICK_TIMEOUT, plus the
        carry's walk and CARRY_STOP with a carry)."""
        start = self.sim.time
        if timeout is None:
            timeout = PICK_TIMEOUT + (self.carry + CARRY_STOP if self.carry > 0 else 0.0)
        while not self.step():
            if self.sim.time - start > timeout:
                raise TimeoutError(f"the pick wasn't done after {timeout:g} s (phase {self.phase})")

    def _script(self) -> Iterator[None]:
        self.sim.set_arm_torque_limits(None)          # the full limits before leaving the stow (F6, ruling SR6)
        stow, unfold, lift = stow_pose(), unfold_pose(), P.ARM_LIFT / _MM * _UP
        yield from self._move(stow)
        yield from self._move(unfold)        # elbow-first: the forearm off its rest before anything else moves (SR7)
        self.phase = "above"
        yield from self._move(_gripper_at(self._above_q, PICK_OPEN))   # the jaws close from the stow's opening on the
                                                                       # way, to PICK_OPEN (SR10)
        aim = yield from self._correct(self._centre + PICK_ABOVE * _UP, lambda: self._item_point() + PICK_ABOVE * _UP,
                                       self._grasp_point)
        self.phase = "down"
        yield from self._move_to(aim := aim - PICK_ABOVE * _UP)
        aim = yield from self._correct(aim, self._item_point, self._grasp_point)
        self.phase = "close"
        yield from self._close()
        if not self.sim.set_grasp(True):
            miss = np.linalg.norm(self._grasp_point() - self._item_point())
            raise RuntimeError(f"the closed jaws hold the item's centre {miss * _MM:.1f} mm from the grasp point; "
                               f"the weld takes it within {P.ARM_GRASP_RADIUS:g} mm")
        grip = self.sim.data.joint("arm_gripper").qpos[0]     # the weld holds the item: the jaws just stay on it
        self.sim.set_arm_targets(_gripper_at(self.sim.arm_targets, grip))
        up = self.sim.data.body("item").xpos + lift     # world: the item lifted from where it was grasped
        self.phase = "lift"
        yield from self._move_to(aim := self._commanded_grasp() + lift)
        aim = yield from self._correct(aim, lambda: self._torso_point(up), self._item_point)
        if self.carry > 0:
            yield from self._carry(unfold)
            self.phase = "lower"
            yield from self._move_to(aim - lift + PICK_ABOVE * _UP)     # over the spot it was picked from
        else:
            self.phase = "hold"
            yield from self._wait(PICK_HOLD)
            self.phase = "lower"
        yield from self._move_to(aim - lift)
        yield from self._wait(PICK_SETTLE)
        self.phase = "release"
        self.sim.set_grasp(False)
        yield from self._move(_gripper_at(self.sim.arm_targets, PICK_OPEN))
        if self.carry > 0:
            self.sim.set_arm_torque_limits(None)    # the jaws opened on the gripper's carry cap: its full limit (R16)
        self.phase = "stow"
        yield from self._move_to(aim - lift + PICK_ABOVE * _UP)
        yield from self._move(unfold)        # back the same way (F7): the jaws reopen to the stow's opening here
        yield from self._move(stow)          # then the elbow alone, onto the rest
        yield from self._wait(PICK_SETTLE)
        self.sim.set_arm_torque_limits(stow_torque_limits())    # stowed and settled: the stow caps again (SR6)

    def _carry(self, unfold: np.ndarray) -> Iterator[None]:
        """"carry", "walk" and "unfold" (the class docstring), from the lift, the jaws on the item."""
        sim, carry = self.sim, carry_pose()
        grip = sim.arm_targets[_GRIPPER]         # where the jaws stopped on the item at "close"
        self.phase = "carry"
        yield from self._move(_gripper_at(unfold, grip))                            # the jaws still on the item
        yield from self._move(_gripper_at(_elbow_at(unfold, carry[_ELBOW]), grip))   # the elbow first, off the rest
        yield from self._move(_gripper_at(carry, grip))                             # (R15), then the other joints
        yield from self._wait(PICK_SETTLE)
        sim.set_arm_torque_limits(carry_torque_limits())   # settled: the carry caps (Review Focus 5),
        sim.set_arm_targets(carry)                         # the gripper's target its closed end: it squeezes at its cap
        self.phase = "walk"
        speed = sim.controller.clamp_command(CARRY_SPEED_ASK, 0.0, 0.0)[0]
        for _ in range(round(self.carry / sim.cfg.control_dt)):
            sim.controller.set_command(speed, 0.0, 0.0)
            sim.step()
            yield
        yield from self._wait(CARRY_STOP)                  # the gait stops: every foot down again before "unfold"
        self.phase = "unfold"
        sim.set_arm_torque_limits(carry_move_limits())     # the full limits but the gripper's: it squeezes on (R16)
        yield from self._move(_elbow_at(_gripper_at(unfold, carry[_GRIPPER]), carry[_ELBOW]))   # all but the elbow,
        yield from self._move(_gripper_at(unfold, carry[_GRIPPER]))                            # then the elbow

    # --- motions: each yields once per control period ---
    def _step(self) -> None:
        self.sim.controller.set_command(0.0, 0.0, 0.0)
        self.sim.step()

    def _wait(self, seconds: float) -> Iterator[None]:
        for _ in range(round(seconds / self.sim.cfg.control_dt)):
            self._step()
            yield

    def _move(self, q: np.ndarray) -> Iterator[None]:
        """From the current targets to q: a minimum-jerk ramp, its biggest joint change at PICK_SPEED on average."""
        start, goal = self.sim.arm_targets.copy(), np.asarray(q, dtype=float)
        seconds = max(PICK_MIN_MOVE, float(np.abs(goal - start).max()) / PICK_SPEED)
        n = max(1, round(seconds / self.sim.cfg.control_dt))
        for k in range(1, n + 1):
            s = k / n
            self.sim.set_arm_targets(start + (goal - start) * s ** 3 * (10 - 15 * s + 6 * s * s))
            self._step()
            yield

    def _move_to(self, aim: np.ndarray) -> Iterator[None]:
        """To the grasp_ik pose for aim (from the current targets), the gripper's target kept."""
        q = self.sim.arm_targets
        yield from self._move(_gripper_at(self._solve(self.phase, aim, q).q, q[_GRIPPER]))

    def _correct(self, aim: np.ndarray, want: Callable[[], np.ndarray],
                 measure: Callable[[], np.ndarray]) -> Generator[None, None, np.ndarray]:
        """PICK_CORRECTIONS times: settle, measure the miss of measure() from where it should be (want(); all torso
        frame), shift the aim by it and move there; then settle. Returns the aim."""
        aim = np.array(aim, dtype=float)
        for _ in range(PICK_CORRECTIONS):
            yield from self._wait(PICK_SETTLE)
            aim += want() - measure()
            yield from self._move_to(aim)
        yield from self._wait(PICK_SETTLE)
        return aim

    def _close(self) -> Iterator[None]:
        """Closes the jaws at PICK_CLOSE_SPEED until they stop on the item (the gripper PICK_GRIP_LAG behind its
        target) and holds them there, or to the closed end; then settles."""
        closed = joint_limits()[_GRIPPER, 0]
        q = self.sim.arm_targets.copy()
        while q[_GRIPPER] > closed:
            q[_GRIPPER] = max(closed, q[_GRIPPER] - PICK_CLOSE_SPEED * self.sim.cfg.control_dt)
            self.sim.set_arm_targets(q)
            self._step()
            yield
            if (at := self.sim.data.joint("arm_gripper").qpos[0]) - q[_GRIPPER] > PICK_GRIP_LAG:
                self.sim.set_arm_targets(_gripper_at(q, at))
                break
        yield from self._wait(PICK_SETTLE)

    # --- points, torso frame ---
    def _torso_point(self, world: np.ndarray) -> np.ndarray:
        torso = self.sim.data.body("torso")
        return torso.xmat.reshape(3, 3).T @ (np.asarray(world) - torso.xpos)

    def _grasp_point(self) -> np.ndarray:
        return self._torso_point(self.sim.data.site("arm_grasp").xpos)

    def _item_point(self) -> np.ndarray:
        return self._torso_point(self.sim.data.body("item").xpos)

    def _commanded_grasp(self) -> np.ndarray:
        """Where the targets put the grasp point, unsagged."""
        tool = tool_transform(self.sim.arm_targets)
        return tool[:3, 3] + GRASP_OFFSET * tool[:3, 2]

    def _solve(self, name: str, aim: np.ndarray, q0: np.ndarray | None) -> IKResult:
        ik = grasp_ik(aim, q0)
        if not ik.ok:
            raise ValueError(f"no IK for the pick's {name} pose at {np.round(aim * _MM, 1)} mm (torso frame): "
                             f"error {ik.error * _MM:.1f} mm, tilt {ik.tilt_deg:.1f} deg")
        return ik


def _gripper_at(q: np.ndarray, gripper: float) -> np.ndarray:
    q = np.array(q, dtype=float)
    q[_GRIPPER] = gripper
    return q


def _elbow_at(q: np.ndarray, elbow: float) -> np.ndarray:
    q = np.array(q, dtype=float)
    q[_ELBOW] = elbow
    return q
