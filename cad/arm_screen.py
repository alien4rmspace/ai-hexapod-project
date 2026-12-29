"""The stow search's screen kernel (spec D5): the SO-101's forward kinematics, statics and collision boxes for many
poses at once, numpy arrays in and out. cad.arm.stow_screen runs it over a grid of poses before the exact rules on the
STEP solids.

The kinematics and statics are hexapod.arm's (link_transforms, holding_torques) vectorised over a leading axis of
poses: the same chain (hexapod.arm._chain, a mimic link turning at its multiplier times its followed joint's angle),
the same Rodrigues turn about each joint's axis, the same sums; test_arm_screen pins them to it. The boxes are
ARM_COLLISION's (mm in each link's frame, any rotation: the claws' finger boxes are turned). Oriented boxes are (centre,
axes as columns, half sizes); `obb_gap` is their gap along the widest of the 15 separating axes and `obb_apart` the
test of it against a margin. Units: frames in m (as hexapod.arm), boxes and their placements in mm.

It imports neither cad.arm nor cad.checks: cad.arm imports it.
"""
from __future__ import annotations

import functools
import itertools
from typing import Sequence

import numpy as np

from cad import params as P
from cad import so101
from hexapod import arm as shared

MM = 1000.0                  # mm per metre
CORNER_SIGNS = np.array(list(itertools.product((-1.0, 1.0), repeat=3)))   # a box's 8 corners, in half sizes
AXIS_MIN = 1e-6              # a cross product of two box axes this short (parallel axes) separates nothing
APPROACH_LINK = so101.GRIPPER_LINKS[0]   # the gripper link: the approach axis is its -z (the tool site's x)


def turns(axis: Sequence[float], q: np.ndarray) -> np.ndarray:
    """Turns by each angle of q (rad, any shape) about axis, 4x4 each: hexapod.arm._turn, many at once."""
    k = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    t = np.broadcast_to(np.eye(4), q.shape + (4, 4)).copy()
    t[..., :3, :3] = (np.eye(3) + np.sin(q)[..., None, None] * cross
                      + (1 - np.cos(q))[..., None, None] * (cross @ cross))
    return t


def link_transforms_many(q_rad: np.ndarray) -> dict[str, np.ndarray]:
    """hexapod.arm.link_transforms for each row of q_rad (n, 6), the base at its mount_transform: per link (n, 4, 4),
    m."""
    q_rad = np.asarray(q_rad, dtype=float)
    out: dict[str, np.ndarray] = {}
    for link, fixed, j, mult in shared._chain():
        t = (np.broadcast_to(shared.mount_transform(), (len(q_rad), 4, 4)) if link.parent is None
             else out[link.parent]) @ fixed
        out[link.name] = t if j is None else t @ turns(link.axis, mult * q_rad[:, j])
    return out


def holding_torques_many(frames: dict[str, np.ndarray]) -> np.ndarray:
    """hexapod.arm.holding_torques (no item) for each pose of frames (link_transforms_many's): (n, 6), N*m."""
    loads = {l.name: (l.inertial.mass, np.einsum("nij,j->ni", frames[l.name][:, :3, :3], np.asarray(l.inertial.com))
                      + frames[l.name][:, :3, 3]) for l, *_ in shared._chain()}
    tau = np.zeros((len(next(iter(frames.values()))), len(shared.ARM_JOINTS)))
    for link, _, j, mult in shared._chain():
        if j is None:
            continue
        f = frames[link.name]
        axis, anchor = f[:, :3, :3] @ np.asarray(link.axis, dtype=float), f[:, :3, 3]
        for name in shared._subtrees()[link.name]:
            m, c = loads[name]
            tau[:, j] += mult * m * shared.GRAVITY * np.cross(axis, c - anchor)[:, 2]
    return tau


def approach_axes_many(frames: dict[str, np.ndarray]) -> np.ndarray:
    """cad.arm.approach_axis for each pose of frames (link_transforms_many's): the gripper link's -z (unit vectors,
    torso frame), (n, 3)."""
    return -frames[APPROACH_LINK][:, :3, 2]


def look_pitch_many(frames: dict[str, np.ndarray]) -> np.ndarray:
    """cad.arm.look_pitch_deg for each pose of frames: the camera's optical axis (so101.wrist_cam()'s, through
    P.CAMERA_POSE, on the gripper link) below horizontal, deg (down positive), (n,)."""
    link, _, quat = so101.wrist_cam()
    z = frames[link][:, 2, :3] @ shared._quat_matrix(quat)[:, 2]
    return np.degrees(np.arcsin(np.clip(-z, -1.0, 1.0)))


def com_z_many(frames: dict[str, np.ndarray]) -> np.ndarray:
    """The turning links' CoM height (m, torso frame; so101.links' inertials: the shoulder's built from its parts
    (P.SHOULDER_INERTIAL), the stock links as printed (P.STOCK_LINK_INERTIALS), the twin-jaw parts, the camera and its
    hardware on the gripper link, the rest pad on the upper arm) for each pose of frames: (n,)."""
    total, s = 0.0, 0.0
    for l, _, j, _ in shared._chain():
        if j is None:
            continue
        f = frames[l.name]
        s = s + l.inertial.mass * (f[:, 2, :3] @ np.asarray(l.inertial.com) + f[:, 2, 3])
        total += l.inertial.mass
    return s / total


@functools.cache
def collision_boxes() -> tuple[tuple[str, np.ndarray, np.ndarray, np.ndarray], ...]:
    """(link, centre, half sizes, rotation as columns) of each ARM_COLLISION box, mm in its link's frame (the box's
    axes in the link's). Capsules are refused."""
    out = []
    for link, prims in P.ARM_COLLISION.items():
        for kind, half, centre, quat in prims:
            if kind != "box":
                raise ValueError(f"{link}: the stow screen takes boxes, not a {kind}")
            out.append((link, np.asarray(centre, dtype=float), np.asarray(half, dtype=float), shared._quat_matrix(quat)))
    return tuple(out)


def placed_boxes(frames: dict[str, np.ndarray]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """collision_boxes at each pose of frames (torso frame, mm): centres (n, b, 3), axes as columns (n, b, 3, 3),
    corners (n, b, 8, 3)."""
    cs, axes, corners = [], [], []
    for link, centre, half, rot in collision_boxes():
        r, p = frames[link][:, :3, :3], frames[link][:, :3, 3] * MM
        cs.append(np.einsum("nij,j->ni", r, centre) + p)
        axes.append(r @ rot)
        corners.append(np.einsum("nij,kj->nki", r, CORNER_SIGNS * half @ rot.T + centre) + p[:, None, :])
    return np.stack(cs, 1), np.stack(axes, 1), np.stack(corners, 1)


def obb_gap(ca, ra, ha, cb, rb, hb) -> np.ndarray:
    """How far apart oriented boxes a and b (centres (..., 3), axes as columns (..., 3, 3), half sizes (..., 3);
    broadcast) lie along the widest of the 15 separating axes, in the inputs' units (mm or m). It is a lower bound on
    the two boxes' distance (on their contents' too), and negative when they overlap along every axis: then minus the
    least overlap."""
    t = cb - ca
    axes = [ra[..., :, k] for k in range(3)] + [rb[..., :, k] for k in range(3)]
    axes += [np.cross(ra[..., :, k], rb[..., :, m]) for k in range(3) for m in range(3)]
    gap = np.full(t.shape[:-1], -np.inf)
    for a in axes:
        n = np.linalg.norm(a, axis=-1)
        r_a = (ha * np.abs(np.einsum("...ik,...i->...k", ra, a))).sum(-1)
        r_b = (hb * np.abs(np.einsum("...ik,...i->...k", rb, a))).sum(-1)
        sep = (np.abs((t * a).sum(-1)) - r_a - r_b) / np.maximum(n, AXIS_MIN)
        gap = np.maximum(gap, np.where(n > AXIS_MIN, sep, -np.inf))
    return gap


def obb_apart(ca, ra, ha, cb, rb, hb, margin: float) -> np.ndarray:
    """Whether oriented boxes a and b (as obb_gap takes them; broadcast) lie more than margin apart along one of the 15
    separating axes (then their contents do too)."""
    return obb_gap(ca, ra, ha, cb, rb, hb) > margin


def place_obb(centre: np.ndarray, axes_rows: np.ndarray, half: np.ndarray,
              m: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """An oriented box given in a shape's own frame (centre, axes as rows, half sizes) placed by m (3x4): centre, axes
    as columns, half sizes."""
    r, t = m[:, :3], m[:, 3]
    return r @ centre + t, r @ np.asarray(axes_rows).T, np.asarray(half)


def self_pairs() -> tuple[np.ndarray, np.ndarray]:
    """The collision_boxes pairs (indices i, j) whose links don't share a joint (hexapod.arm.adjacent: not one link, a
    parent and its child, or two links one joint turns) and aren't the wrist with a jaw link
    (hexapod.arm.WRIST_JAW_EXCLUDES: their boxes overlap, but their meshes clear by 1 mm or more over the wrist roll's
    window; rulings S30, S31): the arm's own pairs that count, exactly the sim's and the URDF's MJCF's (ruling S32)."""
    links = [b[0] for b in collision_boxes()]
    excluded = {frozenset(pair) for pair in shared.WRIST_JAW_EXCLUDES}
    pairs = [(i, j) for i in range(len(links)) for j in range(i + 1, len(links))
             if not shared.adjacent(links[i], links[j]) and frozenset((links[i], links[j])) not in excluded]
    return np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs])


def self_clear(centres: np.ndarray, axes: np.ndarray, margin: float) -> np.ndarray:
    """Per pose (placed_boxes' centres and axes), whether every self_pairs pair of boxes lies more than margin apart:
    (n,) bool."""
    pi, pj = self_pairs()
    halves = np.array([b[2] for b in collision_boxes()])
    return obb_apart(centres[:, pi], axes[:, pi], halves[pi], centres[:, pj], axes[:, pj], halves[pj], margin).all(1)


def rest_levers_many(q_rad: np.ndarray) -> np.ndarray:
    """cad.arm_rest.rest_lever for each row of q_rad (n, 6): (n, 6), N*m per N. The same central differences
    (hexapod.arm.REST_STEP rad) of the rest points' separation along the normal, over link_transforms_many."""
    q_rad = np.asarray(q_rad, dtype=float)
    n, joints = len(q_rad), len(shared.ARM_JOINTS)
    pts = shared.rest_points()
    steps = np.zeros((2 * joints, joints))
    steps[np.arange(joints), np.arange(joints)] = shared.REST_STEP
    steps[joints + np.arange(joints), np.arange(joints)] = -shared.REST_STEP
    frames = link_transforms_many((q_rad[None] + steps[:, None]).reshape(-1, joints))
    up, low = frames[P.ARM_REST_LINK], frames[shared.REST_FOREARM]
    gap = (np.einsum("nij,j->ni", low[:, :3, :3], pts.forearm) + low[:, :3, 3]
           - np.einsum("nij,j->ni", up[:, :3, :3], pts.pad) - up[:, :3, 3])
    base = link_transforms_many(q_rad)[P.ARM_REST_LINK]
    normal = np.einsum("nij,j->ni", base[:, :3, :3], pts.normal)
    sep = np.einsum("mnk,nk->mn", gap.reshape(2 * joints, n, 3), normal).reshape(2, joints, n)
    return ((sep[0] - sep[1]) / (2 * shared.REST_STEP)).T
