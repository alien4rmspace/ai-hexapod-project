"""The carry pose's items (spec 2026-12-11-arm-carry-pose-design.md, "The items"): what the folded arm holds in its
jaws while the robot walks, and where.

Every item sits in the tool frame (hexapod.arm.tool_transform: x the approach axis, pointing away from the palm; y the
jaws' hinge axis; z the closing axis), in mm. A lying item is centred on the tool point; a lying cylinder's length runs
along y. A standing cylinder's axis runs along the approach axis, gripped ARM_CARRY_STAND_GRIP below its top end, so it
spans x from -ARM_CARRY_STAND_GRIP to its length less that and its centre hangs past the grasp point. The box is the
pick's (ARM_ITEM_SIZE: 60 along the ground x, 40 along y and z): the pick holds its 40 mm along the approach, its 60 mm
along y and its other 40 mm across the closing. The cans' and bottle's sizes are ARM_CARRY_CAN and ARM_CARRY_BOTTLE.
The first three items are required (the carry rules hold for each); the standing two are reported.
"""
from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np
from build123d import Box, Cylinder, Location, Plane, Pos, Rot

from cad import params as P
from hexapod import arm as shared

CYLINDER_SEGMENTS = 96  # round: a facet sits within 0.1 mm of the true surface at the bottle's and can's radii


class CarryItem(NamedTuple):
    name: str
    shape: str            # "box" or "cylinder"
    size: tuple           # box: along the approach, y, across the closing; cylinder: diameter, length (mm)
    standing: bool        # a cylinder with its axis along the approach axis (else along y)
    required: bool


_BOX = (P.ARM_ITEM_SIZE[2], P.ARM_ITEM_SIZE[0], P.ARM_ITEM_SIZE[1])

ITEMS = (
    CarryItem("box", "box", _BOX, False, True),
    CarryItem("can", "cylinder", tuple(P.ARM_CARRY_CAN), False, True),
    CarryItem("bottle", "cylinder", tuple(P.ARM_CARRY_BOTTLE), False, True),
    CarryItem("can standing", "cylinder", tuple(P.ARM_CARRY_CAN), True, False),
    CarryItem("bottle standing", "cylinder", tuple(P.ARM_CARRY_BOTTLE), True, False),
)


def item(name: str) -> CarryItem:
    for it in ITEMS:
        if it.name == name:
            return it
    raise KeyError(name)


def required_items() -> tuple[CarryItem, ...]:
    return tuple(it for it in ITEMS if it.required)


def centre_offset_mm(it: CarryItem) -> float:
    """The item's centre along the approach axis from the grasp point, mm: 0 lying, half the length less the grip's
    depth below the top end standing."""
    return it.size[1] / 2 - P.ARM_CARRY_STAND_GRIP if it.standing else 0.0


def item_tris_tool(it: CarryItem) -> np.ndarray:
    """The item's surface triangles in the tool frame, (n, 3, 3) mm (a cylinder's round in CYLINDER_SEGMENTS facets
    on the circle, capped)."""
    centre = np.array([centre_offset_mm(it), 0.0, 0.0])
    if it.shape == "box":
        h = np.array(it.size) / 2
        v = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        tris = [(v[a], v[b], v[c]) for a, b, c, d in quads for (a, b, c) in ((a, b, c), (a, c, d))]
        return np.array(tris) + centre
    r, ln = it.size[0] / 2, it.size[1]
    ang = np.arange(CYLINDER_SEGMENTS) * 2 * math.pi / CYLINDER_SEGMENTS
    ring = np.stack([r * np.cos(ang), r * np.sin(ang)], axis=1)
    tris = []
    for i in range(CYLINDER_SEGMENTS):
        a, b = ring[i], ring[(i + 1) % CYLINDER_SEGMENTS]
        for end, sgn in ((-ln / 2, -1), (ln / 2, 1)):
            tris.append(((0, 0, end), (*a, end), (*b, end)) if sgn > 0 else ((0, 0, end), (*b, end), (*a, end)))
        tris.append(((*a, -ln / 2), (*b, -ln / 2), (*b, ln / 2)))
        tris.append(((*a, -ln / 2), (*b, ln / 2), (*a, ln / 2)))
    tris = np.array(tris, dtype=float)   # axis along local z; turn it onto the item's axis
    # a rotation (det +1): lying, local z -> tool y; standing, local z -> tool x
    rot = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float) if not it.standing else \
        np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)
    return tris @ rot.T + centre


def item_centre(it: CarryItem, q_deg) -> np.ndarray:
    """The item's centre in the torso frame, m."""
    t = shared.tool_transform(np.radians(q_deg))
    return t[:3, 3] + centre_offset_mm(it) / 1000 * t[:3, 0]


def item_tris(it: CarryItem, q_deg) -> np.ndarray:
    """The item's triangles in the torso frame, (n, 3, 3) mm, placed by the tool transform."""
    t = shared.tool_transform(np.radians(q_deg))
    return item_tris_tool(it) @ t[:3, :3].T + t[:3, 3] * 1000


def item_solid(it: CarryItem, q_deg):
    """The item as a build123d solid in the torso frame, mm."""
    t = shared.tool_transform(np.radians(q_deg))
    if it.shape == "box":
        solid = Box(*it.size)
    else:
        solid = Cylinder(it.size[0] / 2, it.size[1])      # axis z
        solid = Rot(Y=90) * solid if it.standing else Rot(X=90) * solid
    solid = Pos(centre_offset_mm(it), 0, 0) * solid
    plane = Plane(origin=tuple(t[:3, 3] * 1000), x_dir=tuple(t[:3, 0]), z_dir=tuple(t[:3, 2]))
    return Location(plane) * solid


# --- where the closing claws first touch an item, and the grip's lever ---

CONTACT_TOL = 0.05   # mm: the claws "touch" the item at this gap or less (contact_deg)
CONTACT_STEP_DEG = 1.0     # contact_deg's coarse search step, from the open end
CONTACT_RES_DEG = 0.01     # contact_deg's bisection resolution
LEVER_NEAR_MM = 0.5        # grip_lever_mm: a claw facet counts as touching within this of the item


def item_tris_gripper(it: CarryItem) -> np.ndarray:
    """The item's triangles in the gripper frame (the frame cad.twin_jaw's meshes are in), (n, 3, 3) mm. The tool
    frame lies in it with the approach axis along the gripper's -z, the closing axis along its +x and y along y, at
    P.TWIN_TOOL_POS (checked against hexapod.arm.tool_transform in the tests)."""
    tool = item_tris_tool(it)
    gripper = np.stack([tool[..., 2], tool[..., 1], -tool[..., 0]], axis=-1)
    return gripper + np.array(P.TWIN_TOOL_POS)


def _claws(deg: float) -> list[np.ndarray]:
    from cad import twin_jaw
    return [np.vstack(c) for c in twin_jaw._fingers(deg)]


def claw_gap_mm(it: CarryItem, deg: float) -> float:
    """The distance from the item to the nearer claw at gripper angle deg, mm, in the gripper frame (0.0 where a
    claw's surface crosses the item's). Surface to surface: it is not 0 for a claw wholly inside the item."""
    from cad.mesh_geom import mesh_distance
    tris = item_tris_gripper(it)
    return min(mesh_distance(tris, claw) for claw in _claws(deg))


def contact_deg(it: CarryItem) -> float:
    """The gripper angle, deg (to CONTACT_RES_DEG), where the closing claws first touch the item: the last angle
    still clear of it (the claws more than CONTACT_TOL away). It closes from the open end in CONTACT_STEP_DEG steps to
    the first step that touches, then bisects: mesh_distance is positive for a mesh wholly inside another, so a search
    from the closed end would find a false clearance."""
    from cad import arm
    clear = arm.open_gripper_deg()
    if claw_gap_mm(it, clear) <= CONTACT_TOL:
        raise ValueError(f"{it.name}: the claws touch it with the gripper fully open")
    closed = arm.closed_gripper_deg()
    while True:
        step = max(clear - CONTACT_STEP_DEG, closed)
        if claw_gap_mm(it, step) <= CONTACT_TOL:
            break
        if step <= closed:
            raise ValueError(f"{it.name}: the claws never touch it")
        clear = step
    touch = step
    while clear - touch > CONTACT_RES_DEG:
        mid = (clear + touch) / 2
        if claw_gap_mm(it, mid) <= CONTACT_TOL:
            touch = mid
        else:
            clear = mid
    return clear


def grip_lever_mm(it: CarryItem) -> float:
    """The grip's lever, mm: at contact_deg, the claw facets whose centroids lie within LEVER_NEAR_MM of the item,
    each centroid's distance from its own jaw's hinge axis (along the gripper's y: jaw A's at cad.twin_jaw.hinge_a(),
    jaw B's at cad.twin_jaw.pin_axis()); the largest."""
    from cad import twin_jaw
    deg = contact_deg(it)
    item_pts = item_tris_gripper(it)
    lo, hi = item_pts.reshape(-1, 3).min(0) - LEVER_NEAR_MM, item_pts.reshape(-1, 3).max(0) + LEVER_NEAR_MM
    hinges = (np.array(twin_jaw.hinge_a()), np.array(twin_jaw.pin_axis()[0])[[0, 2]])
    best = 0.0
    for claws, (hx, hz) in zip(twin_jaw._fingers(deg), hinges):
        cen = np.vstack(claws).mean(1)
        near = cen[((cen >= lo) & (cen <= hi)).all(1)]
        if not len(near):
            continue
        d = _point_mesh_distance(near, item_pts)
        hit = near[d <= LEVER_NEAR_MM]
        if len(hit):
            best = max(best, float(np.hypot(hit[:, 0] - hx, hit[:, 2] - hz).max()))
    return best


def _point_mesh_distance(points: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """Each point's distance to the nearest triangle (closest point on the triangle), mm."""
    out = np.full(len(points), np.inf)
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    ab, ac = b - a, c - a
    for i, p in enumerate(points):
        ap = p - a
        d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
        d00, d01, d11 = (ab * ab).sum(1), (ab * ac).sum(1), (ac * ac).sum(1)
        den = d00 * d11 - d01 ** 2
        den = np.where(np.abs(den) < 1e-12, 1e-12, den)
        v = np.clip((d11 * d1 - d01 * d2) / den, 0, 1)
        w = np.clip((d00 * d2 - d01 * d1) / den, 0, 1)
        over = v + w > 1
        s = np.where(over, v + w, 1.0)
        v, w = np.where(over, v / s, v), np.where(over, w / s, w)
        q = a + v[:, None] * ab + w[:, None] * ac
        out[i] = np.linalg.norm(q - p, axis=1).min()
    return out
