"""The carry pose's items (spec 2026-12-11-arm-carry-pose-design.md, "The items"): what the folded arm holds in its
jaws while the robot walks, and where.

Every item sits in the tool frame (hexapod.arm.tool_transform: x the approach axis, pointing away from the palm; y the
jaws' hinge axis; z the closing axis), in mm. A lying item is centred on the tool point; a lying cylinder's length runs
along y. A standing cylinder's axis runs along the approach axis, gripped ARM_CARRY_STAND_GRIP below its top end, so it
spans x from -ARM_CARRY_STAND_GRIP to its length less that and its centre hangs past the grasp point. The box is the
pick's (ARM_ITEM_SIZE: 60 along the ground x, 40 along y and z): the pick holds its 40 mm along the approach, its 60 mm
along y and its other 40 mm across the closing. The cans' and bottle's sizes are ARM_CARRY_CAN and ARM_CARRY_BOTTLE.
The first three items are required (the carry rules hold for each); the standing two are reported.

The carry's rules (spec "The rules"), one ordered table per item (`carry_rules`), read the arm at `item_q`: the jaws at
the item's contact angle (P.ARM_CARRY_CONTACT_DEG), where the gripper commanded closed stops on it. They are the stow's
(cad.arm's) with the item: its solid a sweep item that clears everything the arm clears but what holds it
(`carry_pairs`, `carry_report`); the item and the jaw links the only parts that may hide the camera's look-ahead, their
share reported (`carry_look`); the item inside the jaws' box (`carry_box_problems`); the holding torque against the
carry caps, the item's mass at its centre (`carry_hold`: off the seat, the raised carry, no rest force); the forearm
clear of the upper arm, and off the seat of the rest pad (`carry_fold_clearance`); the CoM inside the feet
(`carry_com_margin`). The grip (`grip_reading`) doesn't depend on the pose. `carry_passes` holds a pose to every rule
for every required item.

The search (spec "The search and its ranking", with its 2026-12-12 amendment, the raised carry), as the stow's: a cheap
screen of boxes over a grid of poses with the elbow off the rest (`carry_grid`, `carry_screen`), the ranking (`_pick`:
the least hidden, then the easiest on the servos), the exact rules (`carry_passes`), and the hard stop with the closest
pose's numbers when none passes (`_no_carry`).
"""
from __future__ import annotations

import functools
import itertools
import math
from typing import TYPE_CHECKING, Callable, NamedTuple, Sequence

import numpy as np
from build123d import Box, Cylinder, Location, Pos, Rot

from cad import arm, arm_rest, arm_screen, so101, wrist_camera
from cad import params as P
from hexapod import arm as shared

if TYPE_CHECKING:
    from cad.arm_rest import RestHold
    from cad.checks import Gap, SweepReport, _Item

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


@functools.cache
def item_solid_tool(it: CarryItem):
    """The item as a build123d solid in the tool frame, mm (item_tris_tool's, round), one per item: the carry's sweeps
    prepare it once (cad.checks._prep) and place it by item_location."""
    if it.shape == "box":
        solid = Box(*it.size)
    else:
        solid = Cylinder(it.size[0] / 2, it.size[1])      # axis z
        solid = Rot(Y=90) * solid if it.standing else Rot(X=90) * solid
    return Pos(centre_offset_mm(it), 0, 0) * solid


def item_location(q_deg) -> Location:
    """The tool frame in the torso frame with the arm at q_deg, mm (hexapod.arm.tool_transform): where the item sits.
    The gripper's angle doesn't move it."""
    return arm._location(shared.tool_transform(np.radians(q_deg)))


def item_solid(it: CarryItem, q_deg):
    """The item as a build123d solid in the torso frame, mm: item_solid_tool placed by item_location."""
    return item_location(q_deg) * item_solid_tool(it)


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
    """Each point's distance to the nearest triangle, mm: the exact closest point on each (cad.mesh_geom._point_tri)."""
    from cad.mesh_geom import _point_tri
    out = np.empty(len(points))
    for i, p in enumerate(points):
        out[i] = np.linalg.norm(_point_tri(np.broadcast_to(p, (len(tris), 3)), tris) - p, axis=1).min()
    return out


# --- the carry's exact rules (spec "The rules"), each with an item in the jaws ---

GRIPPER = shared.ARM_JOINTS.index("gripper")
ITEM_PART = "item"       # the held item's part as a sweep item (an arm solid's is its link)


def item_q(q_deg: Sequence[float], it: CarryItem) -> tuple[float, ...]:
    """q_deg (ARM_JOINTS order, deg) with the gripper at the item's contact angle (P.ARM_CARRY_CONTACT_DEG): where the
    jaws commanded closed stop on it, so every rule reads the closed jaws' solids there (spec "The items")."""
    q = [float(v) for v in q_deg]
    q[GRIPPER] = float(P.ARM_CARRY_CONTACT_DEG[it.name])
    return tuple(q)


def _held(it: CarryItem, q_deg: Sequence[float]) -> _Item:
    """The item with the arm at q_deg as a sweep item (cad.checks._Item), named "item <name>", part ITEM_PART: its
    tool-frame solid (item_solid_tool, prepared once by cad.checks._prep) placed by item_location, in the arm's group
    and no keep-out, as cad.arm._arm_items makes the arm's solids."""
    from cad import checks
    return checks._Item(f"item {it.name}", checks._prep(item_solid_tool(it)), item_location(q_deg), "arm", ITEM_PART,
                        False)


def carry_pairs(q_deg: Sequence[float], it: CarryItem) -> list[tuple[_Item, _Item]]:
    """Rule 1's pairs with the arm at q_deg holding `it`. The arm's solids at item_q as the stow's (cad.arm._arm_pairs
    with cad.arm._stow_robot: the body's solids and keep-outs and the legs over the walk gait at every coxa angle; the
    arm base and the pan lead but for the shoulder; the links that don't share a joint). Then the item (_held, first in
    each pair) against the same robot, the whole arm base, and every arm solid but the gripper links'
    (so101.GRIPPER_LINKS: the gripper link with what rides on it and the two jaws with their claws, which hold it).
    Needs the STEPs (FETCH)."""
    arm._need_steps()
    items, robot, held = arm._arm_items(np.radians(item_q(q_deg, it))), arm._stow_robot(), _held(it, q_deg)
    return (arm._arm_pairs(items, robot) + [(held, b) for b in (*robot, *arm._base_items())]
            + [(held, a) for a in items if a.part not in so101.GRIPPER_LINKS])


@functools.lru_cache(maxsize=64)
def _carry_sweep(q: tuple[float, ...], name: str, cap: float) -> SweepReport:
    from cad import checks
    sweep = checks._Sweep(cap)
    it = item(name)
    sweep.add(f"carry {arm._q_text(item_q(q, it))}, the {name}", carry_pairs(q, it))
    return sweep.run()


def carry_report(q_deg: Sequence[float], it: CarryItem, cap: float | None = None) -> SweepReport:
    """Rule 1 with the arm at q_deg holding `it`: carry_pairs measured up to cap (default CLEARANCE_CAP); the rule holds
    it to ARM_STOW_CLEAR (cad.arm.sweep_clears(report, ARM_STOW_CLEAR)). Cached by the pose (cad.arm._q_key), the
    item's name and the cap, as cad.arm.stow_report. Needs the STEPs (FETCH)."""
    return _carry_sweep(arm._q_key(q_deg), it.name, P.CLEARANCE_CAP if cap is None else float(cap))


def carry_box_problems(q_deg: Sequence[float], it: CarryItem) -> list[str]:
    """What breaks the carry's box (rule 3: the stow's rule 4, the item counted as part of the gripper) at q_deg
    holding `it`, if anything: cad.arm.stow_box_problems of the arm at item_q, then the item's own, read off its solid's
    bounding box (item_solid, torso frame), each naming it ("item <name>"):
    - under the top plate (BODY_TOP_Z);
    - more than ARM_STOW_FRONT_REACH past the front feet (cad.arm.stow_front_x);
    - farther than ARM_STOW_JAW_HALF_Y from the centre line (the jaws' band);
    - past +-ARM_STOW_HALF_Y with its lowest z under the legs' top (cad.body.leg_max_z) + ARM_STOW_CLEAR.
    Needs the STEPs (FETCH)."""
    out, name, front = arm.stow_box_problems(item_q(q_deg, it)), f"item {it.name}", arm.stow_front_x()
    bb = item_solid(it, q_deg).bounding_box()
    y = max(-bb.min.Y, bb.max.Y)
    if bb.min.Z < P.BODY_TOP_Z:
        out.append(f"{name} under the top plate: z {bb.min.Z:.2f} < {P.BODY_TOP_Z:g}")
    if bb.max.X > front + P.ARM_STOW_FRONT_REACH:
        out.append(f"{name} too far out: x {bb.max.X:.2f} > the front feet {front:.2f} + ARM_STOW_FRONT_REACH "
                   f"{P.ARM_STOW_FRONT_REACH:g}")
    if y > P.ARM_STOW_JAW_HALF_Y:
        out.append(f"{name} out to |y| {y:.2f} > ARM_STOW_JAW_HALF_Y {P.ARM_STOW_JAW_HALF_Y:g}")
    if y > P.ARM_STOW_HALF_Y:
        from cad import body
        legs = body.leg_max_z()
        if bb.min.Z < legs + P.ARM_STOW_CLEAR:
            out.append(f"{name} past |y| {P.ARM_STOW_HALF_Y:g} down to z {bb.min.Z:.2f} < the legs' top {legs:.2f} "
                       f"+ ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g}")
    return out


class CarryLook(NamedTuple):
    """The camera's look-ahead with the arm at a pose holding an item (rule 2; carry_look)."""
    ok: bool             # the rule: the axis looks ahead (wrist_camera.look_axis_ok), every point in view, none
                         # blocked by the robot
    hidden: float        # 0-1: the points in view whose ray the item or a jaw link's part crosses, over all the points
    out_of_view: int     # the points outside the RGB lens's view (P.CAMERA_RGB_FOV_DEG)
    robot_blocked: int   # the points in view whose ray any other part crosses
    points: int          # the ground points (cad.arm.look_ground_points)
    worst: str           # the part, allowed or not, that hides the most points ("" where none is hidden)


def _jaw_part(name: str) -> bool:
    """Whether a part of cad.arm._look_parts ("<link> <label>" for an arm solid) is a jaw link's (so101.JAW_LINKS)."""
    return name.split(" ")[0] in so101.JAW_LINKS


def _look_split(q_deg: Sequence[float], it: CarryItem, legs: str = "gait") -> tuple[list, list]:
    """(the allowed blockers, the robot's), each a list of (name, triangles (n, 3, 3), torso frame, mm), with the arm
    at q_deg holding `it` (rule 2). Allowed: the item's triangles ("item <name>", item_tris; always, whether or not a
    ray crosses their box) and the jaw links' parts (_jaw_part) of cad.arm._look_parts at item_q. The robot's: every
    other part of _look_parts (the gripper link's palm and camera bracket, the rest of the arm, the body, the arm base
    and the legs, read by `legs`). Needs the STEPs (FETCH)."""
    parts = arm._look_parts(item_q(q_deg, it), legs)
    allowed = [(f"item {it.name}", item_tris(it, q_deg))] + [p for p in parts if _jaw_part(p[0])]
    return allowed, [p for p in parts if not _jaw_part(p[0])]


def allowed_blocker_names(q_deg: Sequence[float], it: CarryItem) -> list[str]:
    """The names of the parts that may hide the camera's look-ahead with the arm at q_deg holding `it` (_look_split's
    allowed: "item <name>", then the jaw links' parts whose box a look-ahead ray crosses). Needs the STEPs (FETCH)."""
    return [name for name, _ in _look_split(q_deg, it)[0]]


def _rays_hit(starts: np.ndarray, ends: np.ndarray, parts: list) -> np.ndarray:
    """(n,) bool: whether any of the parts' triangles crosses each ray starts -> ends (wrist_camera.segments_hit)."""
    if not len(starts) or not parts:
        return np.zeros(len(starts), dtype=bool)
    return wrist_camera.segments_hit(starts, ends, np.concatenate([t for _, t in parts]))


def carry_look(q_deg: Sequence[float], it: CarryItem, legs: str = "gait") -> CarryLook:
    """Rule 2 with the arm at q_deg holding `it`: the stow's look-ahead (cad.arm.look_ahead, spec C4) at item_q, but
    the item and the jaw links may hide ground points. The RGB axis must look ahead (wrist_camera.look_axis_ok), every
    ground point be in the RGB view, and no ray to one in view cross the robot's parts (_look_split; the legs read by
    `legs`, "gait" or "stance" as look_ahead's). The rays (cad.arm._look_rays) to the points in view are cast against
    the allowed parts and the robot's apart (wrist_camera.segments_hit); `worst` is the part of either that hides the
    most of them (cad.arm._most_hidden). Cached by the pose at item_q (cad.arm._q_key), the item and `legs`, as
    cad.arm.look_ahead_ok is: the search's screen reads each kept pose's `hidden` and the look rule its `ok`, so each
    pose's look is cast once per item. Needs the STEPs (FETCH)."""
    return _carry_look(arm._q_key(item_q(q_deg, it)), it, arm._look_legs(legs))


@functools.lru_cache(maxsize=None)
def _carry_look(q: tuple[float, ...], it: CarryItem, legs: str) -> CarryLook:
    axis, starts, ends, view = arm._look_rays(q)
    s, e = starts[view], ends[view]
    allowed, robot = _look_split(q, it, legs)
    hid, blocked = _rays_hit(s, e, allowed), _rays_hit(s, e, robot)
    either = hid | blocked
    return CarryLook(ok=wrist_camera.look_axis_ok(axis) and bool(view.all()) and not blocked.any(),
                     hidden=int(hid.sum()) / len(ends), out_of_view=int((~view).sum()),
                     robot_blocked=int(blocked.sum()), points=len(ends),
                     worst=arm._most_hidden(allowed + robot, s[either], e[either]) if either.any() else "")


FOOTPRINT_RAY_MM = 1.0e5   # mm: _clipped_angles casts the view's four edges this far from the lens, past anything held
FOOTPRINT_TOL_DEG = 1e-6   # deg: a point computed on a face of the view may read this far outside it in floating point


def _jaw_parts(q_deg: Sequence[float]) -> list[tuple[str, np.ndarray]]:
    """(name, triangles (n, 3, 3), torso frame, mm) of every jaw link's part (so101.JAW_LINKS) with the arm at q_deg:
    cad.arm._arm_preps' solids, tessellated as cad.arm._look_parts tessellates them (cad.arm._prep_tris, LOOK_TESS) and
    placed by their link's frame (hexapod.arm.link_transforms), named "<link> <label>". All of them, not only those
    whose box a look-ahead ray crosses (_look_split's). Needs the STEPs (FETCH)."""
    arm._need_steps()
    t = shared.link_transforms(np.radians(np.asarray(q_deg, dtype=float)))
    parts = []
    for link, label, prep in arm._arm_preps():
        if link in so101.JAW_LINKS:
            m = t[link][:3].copy()
            m[:, 3] *= arm.MM
            parts.append((f"{link} {label}", arm._by_matrix(arm._prep_tris(prep)[0], m)))
    return parts


def _clipped_angles(d: np.ndarray, fov_deg: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
    """deg: the triangles d (n, 3, 3), in the camera's axes (z the optical axis), clipped to a lens's view (fov_deg,
    full angles along camera x then y: the pyramid |x| <= z tan(fov_x / 2), |y| <= z tan(fov_y / 2), as
    wrist_camera.in_view), as the clipped polygons' corners' angles from the optical axis, across (atan2(x, z)) and
    up/down (atan2(y, z)). The corners: each triangle's own corners in view; where its edges cross the pyramid's four
    faces; and the pyramid's four edges where they pierce it (wrist_camera.segments_hit, out to FOOTPRINT_RAY_MM). On
    a flat polygon in front of the lens x / z and y / z are linear-fractional, so least and greatest at its corners:
    the angles' extremes over these are their extremes over every point of the triangles in view, exactly."""
    half = np.radians(np.asarray(fov_deg, dtype=float)) / 2
    tx, ty = np.tan(half)
    a, b = d.reshape(-1, 3), np.roll(d, -1, axis=1).reshape(-1, 3)       # each triangle's three edges, a to b
    points = [a]
    for n in ((1.0, 0.0, -tx), (-1.0, 0.0, -tx), (0.0, 1.0, -ty), (0.0, -1.0, -ty)):   # the faces, n . p <= 0 inside
        sa, sb = a @ n, b @ n
        cross = sa * sb < 0
        f = sa[cross] / (sa[cross] - sb[cross])
        points.append(a[cross] + (b[cross] - a[cross]) * f[:, None])
    edges = np.array([(sx * tx, sy * ty, 1.0) for sx in (-1, 1) for sy in (-1, 1)])
    points.append(edges[wrist_camera.segments_hit(np.zeros((4, 3)), edges * FOOTPRINT_RAY_MM, d)])
    p = np.concatenate(points)
    p = p[p[:, 2] > 0]
    across, up = np.degrees(np.arctan2(p[:, 0], p[:, 2])), np.degrees(np.arctan2(p[:, 1], p[:, 2]))
    lim = np.degrees(half)
    keep = (np.abs(across) <= lim[0] + FOOTPRINT_TOL_DEG) & (np.abs(up) <= lim[1] + FOOTPRINT_TOL_DEG)
    return np.clip(across[keep], -lim[0], lim[0]), np.clip(up[keep], -lim[1], lim[1])


def carry_footprint(q_deg: Sequence[float], it: CarryItem) -> tuple[float, float, float, float]:
    """deg: where the item and the jaws sit in the RGB image at q_deg holding `it`, for the SLAM mask: the item's
    triangles (item_tris) and every jaw link's part (_jaw_parts, at item_q), in the camera's frame
    (cad.arm._look_frame), clipped to the RGB view (P.CAMERA_RGB_FOV_DEG; _clipped_angles), as angles from the optical
    axis: (least, greatest across the image's width (camera x), then across its height (camera y)). It bounds every
    point of them in view, not only their triangles' corners: a lying cylinder's corners all lie on its end caps. The
    triangles are the item's to within 0.1 mm (CYLINDER_SEGMENTS) and the jaws' to cad.arm.LOOK_TESS. NaN each where
    none of them is in view. Needs the STEPs (FETCH)."""
    q = item_q(q_deg, it)
    lens, axes = arm._look_frame(q)
    tris = np.concatenate([item_tris(it, q_deg)] + [t for _, t in _jaw_parts(q)])
    across, up = _clipped_angles((tris - lens) @ axes, P.CAMERA_RGB_FOV_DEG)
    if not len(across):
        return (math.nan,) * 4
    return float(across.min()), float(across.max()), float(up.min()), float(up.max())


def carry_hold(q_deg: Sequence[float], it: CarryItem) -> RestHold:
    """Rule 4 with the arm at q_deg holding `it`: the holding torque (cad.arm_rest.rest_hold) at item_q, the item's mass
    (cad.arm.item_kg: ARM_ITEM_MASS_G) at its centre (item_centre), against the carry caps
    (hexapod.arm.carry_torque_limits). Off the seat (the raised carry, the spec's 2026-12-12 amendment) rest_hold takes
    no rest force: every servo's gravity torque within its cap. Needs no STEPs."""
    return arm_rest.rest_hold(item_q(q_deg, it), arm.item_kg(), caps=shared.carry_torque_limits(),
                              item_point=item_centre(it, q_deg))


def carry_com_margin(q_deg: Sequence[float], it: CarryItem) -> float:
    """mm: rule 6, the support margin (cad.mass_report.support_margin: inside the six feet's polygon at the walk
    stance) of the robot (mass_report.robot_inertial) with the arm at item_q (cad.arm.arm_inertial) and the item's
    mass (cad.arm.item_kg) at its centre (item_centre), as cad.arm.pick_com_margin reads a pick pose. Needs no STEPs."""
    from cad import mass_report
    from hexapod.cad_props import Inertial
    held = Inertial(arm.item_kg(), tuple(item_centre(it, q_deg)), (0.0,) * 6)
    com = mass_report.combine([mass_report.robot_inertial(), arm.arm_inertial(item_q(q_deg, it)), held]).com
    return mass_report.support_margin([v * arm.MM for v in com])


def carry_fold_clearance(q_deg: Sequence[float]) -> Gap:
    """Rule 1's fold clearance at q_deg (only the elbow bears on it): cad.arm_rest.fold_clearance, the stow's on the
    seat (the elbow within cad.arm_rest.SEATED_TOL_DEG of ARM_REST_SEAT_DEG), and off it with the rest pad's solids
    too (pad=True; ruling R11): nothing holds the raised forearm on the pad, so meeting it would be a collision. Needs
    the official STEPs."""
    elbow = float(q_deg[arm_rest.ELBOW])
    return arm_rest.fold_clearance(q_deg, pad=abs(elbow - P.ARM_REST_SEAT_DEG) > arm_rest.SEATED_TOL_DEG)


def grip_reading() -> tuple[bool, float, float]:
    """Rule 5, the grip, whatever the pose: (whether the gripper's carry cap gives the squeeze, the torque it needs
    (hexapod.arm.grip_need_nm: ARM_ITEM_MASS_G at ARM_CARRY_GRIP_G with friction ARM_CARRY_GRIP_MU on the lever
    ARM_CARRY_GRIP_LEVER_MM), the gripper's carry cap (hexapod.arm.carry_torque_limits)), N*m."""
    need, cap = shared.grip_need_nm(), float(shared.carry_torque_limits()[GRIPPER])
    return need <= cap, need, cap


def carry_rules(it: CarryItem) -> tuple[tuple[str, Callable[[Sequence[float]], bool]], ...]:
    """The carry's rules for `it`, one ordered table of (name, check), the dearest last: each check says whether the
    arm at q_deg holding `it` meets its rule exactly.
    1. "torque": the holding torque against the carry caps (carry_hold; off the seat with no rest force);
    2. "box": carry_box_problems finds nothing;
    3. "look": the camera looks ahead, only the item and the jaws hiding any of it (carry_look);
    4. "fold clearance": the forearm's solids ARM_STOW_CLEAR or more from the upper arm's, the pad's too off the seat
       (carry_fold_clearance at item_q: the stow's SR9, with ruling R11);
    5. "CoM": carry_com_margin ARM_PICK_MARGIN or more;
    6. "clearance": the arm and the item clear the robot and the arm itself by ARM_STOW_CLEAR (carry_report measured
       up to it, cad.arm.sweep_clears).
    Each check looks its functions up when called, so a patched one holds. The box, the look and the clearances need
    the STEPs (FETCH)."""
    return (("torque", lambda q: carry_hold(q, it).ok),
            ("box", lambda q: not carry_box_problems(q, it)),
            ("look", lambda q: carry_look(q, it).ok),
            ("fold clearance", lambda q: carry_fold_clearance(item_q(q, it)).mm >= P.ARM_STOW_CLEAR),
            ("CoM", lambda q: carry_com_margin(q, it) >= P.ARM_PICK_MARGIN),
            ("clearance", lambda q: arm.sweep_clears(carry_report(q, it, P.ARM_STOW_CLEAR), P.ARM_STOW_CLEAR)))


def _rules_pass(q_deg: Sequence[float], skip: tuple[str, ...] = ()) -> bool:
    """carry_passes with the rules named in `skip` left out."""
    tables = [carry_rules(it) for it in required_items()]
    return all(table[k][1](q_deg) for k in range(len(tables[0])) for table in tables if table[k][0] not in skip)


def carry_passes(q_deg: Sequence[float]) -> bool:
    """Whether the arm at q_deg meets every carry rule for every required item (required_items): carry_rules' rules in
    order, each for every required item before the next rule, stopping at the first that fails (the cheap rules
    screen every item before a sweep runs). Needs the STEPs (FETCH)."""
    return _rules_pass(q_deg)


# --- the carry search (spec "The search and its ranking"): a cheap screen of boxes, then the exact rules ---

class CarryPose(NamedTuple):
    """A pose the carry screen keeps (carry_screen), with the ranking's numbers (_pick)."""
    hidden: float             # 0-1: the hidden share (carry_look) of the worst required item
    load: float               # the most-loaded arm servo's holding torque over its carry cap, the worst required
                              # item: carry_hold's at_seat (off the seat, no rest force: its gravity torque) over
                              # hexapod.arm.carry_torque_limits
    com_z: float              # mm: the turning links' CoM height (cad.arm_screen.com_z_many) at q
    q: tuple[float, ...]      # deg, ARM_JOINTS order, the gripper at the closed end (cad.arm.closed_gripper_deg)


@functools.cache
def carry_rolls_deg() -> tuple[float, ...]:
    """The wrist rolls the carry search tries (deg, cad.arm.STOW_ROLL_DIGITS decimals): every multiple of
    ARM_CARRY_ROLL_STEP_DEG from -90 to +90 from the level gripper, each moved by the stow's level-roll move
    (cad.arm.level_roll_move_deg, about +2.79): -87.21 to 92.79, 13 rolls, all inside the wrist roll's range."""
    move = arm.level_roll_move_deg()
    return tuple(round(float(r) + move, arm.STOW_ROLL_DIGITS)
                 for r in arm._grid(-90.0, 90.0, P.ARM_CARRY_ROLL_STEP_DEG))


def carry_grid() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The search's lift, elbow and wrist flex (deg): cad.arm.stow_grid's lift and wrist flex, and the elbow every
    cad.arm.STOW_STEP_DEG over its range (the raised carry, the spec's 2026-12-12 amendment: the forearm off its rest,
    no longer pinned at the seat). The wrist roll is carry_rolls_deg's."""
    lift, flex = arm.stow_grid()
    elbow = arm._grid(*np.degrees(shared.joint_limits())[arm_rest.ELBOW], arm.STOW_STEP_DEG)
    return lift, elbow, flex


@functools.cache
def _item_box_tool(it: CarryItem) -> tuple[np.ndarray, np.ndarray]:
    """The item's box in the tool frame, mm: (centre, half sizes) of item_tris_tool's extents."""
    pts = item_tris_tool(it).reshape(-1, 3)
    lo, hi = pts.min(0), pts.max(0)
    return (lo + hi) / 2, (hi - lo) / 2


def _screen_item(q_deg: np.ndarray, it: CarryItem) -> np.ndarray:
    """(n,) bool: carry_screen's boxes for each row of q_deg (n, 6) holding `it`, the jaws at its contact angle
    (item_q). The arm's ARM_COLLISION boxes (cad.arm_screen.placed_boxes) and the item's box (_item_box_tool, placed by
    the tool frame: hexapod.arm.tool_transform) keep the box (rule 3: cad.arm._box_ok, stow_screen's kernel, with the
    item counted as a jaw box: above the top plate; the gripper links' and the item up to ARM_STOW_FRONT_REACH past the
    front feet, the others behind them; the jaw links' and the item within ARM_STOW_JAW_HALF_Y of the centre line and
    past ARM_STOW_HALF_Y only with their lowest corner at the legs' top, cad.body.leg_max_z, + ARM_STOW_CLEAR or above,
    the others' within ARM_STOW_HALF_Y); the arm's boxes but the shoulder's (which don't move: the exact rule has them)
    and the item's lie more than ARM_STOW_CLEAR from the robot's (cad.arm._robot_clear, stow_screen's kernel); the arm's
    from each other (cad.arm_screen.self_clear: the sim's pairs) and the item's from every arm box but the gripper
    links' (so101.GRIPPER_LINKS: they hold it), by the separating axes."""
    clear = P.ARM_STOW_CLEAR
    q = np.array(q_deg, dtype=float)
    q[:, GRIPPER] = P.ARM_CARRY_CONTACT_DEG[it.name]
    frames = arm_screen.link_transforms_many(np.radians(q))
    c, ax, corners = arm_screen.placed_boxes(frames)
    body_link, site = shared._site()
    tool = frames[body_link] @ site
    centre, half = _item_box_tool(it)
    iax = tool[:, :3, :3]
    ic = iax @ centre + tool[:, :3, 3] * arm.MM
    icorners = ic[:, None, :] + np.einsum("nij,kj->nki", iax, arm_screen.CORNER_SIGNS * half)
    boxes = arm_screen.collision_boxes()
    links = [b[0] for b in boxes]
    reach, jaw = arm._box_kinds(links)
    ok = arm._box_ok(np.concatenate([corners, icorners[:, None]], axis=1),           # the item: a jaw box at the reach
                     np.append(reach, P.ARM_STOW_FRONT_REACH), np.append(jaw, True))
    halves = np.array([b[2] for b in boxes])
    for b, link in enumerate(links):
        if link != arm.SHOULDER:
            ok &= arm._robot_clear(c[:, b], ax[:, b], halves[b], corners[:, b])
    ok &= arm._robot_clear(ic, iax, half, icorners)
    ok &= arm_screen.self_clear(c, ax, clear)
    free = [b for b, link in enumerate(links) if link not in so101.GRIPPER_LINKS]
    ok &= arm_screen.obb_apart(ic[:, None], iax[:, None], half, c[:, free], ax[:, free], halves[free], clear).all(1)
    return ok


def _load(q_deg: Sequence[float], it: CarryItem) -> float:
    """The most-loaded arm servo's holding torque over its carry cap with the arm at q_deg holding `it`: carry_hold's
    |at_seat| (off the seat, no rest force: the gravity torque) over hexapod.arm.carry_torque_limits, the largest."""
    return float((np.abs(carry_hold(q_deg, it).at_seat) / shared.carry_torque_limits()).max())


def _order(pose: CarryPose) -> tuple:
    """The ranking's order (_pick): the least hidden, then the least load, the lowest CoM, then q."""
    return pose.hidden, pose.load, pose.com_z, pose.q


@functools.cache
def carry_screen() -> tuple[CarryPose, ...]:
    """The carry search's cheap screen (spec "The search and its ranking" with its 2026-12-12 amendment;
    cad.arm.stow_screen's, with the item). The poses: the pan at cad.arm.STOW_PAN_DEG, carry_grid's lift, elbow (off
    the rest, every STOW_STEP_DEG) and wrist flex, the wrist roll at each of carry_rolls_deg and the gripper at the
    closed end (cad.arm.closed_gripper_deg), screened one lift and elbow at a time. Kept where the camera's RGB axis
    looks ahead (wrist_camera.look_axes_ok) with every ground point (cad.arm.look_ground_points) in its view
    (wrist_camera.in_view, P.CAMERA_RGB_FOV_DEG), both exact (the kinematics), and the boxes hold for every required
    item (_screen_item: the box rule, the robot and the arm itself by ARM_STOW_CLEAR, the jaws at the item's contact
    angle). The boxes hold the solids, so a pose it keeps may still fail the exact rules (carry_passes), and one it
    drops breaks them or comes within the boxes' slack of breaking them. Then each kept pose's ranking numbers
    (CarryPose): its worst required item's hidden share (carry_look, cached) and load (_load), and its CoM height.
    Sorted by _order. Needs the STEPs (FETCH)."""
    arm._need_steps()
    lift, elbows, flex = carry_grid()
    cam_link, cam_pos, cam_quat = so101.wrist_cam()
    cam_rot = shared._quat_matrix(cam_quat)
    pts = arm.look_ground_points()
    w, r = np.meshgrid(flex, np.array(carry_rolls_deg()), indexing="ij")
    items, out = required_items(), []
    for a, e in itertools.product(lift, elbows):
        q = np.zeros((w.size, len(shared.ARM_JOINTS)))
        q[:, 0], q[:, 1], q[:, 2], q[:, 3], q[:, 4] = arm.STOW_PAN_DEG, a, e, w.ravel(), r.ravel()
        q[:, GRIPPER] = arm.closed_gripper_deg()
        frames = arm_screen.link_transforms_many(np.radians(q))
        cam = frames[cam_link]
        axes = cam[:, :3, :3] @ cam_rot
        lens = (cam[:, :3, :3] @ np.asarray(cam_pos) + cam[:, :3, 3]) * arm.MM
        d = np.einsum("npk,nkj->npj", pts[None] - lens[:, None], axes)
        view = wrist_camera.in_view(d.reshape(-1, 3), P.CAMERA_RGB_FOV_DEG).reshape(len(q), len(pts)).all(1)
        idx = np.flatnonzero(wrist_camera.look_axes_ok(axes[:, :, 2]) & view)
        for it in items:
            if len(idx):
                idx = idx[_screen_item(q[idx], it)]
        if not len(idx):
            continue
        z = arm_screen.com_z_many({k: v[idx] for k, v in frames.items()}) * arm.MM
        for k, i in enumerate(idx):
            pose = tuple(float(v) for v in q[i])
            out.append(CarryPose(max(carry_look(pose, it).hidden for it in items),
                                 max(_load(pose, it) for it in items), float(z[k]), pose))
    return tuple(sorted(out, key=_order))


def _pick(cands, passes, tol=P.ARM_CARRY_HIDE_TOL / 100):
    """The search's pick (the spec's ranking): of cands (CarryPoses), the least hidden that passes (by _order); then,
    of the poses hidden within tol (ARM_CARRY_HIDE_TOL, a share) of it, the first that passes by the least load, the
    lowest CoM, then q. Its q; None where none passes."""
    order = sorted(cands, key=lambda c: (c.hidden, c.load, c.com_z, c.q))
    first = next((c for c in order if passes(c.q)), None)       # the least hidden that passes
    if first is None:
        return None
    band = sorted((c for c in order if c.hidden <= first.hidden + tol), key=lambda c: (c.load, c.com_z, c.q))
    return next(c.q for c in band if passes(c.q))               # first itself passes, so one does


def _carry_readings(q: tuple[float, ...], it: CarryItem) -> dict[str, str]:
    """Each carry rule's numbers at q holding `it` (_no_carry's), by its name in carry_rules: carry_hold's worst joint
    against its carry cap (on the seat with the pad's force there, the push into the rest and the pad's force range;
    off it with no rest force); the box problems; the camera's axis and the
    look-ahead's counts; the fold clearance; the CoM margin; the clearance to the robot and itself. Needs the STEPs
    (FETCH)."""
    from cad import checks
    hold, caps = carry_hold(q, it), shared.carry_torque_limits()
    worst = shared.ARM_JOINTS.index(hold.worst)
    force = ("no force of the pad holds every joint" if hold.f_range is None else
             f"the pad's force {hold.f_range[0]:.2f} to {hold.f_range[1]:.2f} N")
    rest = (f"with the pad's force at the seat, {hold.f_seat:.2f} N; the elbow pushes into the rest "
            f"{hold.push_nm:.3f} N*m (at least {P.ARM_STOW_SEAT_MIN_NM:g}); {force}" if hold.seated
            else "off the seat, no rest force")
    look, held = carry_look(q, it), item_q(q, it)
    axis, pitch, fold = arm.look_axis(held), arm.look_pitch_deg(held), carry_fold_clearance(held)
    yaw = math.degrees(math.atan2(axis[1], axis[0]))
    return {"torque": f"worst {hold.worst} {abs(hold.at_seat[worst]):.3f} of its carry cap {caps[worst]:.3f} N*m "
                      + rest,
            "box": "; ".join(carry_box_problems(q, it)) or "inside the box",
            "look": f"RGB axis yaw {yaw:.1f} deg, {pitch:.2f} deg down; of the {look.points} ground points "
                    f"{look.out_of_view} out of the RGB view, {look.robot_blocked} of the rest blocked by the robot, "
                    f"{look.hidden:.1%} hidden by the item and the jaws"
                    + (f", the most by {look.worst}" if look.worst else ""),
            "fold clearance": f"{fold.mm:.2f} mm, {fold.a} to {fold.b}" if fold.a else f"over {fold.mm:g} mm",
            "CoM": f"{carry_com_margin(q, it):.1f} mm inside the feet (at least {P.ARM_PICK_MARGIN:g})",
            "clearance": checks._sweep_text(carry_report(q, it, P.ARM_STOW_CLEAR))}


def _no_carry(cands: Sequence[CarryPose]) -> str:
    """carry_search's failure (the hard stop, the spec's anti-goal: the closest pose and its numbers, for the user).
    The first of cands by hidden share, then load (_order), its hidden share, load and CoM, and each carry rule's
    verdict there for each required item (carry_rules, each run on its own) with its numbers (_carry_readings). Then,
    of cands, how many pass every rule but the look (_rules_pass, the look skipped), and how many of those pass the look
    on the stance reading (carry_look(q, it, legs="stance"): the legs at the walk stance alone, the looser reading spec
    C4 offers the user), with the best of them by the ranking (_pick)."""
    if not cands:
        lift, elbow, flex = carry_grid()
        return (f"no carry pose: the carry screen (carry_screen) keeps none of the grid's "
                f"{len(lift) * len(elbow) * len(flex) * len(carry_rolls_deg())} poses (the elbow off the rest)")
    first = min(cands, key=_order)
    items = required_items()
    readings = {it.name: _carry_readings(first.q, it) for it in items}
    rules = "; ".join(f"{name}: " + ", ".join(
        f"the {it.name} {'passes' if dict(carry_rules(it))[name](first.q) else 'fails'} ({readings[it.name][name]})"
        for it in items) for name, _ in carry_rules(items[0]))
    but_look = [c.q for c in cands if _rules_pass(c.q, skip=("look",))]
    stance = {q for q in but_look if all(carry_look(q, it, legs="stance").ok for it in items)}
    best = _pick(cands, stance.__contains__)
    return (f"no carry pose of the {len(cands)} the screen keeps passes every rule (carry_rules) with every required "
            f"item; the first by hidden share, then load, {arm._q_text(first.q)} (the worst item's hidden share "
            f"{first.hidden:.1%}, load {first.load:.1%} of its carry cap, CoM z {first.com_z:.1f} mm): {rules}. Of the "
            f"{len(cands)}: {len(but_look)} pass every rule but the look (the legs over the walk gait at every coxa "
            f"angle); {len(stance)} of them pass the look on the stance reading, carry_look(q, it, legs=\"stance\") "
            f"(the legs at the walk stance alone, the looser reading spec C4 offers the user)"
            + ("" if best is None else f", the best {arm._q_text(best)}"))


@functools.cache
def carry_search() -> tuple[float, ...]:
    """Measures ARM_CARRY_DEG (spec "The search and its ranking"): the screen's poses (carry_screen) sorted by _order
    and picked by the ranking (_pick: the least hidden that passes every carry rule for every required item exactly,
    carry_passes; then, within ARM_CARRY_HIDE_TOL of it, the one easiest on the servos). Its gripper is the closed end
    (cad.arm.closed_gripper_deg), the carry's target. If none passes, ValueError naming the first pose by hidden share
    and load with each rule's verdict and numbers per item (_no_carry). Needs the STEPs (FETCH)."""
    arm._need_steps()
    cands = tuple(sorted(carry_screen(), key=_order))
    best = _pick(cands, carry_passes)
    if best is None:
        raise ValueError(_no_carry(cands))
    return best
