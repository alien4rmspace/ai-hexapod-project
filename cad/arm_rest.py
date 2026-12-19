"""The stowed arm's rest (spec "The rest" of the 2026-12-04 arm stow fold design; rulings SR1, SR2, SR9, S2-1 to S2-3):
where the folding forearm meets the upper arm, the TPU pad bonded there (cad.parts.arm_rest_pad, two solids, one on
each of the upper arm's cheeks) and the seat it makes.

Frames: everything is in ARM_REST_LINK's (the upper arm's) frame, mm. The forearm is the `lower_arm` link, the upper
arm's child on the elbow joint, so where it meets the upper arm depends on the elbow alone (hexapod.arm.link_transforms
with the other joints anywhere). The solids are the official STEPs' (cad.arm._placed: the upper arm's through
cad.parts.arm_rest_pad.official_solids) and the pad built from them.

- `joint_pairs`: the forearm-to-upper-arm solid pairs under JOINT_GAP apart with the elbow at 0, which meet at the
  elbow itself (SR9); every measure here leaves them out.
- `fold_contact`: closing the elbow from 0 toward its upper limit, the angle where the forearm's solids first touch
  the upper arm's (the pad's included, or not), what they meet, and the contact's point and normal.
- `pad_normal`: the pads' outer faces' normal, from the bare contact's.
- `fold_clearance`: rule 1's fold clearance (SR9): the forearm against the upper arm but the pad and the joint pairs.
- `pad_lift_max`, `pad_lift_clearance`: the pad against the shoulder (the upper arm's parent) over the lift (S2-3).
- `rest_lever`, `rest_hold`: rule 5's statics with the rest (SR4): the rest's lever on each joint, and whether some
  force F >= 0 of the pad keeps every servo within its stow cap with the elbow's gravity pushing into the rest. They
  need only the statics and P.ARM_REST_CONTACT, no STEPs.
- `rest_inertial`, `fit_collision_box`, `write_assets`: the pad's mass, its two sim boxes, its STL.
Distances are cad.checks' sweep kernel's (exact, on the B-rep solids), as cad.arm's stow_report's.
`python -m cad.arm_rest` writes the pad's STL and prints the measures.
"""
from __future__ import annotations

import functools
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Sequence

import numpy as np
from build123d import Location, Vector
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from cad import arm, so101
from cad import params as P
from hexapod import arm as shared
from hexapod.cad_props import Inertial

if TYPE_CHECKING:
    from cad.checks import Gap

FOREARM = "lower_arm"         # the link the elbow turns: the forearm
PAD = "arm_rest_pad"          # the pad's mesh (so101.REST_MESHES) and its solid's label on ARM_REST_LINK
ELBOW = shared.ARM_JOINTS.index("elbow_flex")
LIFT = shared.ARM_JOINTS.index("shoulder_lift")
JOINT_GAP = 1.0               # mm: a forearm-to-upper-arm pair this close with the elbow at 0 meets at the elbow (SR9)
SEAT_STEP_DEG = 1.0           # fold_contact's scan step from 0 toward the elbow's upper limit, before it bisects
SEAT_TOL_DEG = 0.05           # fold_contact bisects the seat to this
CONTACT_BACK_DEG = 0.5        # the contact's points and normal come from the closest points this far open of the seat
FACE_ON = 1e-4                # mm: a face of the met solid this near a contact point carries it (fold_contact's normal)
SEATED_TOL_DEG = SEAT_TOL_DEG  # rest_hold: the elbow this near the seat is on the pad [F4]
LEVER_MIN = 1e-9              # rest_hold: a joint whose lever is this small or less has none
LIFT_FLOOR_DEG = 5.0          # pad_lift_max floors the highest lift the pad clears to a multiple of this (ruling S2-3)


@dataclass(frozen=True)
class FoldContact:
    """Where the closing forearm first meets the upper arm (fold_contact)."""
    seat_deg: float                       # the elbow angle of first contact, to SEAT_TOL_DEG
    mesh: str                             # what the forearm meets: an upper arm solid's mesh (so101's name)
    point_mm: tuple[float, float, float]  # the contact point: points_mm's mean, ARM_REST_LINK's frame
    normal: tuple[float, float, float]    # unit: out of the met mesh toward the forearm, ARM_REST_LINK's frame
    points_mm: tuple[tuple[float, float, float], ...]   # per solid of the met mesh (the pad's two), its contact point


def elbow_axis() -> np.ndarray:
    """The elbow's axis (unit) in ARM_REST_LINK's frame: the forearm link's joint axis (so101.links()) turned into its
    parent's frame (hexapod.arm.link_transforms; the joint turns about it, so any elbow angle gives the same)."""
    link = next(l for l in so101.links() if l.name == FOREARM)
    t = shared.link_transforms(np.zeros(len(shared.ARM_JOINTS)))
    return (np.linalg.inv(t[P.ARM_REST_LINK]) @ t[FOREARM])[:3, :3] @ np.asarray(link.axis, dtype=float)


def _forearm_location(elbow_deg: float) -> Location:
    """The forearm's frame in the upper arm's at the elbow angle (deg)."""
    q = np.zeros(len(shared.ARM_JOINTS))
    q[ELBOW] = math.radians(elbow_deg)
    t = shared.link_transforms(q)
    return arm._location(np.linalg.inv(t[P.ARM_REST_LINK]) @ t[FOREARM])


@functools.cache
def _upper_shapes() -> dict:
    """The upper arm's solids by label: its official ones (cad.parts.arm_rest_pad.official_solids), and the pad's."""
    from cad.parts import arm_rest_pad
    return {**dict(arm_rest_pad.official_solids()), PAD: arm_rest_pad.build().solid}


@functools.cache
def _official_preps() -> tuple:
    """(label, cad.checks._Prep) of the upper arm's official solids. Needs the official STEPs (cad.arm.FETCH)."""
    from cad import checks
    from cad.parts import arm_rest_pad
    return tuple((label, checks._prep(s)) for label, s in arm_rest_pad.official_solids())


@functools.cache
def _pad_prep():
    from cad import checks
    from cad.parts import arm_rest_pad
    return checks._prep(arm_rest_pad.build().solid)


@functools.cache
def _forearm_preps() -> tuple:
    """(label, cad.checks._Prep) of the forearm's solids (its STEPs). Needs the official STEPs (cad.arm.FETCH)."""
    from cad import checks
    arm._need_official_steps()
    return tuple((label, checks._prep(s)) for label, s in arm._placed(arm._links()[FOREARM]))


def _pad_item():
    from cad import checks
    return checks._Item(f"{P.ARM_REST_LINK} {PAD}", _pad_prep(), Location(), "arm", P.ARM_REST_LINK, False)


def _upper_items(pad: bool) -> list:
    """The upper arm's solids as sweep items in its own frame, "<link> <label>", the pad's with `pad` only."""
    from cad import checks
    items = [checks._Item(f"{P.ARM_REST_LINK} {label}", prep, Location(), "arm", P.ARM_REST_LINK, False)
             for label, prep in _official_preps()]
    return [*items, _pad_item()] if pad else items


def _forearm_items(elbow_deg: float) -> list:
    """The forearm's solids as sweep items at the elbow angle, in the upper arm's frame."""
    from cad import checks
    loc = _forearm_location(elbow_deg)
    return [checks._Item(f"{FOREARM} {label}", prep, loc, "arm", FOREARM, False) for label, prep in _forearm_preps()]


@functools.cache
def joint_pairs() -> frozenset[tuple[str, str]]:
    """The ("lower_arm <label>", "upper_arm <label>") pairs of official solids under JOINT_GAP apart with the elbow at
    0 (SR9): they meet at the elbow itself, so the fold's measures leave them out. Needs the STEPs (cad.arm.FETCH)."""
    from cad import checks
    return frozenset((a.name, b.name) for a in _forearm_items(0.0) for b in _upper_items(pad=False)
                     if checks._distance(a, b, JOINT_GAP) < JOINT_GAP)


def _fold_pairs(elbow_deg: float, pad: bool) -> list:
    """The forearm's items at the elbow angle against the upper arm's (the pad's with `pad`), but the joint pairs."""
    joint = joint_pairs()
    return [(a, b) for a in _forearm_items(elbow_deg) for b in _upper_items(pad) if (a.name, b.name) not in joint]


def _touching(elbow_deg: float, pad: bool) -> list:
    """The fold's pairs (_fold_pairs) in contact at the elbow angle (cad.checks' _TOUCH)."""
    from cad import checks
    return [(a, b) for a, b in _fold_pairs(elbow_deg, pad) if checks._distance(a, b, checks._TOUCH) <= checks._TOUCH]


def _placed(item):
    """A sweep item's shape (OCP) where the item puts it."""
    return item.prep.topo.Moved(item.loc.wrapped)


def _closest_points(a, b) -> tuple[float, np.ndarray, np.ndarray]:
    """Two placed shapes' (OCP) distance and closest points (each the mean of BRepExtrema's solutions), a's then b's."""
    ext = BRepExtrema_DistShapeShape(a, b)
    pa = np.mean([(p.X(), p.Y(), p.Z()) for p in (ext.PointOnShape1(k) for k in range(1, ext.NbSolution() + 1))], 0)
    pb = np.mean([(p.X(), p.Y(), p.Z()) for p in (ext.PointOnShape2(k) for k in range(1, ext.NbSolution() + 1))], 0)
    return ext.Value(), pa, pb


def _face_normal(solid, point: np.ndarray, toward: np.ndarray) -> np.ndarray:
    """The solid's outward unit normal at a point of its surface: of its faces within FACE_ON of the point (two or more
    at an edge), the one whose normal there points most along `toward`."""
    at = Vector(*point)
    normals = [np.array(tuple(f.normal_at(at))) for f in solid.faces() if f.distance_to(at) <= FACE_ON]
    if not normals:
        raise ValueError(f"no face of the met solid carries the contact point {np.round(point, 3)}")
    return max(normals, key=lambda n: float(n @ toward))


@functools.cache
def fold_contact(pad: bool = True) -> FoldContact:
    """Closing the elbow from 0 toward its upper limit (hexapod.arm.joint_limits), the angle where the forearm's solids
    first touch the upper arm's (with `pad`, the pad's solids among them), leaving out the joint pairs: a scan every
    SEAT_STEP_DEG to the limit, then a bisection to SEAT_TOL_DEG (seat_deg: the first angle found touching). `mesh` is
    the upper arm's solid the forearm meets. The contact comes from the closest points CONTACT_BACK_DEG open of the
    seat: for each solid of that mesh (the pad's two, one per cheek, low first along the elbow axis; an official mesh's
    one), the point on it nearest the forearm (points_mm) and its outward face normal there; point_mm is the points'
    mean (for the pad, the mid-point of its two on their outer faces' plane: ruling S2-2) and normal the normals' mean,
    normalised (the pad's: that plane's). The other joints don't bear on it: the upper arm is the forearm's parent.
    ValueError where nothing touches up to the limit. Needs the official STEPs (cad.arm.FETCH)."""
    limit = math.degrees(shared.joint_limits()[ELBOW, 1])
    degs = [*np.arange(0.0, limit, SEAT_STEP_DEG), limit]
    hi = next((d for d in degs if _touching(d, pad)), None)
    if hi is None:
        raise ValueError(f"the forearm meets nothing of the upper arm (pad {pad}) up to the elbow's limit {limit:.2f}")
    lo = max(0.0, hi - SEAT_STEP_DEG)
    while hi - lo > SEAT_TOL_DEG:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if _touching(mid, pad) else (mid, hi)
    met = {b.name for _, b in _touching(hi, pad)}
    pairs = [(a, b) for a, b in _fold_pairs(hi - CONTACT_BACK_DEG, pad) if b.name in met]
    name = min(pairs, key=lambda ab: _closest_points(_placed(ab[0]), _placed(ab[1]))[0])[1].name
    label = name.split(" ", 1)[1]
    fore = [_placed(a) for a, b in pairs if b.name == name]
    axis = elbow_axis()
    points, normals = [], []
    for solid in sorted(_upper_shapes()[label].solids(), key=lambda one: float(np.dot(tuple(one.center()), axis))):
        _, near, at = min((_closest_points(f, solid.wrapped) for f in fore), key=lambda c: c[0])
        points.append(at)
        normals.append(_face_normal(solid, at, near - at))
    normal = np.mean(normals, axis=0)
    mesh = PAD if label == PAD else arm.label_mesh(P.ARM_REST_LINK, label)
    return FoldContact(float(hi), mesh, tuple(float(v) for v in np.mean(points, axis=0)),
                       tuple(float(v) for v in normal / np.linalg.norm(normal)),
                       tuple(tuple(float(v) for v in p) for p in points))


def pad_normal() -> tuple[float, float, float]:
    """The pads' outer faces' unit normal (P.ARM_REST_PAD_NORMAL; ruling S2-2): the bare contact's normal
    (fold_contact(pad=False), P.ARM_REST_BARE's) less its part along the elbow axis, normalised. Square to that axis,
    the forearm, closing about it, meets the two pads' faces along a line across both."""
    bare, axis = np.array(fold_contact(pad=False).normal), elbow_axis()
    n = bare - (bare @ axis) * axis
    return tuple(float(v) for v in n / np.linalg.norm(n))


def fold_clearance(q_deg: Sequence[float], pad: bool = False) -> Gap:
    """Rule 1's fold clearance (SR9) at the arm's angles q_deg (ARM_JOINTS order, deg): the closest pair of the
    forearm's solids against the upper arm's but the pad (with `pad`, the pad's too: cad.carry's off the seat, ruling
    R11) and the joint pairs (joint_pairs), as a cad.checks Gap (up to P.CLEARANCE_CAP; past it the cap, unnamed). Only
    the elbow bears on it. Needs the official STEPs."""
    from cad import checks
    sweep = checks._Sweep(P.CLEARANCE_CAP)
    sweep.add(f"q {arm._q_text(q_deg)}", _fold_pairs(float(q_deg[ELBOW]), pad=pad))
    return sweep.run().closest


def _lift_limits() -> tuple[float, float]:
    """The shoulder lift's (lower, upper) limits, deg (hexapod.arm.joint_limits), to 1e-9."""
    lo, hi = (round(math.degrees(v), 9) for v in shared.joint_limits()[LIFT])
    return lo, hi


def _lift_degrees(top: float) -> list[float]:
    """The lifts (deg) the pad is held to the shoulder at: the lift's lower limit, every whole degree above it, and
    top."""
    lo = _lift_limits()[0]
    return [lo, *(float(d) for d in range(math.ceil(lo), math.floor(top) + 1) if lo < d < top), float(top)]


@functools.cache
def _lift_gap(lift_deg: float) -> Gap:
    """The pad's closest shoulder solid at the lift (deg), as a cad.checks Gap (up to P.CLEARANCE_CAP)."""
    from cad import checks
    q = np.zeros(len(shared.ARM_JOINTS))
    q[LIFT] = math.radians(lift_deg)
    t = shared.link_transforms(q)
    loc = arm._location(np.linalg.inv(t[P.ARM_REST_LINK]) @ t[arm.SHOULDER])
    sweep = checks._Sweep(P.CLEARANCE_CAP)
    sweep.add(f"lift {lift_deg:g}", [(_pad_item(), checks._Item(f"{arm.SHOULDER} {label}", prep, loc, "arm",
                                                               arm.SHOULDER, False))
                                     for label, prep in arm._shoulder_preps()])
    return sweep.run().closest


def lift_gaps(top: float | None = None) -> list[tuple[float, Gap]]:
    """(lift deg, the pad's closest shoulder solid there) at each of _lift_degrees(top), top the lift's upper limit by
    default. Needs the official STEPs."""
    return [(d, _lift_gap(d)) for d in _lift_degrees(_lift_limits()[1] if top is None else top)]


def pad_lift_max() -> float:
    """The highest lift (deg) at which the pad keeps P.ARM_SWEEP_CLEAR to the shoulder (P.ARM_REST_LIFT_MAX_DEG; ruling
    S2-3): the lifts from the lower limit up (_lift_degrees), the last one before the first that comes nearer, floored
    to LIFT_FLOOR_DEG. ValueError if the pad is already nearer at the lower limit. Needs the official STEPs."""
    clear = None
    for d in _lift_degrees(_lift_limits()[1]):
        if _lift_gap(d).mm < P.ARM_SWEEP_CLEAR:
            break
        clear = d
    if clear is None:
        raise ValueError(f"the rest pad is under ARM_SWEEP_CLEAR from the shoulder at the lift's lower limit: "
                         f"{_lift_gap(_lift_limits()[0])}")
    return float(math.floor(clear / LIFT_FLOOR_DEG + 1e-9) * LIFT_FLOOR_DEG)


def pad_lift_clearance() -> float:
    """mm: the pad's least gap to the shoulder's solids over the lifts the robot commands (ruling S2-3): from the lift's
    lower limit to P.ARM_REST_LIFT_MAX_DEG, every whole degree (_lift_degrees). The shoulder is the upper arm's parent,
    so nothing else checks this pair. Needs the official STEPs."""
    return min(g.mm for _, g in lift_gaps(P.ARM_REST_LIFT_MAX_DEG))


# --- rule 5: the holding torque with the rest (SR4) ---

@dataclass(frozen=True, eq=False)
class RestHold:
    """rest_hold's reading: each joint against its stow cap with the rest's force F that leaves the elbow servo
    holding nothing."""
    gravity: np.ndarray       # (6,) N*m: hexapod.arm.holding_torques
    lever: np.ndarray         # (6,) N*m per N: rest_lever
    seated: bool              # the elbow is at the seat (SEATED_TOL_DEG): the forearm is on the pad
    push_nm: float            # N*m: the elbow's gravity torque into the rest, gravity[elbow] * sign(lever[elbow])
    f_seat: float             # N: gravity[elbow] / lever[elbow], the force with the elbow holding nothing; 0 off the seat
    at_seat: np.ndarray       # (6,) N*m: gravity - f_seat * lever, what each servo holds there
    f_range: tuple[float, float] | None   # N: the F >= 0 that keep every joint within its cap; None if none
    ok: bool
    worst: str                # the joint with the largest |at_seat| / cap


def rest_lever(q_deg: Sequence[float]) -> np.ndarray:
    """(6,) N*m per N: how much each joint's torque the rest's force takes per newton. a_j = n . d(p_forearm -
    p_pad)/dq_j, central differences (hexapod.arm.REST_STEP rad), the points hexapod.arm.rest_points() placed by
    hexapod.arm.link_transforms, n the normal in the torso frame at q. The pad is on the forearm's parent, so only the
    elbow's entry is non-zero. The force is an internal pair, +F on the forearm and -F on the pad's link."""
    q = np.radians(np.asarray(q_deg, dtype=float))
    pts = shared.rest_points()

    def gap(r: np.ndarray) -> np.ndarray:
        t = shared.link_transforms(r)
        return ((t[shared.REST_FOREARM] @ np.append(pts.forearm, 1.0))[:3]
                - (t[P.ARM_REST_LINK] @ np.append(pts.pad, 1.0))[:3])

    normal = shared.link_transforms(q)[P.ARM_REST_LINK][:3, :3] @ pts.normal
    lever = np.zeros(len(shared.ARM_JOINTS))
    for j in range(len(lever)):
        d = np.zeros(len(lever))
        d[j] = shared.REST_STEP
        lever[j] = normal @ (gap(q + d) - gap(q - d)) / (2 * shared.REST_STEP)
    return lever


def rest_hold(q_deg: Sequence[float], item_kg: float = 0.0, caps: Sequence[float] | None = None,
              item_point: Sequence[float] | None = None) -> RestHold:
    """Rule 5 with the rest (ruling SR4) at q_deg (ARM_JOINTS order, deg), an item of item_kg at item_point (torso
    frame, m; default the tool point). caps (N*m per joint) default to hexapod.arm.stow_torque_limits.
    Seated (the elbow within SEATED_TOL_DEG of P.ARM_REST_SEAT_DEG): the pad pushes the forearm with some F >= 0, and
    each joint's torque is its gravity's less F times its lever. A joint with a lever keeps within its cap for F in
    [(g - cap) / a, (g + cap) / a], one without needs |g| <= cap; f_range is their intersection with [0, inf).
    ok: f_range is not None and the elbow's gravity pushes into the rest by P.ARM_STOW_SEAT_MIN_NM or more. Off the
    seat the forearm isn't on the pad: F = 0, and ok is every joint's |g| <= cap [F4]. The rows report each servo at
    f_seat. Needs no STEPs."""
    q = np.asarray(q_deg, dtype=float)
    gravity = shared.holding_torques(np.radians(q), item_kg)
    if item_point is not None:
        gravity = shared.holding_torques(np.radians(q)) + arm.item_torques(np.radians(q), item_kg, item_point)
    lever = rest_lever(q)
    caps = shared.stow_torque_limits() if caps is None else np.asarray(caps, dtype=float)
    seated = abs(float(q[ELBOW]) - P.ARM_REST_SEAT_DEG) <= SEATED_TOL_DEG
    push = float(gravity[ELBOW] * np.sign(lever[ELBOW]))
    f_seat = float(gravity[ELBOW] / lever[ELBOW]) if seated and abs(lever[ELBOW]) > LEVER_MIN else 0.0
    at_seat = gravity - f_seat * lever
    f_range = None
    if seated:
        lo, hi, held = 0.0, math.inf, True
        for g, a, cap in zip(gravity, lever, caps):
            if abs(a) > LEVER_MIN:
                lo, hi = max(lo, min((g - cap) / a, (g + cap) / a)), min(hi, max((g - cap) / a, (g + cap) / a))
            else:
                held &= abs(g) <= cap
        f_range = (float(lo), float(hi)) if held and lo <= hi else None
        ok = f_range is not None and push >= P.ARM_STOW_SEAT_MIN_NM
    else:
        ok = bool((np.abs(gravity) <= caps).all())
    worst = shared.ARM_JOINTS[int((np.abs(at_seat) / caps).argmax())]
    return RestHold(gravity, lever, seated, push, f_seat, at_seat, f_range, bool(ok), worst)


def rest_inertial() -> Inertial:
    """The pad's inertial (P.ARM_REST_INERTIAL): both solids at the printed density (cad.part.effective_density: TPU,
    the "foot" class), in ARM_REST_LINK's frame, SI (cad.mass_report.solid_inertial)."""
    from cad.mass_report import solid_inertial
    from cad.part import effective_density
    from cad.parts import arm_rest_pad
    part = arm_rest_pad.build()
    return solid_inertial(part.solid, effective_density(part))


def fit_collision_box() -> tuple:
    """The pad's collision boxes (P.ARM_REST_COLLISION; ruling S2-2), one per pad (cad.parts.arm_rest_pad.pads, low
    first), ARM_COLLISION's form ("box", half sizes, centre, quaternion) in ARM_REST_LINK's frame, mm: cad.mesh_geom's
    fit (`_box`) over its tessellation's vertices (mesh_geom._mesh_of), in the pads' axes (arm_rest_pad.axes: along,
    across, normal): the centre to the nearest 0.1, the half sizes up to the 0.1 that still covers."""
    from cad.mesh_geom import _box, _mesh_of
    from cad.parts import arm_rest_pad
    frame = np.column_stack(arm_rest_pad.axes())
    return tuple(_box(_mesh_of(s).reshape(-1, 3), frame) for s in arm_rest_pad.pads())


def write_assets(dest: Path | None = None) -> Path:
    """Write arm_rest_pad.stl into dest (default so101.ASSETS_DIR): both pads in ARM_REST_LINK's frame (the mesh pose
    is the identity), binary, metres, meshed at cad.urdf.VISUAL_TOL as the arm's printed parts. Its path."""
    from cad import twin_jaw, urdf
    from cad.parts import arm_rest_pad
    dest = Path(dest) if dest is not None else so101.ASSETS_DIR
    dest.mkdir(parents=True, exist_ok=True)
    path = dest / f"{PAD}.stl"
    urdf.write_stl([twin_jaw.metres(arm_rest_pad.build().solid)], path, (urdf.VISUAL_TOL[0] / 1000, urdf.VISUAL_TOL[1]))
    return path


def main() -> int:
    """Write the pad's STL (write_assets), then print the rest's measures for params.py and the report."""
    from cad import checks
    from cad.parts import arm_rest_pad
    print("wrote", write_assets())
    bare = fold_contact(pad=False)
    print("ARM_REST_BARE", bare)
    print("pad_normal", pad_normal())
    part = arm_rest_pad.build()
    for k, s in enumerate(arm_rest_pad.pads()):
        print(f"pad {k}: volume {s.volume:.1f} mm^3, bbox {s.bounding_box()}")
    c = fold_contact()
    print("fold_contact", c)
    q = (0.0, -80.0, c.seat_deg, 0.0, 0.0, arm.open_gripper_deg())
    print("fold_clearance at the seat", fold_clearance(q))
    print("pad_lift_max", pad_lift_max())
    gaps = lift_gaps()
    under = [(d, g) for d, g in gaps if g.mm < P.ARM_SWEEP_CLEAR]
    touch = [(d, g) for d, g in gaps if g.mm <= checks._TOUCH]
    print("first lift under ARM_SWEEP_CLEAR", under[:1], "last", under[-1:])
    print("first lift touching", touch[:1])
    print("least to the max", min((g for d, g in gaps if d <= P.ARM_REST_LIFT_MAX_DEG), key=lambda g: g.mm))
    i = rest_inertial()
    print("ARM_REST_INERTIAL", (round(i.mass, 9), tuple(float(f"{v:.9g}") for v in i.com),
                                tuple(float(f"{v:.9g}") for v in i.inertia)), f"({i.mass * 1000:.2f} g)")
    print("ARM_REST_COLLISION", fit_collision_box())
    print("print_location bed check", part.solid.moved(part.print_location).bounding_box())
    return 0


if __name__ == "__main__":
    sys.exit(main())
